/**
BSD 3-Clause License

This file is part of the Basalt project.
https://gitlab.com/VladyslavUsenko/basalt.git

Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#ifndef DATASET_IO_ROSBAG_H
#define DATASET_IO_ROSBAG_H

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <basalt/io/dataset_io.h>
#include <basalt/utils/filesystem.h>

#include <rmw/rmw.h>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace basalt {
namespace rosbag2_detail {

inline int64_t time_to_ns(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

inline constexpr const char* kCdrSerialization = "cdr";
inline constexpr const char* kImageType = "sensor_msgs/msg/Image";
inline constexpr const char* kCompressedImageType =
    "sensor_msgs/msg/CompressedImage";
inline constexpr const char* kImuType = "sensor_msgs/msg/Imu";
inline constexpr const char* kTransformStampedType =
    "geometry_msgs/msg/TransformStamped";
inline constexpr const char* kPoseStampedType = "geometry_msgs/msg/PoseStamped";
inline constexpr const char* kPointStampedType =
    "geometry_msgs/msg/PointStamped";

inline bool is_supported_type(const std::string& type) {
  return type == kImageType || type == kCompressedImageType ||
         type == kImuType || type == kTransformStampedType ||
         type == kPoseStampedType || type == kPointStampedType;
}

inline double exposure_from_frame_id(const std::string& frame_id) {
  if (!frame_id.empty() &&
      std::isdigit(static_cast<unsigned char>(frame_id.front()))) {
    try {
      return std::stoll(frame_id) * 1e-9;
    } catch (const std::exception&) {
      throw std::runtime_error("Invalid exposure value in frame_id '" +
                               frame_id + "'");
    }
  }
  return -1;
}

inline std::string storage_id_from_path(const std::string& path) {
  std::string extension = fs::path(path).extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char c) { return std::tolower(c); });

  if (extension == ".mcap") return "mcap";
  if (extension == ".db3") return "sqlite3";
  return "";
}

template <class MessageT>
MessageT deserialize(
    const rosbag2_storage::SerializedBagMessageSharedPtr& bag_message) {
  if (!bag_message || !bag_message->serialized_data) {
    throw std::runtime_error("Cannot deserialize an empty rosbag2 message");
  }

  rclcpp::SerializedMessage serialized(*bag_message->serialized_data);
  rclcpp::Serialization<MessageT> serialization;
  MessageT result;
  serialization.deserialize_message(&serialized, &result);
  return result;
}

}  // namespace rosbag2_detail

class Rosbag2VioDataset : public VioDataset {
  enum class CameraMessageType { kRaw, kCompressed };

  struct ImageBagIndex {
    int64_t bag_time = 0;
    uint32_t same_topic_time_ordinal = 0;
  };

  std::shared_ptr<rosbag2_cpp::Reader> reader;
  std::mutex reader_mutex;

  size_t num_cams = 0;
  std::vector<std::string> camera_topics;
  std::unordered_map<std::string, size_t> camera_topic_to_id;
  std::unordered_map<std::string, CameraMessageType> camera_topic_types;

  std::vector<int64_t> image_timestamps;

  // Store a light-weight seek key instead of retaining every serialized image
  // payload. This keeps memory usage close to the original indexed reader.
  std::unordered_map<int64_t, std::vector<std::optional<ImageBagIndex>>>
      image_data_idx;

  Eigen::aligned_vector<AccelData> accel_data;
  Eigen::aligned_vector<GyroData> gyro_data;

  std::vector<int64_t> gt_timestamps;
  Eigen::aligned_vector<Sophus::SE3d> gt_pose_data;

  int64_t mocap_to_imu_offset_ns = 0;

 public:
  ~Rosbag2VioDataset() override = default;

  size_t get_num_cams() const override { return num_cams; }

  std::vector<int64_t>& get_image_timestamps() override {
    return image_timestamps;
  }

  const Eigen::aligned_vector<AccelData>& get_accel_data() const override {
    return accel_data;
  }

  const Eigen::aligned_vector<GyroData>& get_gyro_data() const override {
    return gyro_data;
  }

  const std::vector<int64_t>& get_gt_timestamps() const override {
    return gt_timestamps;
  }

  const Eigen::aligned_vector<Sophus::SE3d>& get_gt_pose_data() const override {
    return gt_pose_data;
  }

  int64_t get_mocap_to_imu_offset_ns() const override {
    return mocap_to_imu_offset_ns;
  }

  std::vector<ImageData> get_image_data(int64_t t_ns) override {
    std::vector<ImageData> result(num_cams);

    const auto timestamp_it = image_data_idx.find(t_ns);
    if (timestamp_it == image_data_idx.end()) return result;

    int64_t minimum_bag_time = std::numeric_limits<int64_t>::max();
    int64_t maximum_bag_time = std::numeric_limits<int64_t>::min();
    size_t images_to_load = 0;
    for (const auto& image_index : timestamp_it->second) {
      if (!image_index) continue;
      minimum_bag_time = std::min(minimum_bag_time, image_index->bag_time);
      maximum_bag_time = std::max(maximum_bag_time, image_index->bag_time);
      ++images_to_load;
    }
    if (images_to_load == 0) return result;

    const auto convert_image = [](const sensor_msgs::msg::Image& image,
                                  ImageData& image_data) {
      const bool mono8 = image.encoding == "mono8" || image.encoding == "8UC1";
      const bool mono16 =
          image.encoding == "mono16" || image.encoding == "16UC1";
      const size_t bytes_per_pixel = mono16 ? 2 : 1;
      const size_t minimum_step =
          static_cast<size_t>(image.width) * bytes_per_pixel;

      if ((!mono8 && !mono16) || image.step < minimum_step ||
          image.data.size() < static_cast<size_t>(image.step) * image.height) {
        throw std::runtime_error("Unsupported or malformed image encoding '" +
                                 image.encoding + "'");
      }

      // Validate the serialized payload before allocating from dimensions
      // supplied by the bag. This makes corrupted bags fail predictably.
      image_data.img.reset(
          new ManagedImage<uint16_t>(image.width, image.height));

      image_data.exposure =
          rosbag2_detail::exposure_from_frame_id(image.header.frame_id);

      for (size_t y = 0; y < image.height; ++y) {
        const uint8_t* input = image.data.data() + y * image.step;
        uint16_t* output = image_data.img->ptr + y * image.width;

        if (mono8) {
          for (size_t x = 0; x < image.width; ++x) {
            output[x] = static_cast<uint16_t>(input[x]) << 8;
          }
        } else if (image.is_bigendian) {
          for (size_t x = 0; x < image.width; ++x) {
            output[x] = static_cast<uint16_t>(input[2 * x]) << 8 |
                        static_cast<uint16_t>(input[2 * x + 1]);
          }
        } else {
          for (size_t x = 0; x < image.width; ++x) {
            output[x] = static_cast<uint16_t>(input[2 * x]) |
                        static_cast<uint16_t>(input[2 * x + 1]) << 8;
          }
        }
      }
    };

    const auto convert_compressed_image = [](const sensor_msgs::msg::
                                                 CompressedImage& image,
                                             ImageData& image_data) {
      if (image.data.empty()) {
        throw std::runtime_error(
            "Cannot decode an empty sensor_msgs/msg/CompressedImage");
      }
      if (image.data.size() >
          static_cast<size_t>(std::numeric_limits<int>::max())) {
        throw std::runtime_error(
            "sensor_msgs/msg/CompressedImage payload is too large");
      }

      const cv::Mat encoded(1, static_cast<int>(image.data.size()), CV_8UC1,
                            const_cast<uint8_t*>(image.data.data()));
      cv::Mat decoded;
      try {
        decoded = cv::imdecode(encoded, cv::IMREAD_UNCHANGED);
      } catch (const cv::Exception& error) {
        throw std::runtime_error(
            "Failed to decode sensor_msgs/msg/CompressedImage with format '" +
            image.format + "': " + error.what());
      }
      if (decoded.empty()) {
        throw std::runtime_error(
            "Failed to decode sensor_msgs/msg/CompressedImage with format '" +
            image.format + "'");
      }
      if (decoded.channels() != 1 ||
          (decoded.depth() != CV_8U && decoded.depth() != CV_16U)) {
        throw std::runtime_error(
            "Unsupported sensor_msgs/msg/CompressedImage format '" +
            image.format +
            "': decoded image must be single-channel 8-bit or 16-bit");
      }

      image_data.img.reset(
          new ManagedImage<uint16_t>(decoded.cols, decoded.rows));
      image_data.exposure =
          rosbag2_detail::exposure_from_frame_id(image.header.frame_id);

      for (int y = 0; y < decoded.rows; ++y) {
        uint16_t* output =
            image_data.img->ptr + static_cast<size_t>(y) * decoded.cols;
        if (decoded.depth() == CV_8U) {
          const uint8_t* input = decoded.ptr<uint8_t>(y);
          for (int x = 0; x < decoded.cols; ++x) {
            output[x] = static_cast<uint16_t>(input[x]) << 8;
          }
        } else {
          const uint16_t* input = decoded.ptr<uint16_t>(y);
          std::copy_n(input, decoded.cols, output);
        }
      }
    };

    std::lock_guard<std::mutex> lock(reader_mutex);
    if (!reader) throw std::runtime_error("ROS 2 bag reader is not available");

    reader->seek(minimum_bag_time);
    std::map<std::pair<std::string, int64_t>, uint32_t> seen_ordinals;
    std::vector<bool> image_loaded(num_cams, false);
    size_t images_loaded = 0;

    while (reader->has_next() && images_loaded < images_to_load) {
      auto bag_message = reader->read_next();
      if (bag_message->time_stamp > maximum_bag_time) break;

      const auto cam_it = camera_topic_to_id.find(bag_message->topic_name);
      if (cam_it == camera_topic_to_id.end()) continue;

      const size_t cam_id = cam_it->second;
      const auto& expected = timestamp_it->second[cam_id];
      const auto ordinal_key =
          std::make_pair(bag_message->topic_name, bag_message->time_stamp);
      const uint32_t ordinal = seen_ordinals[ordinal_key]++;

      if (!expected || expected->bag_time != bag_message->time_stamp ||
          expected->same_topic_time_ordinal != ordinal ||
          image_loaded[cam_id]) {
        continue;
      }

      const auto type_it = camera_topic_types.find(bag_message->topic_name);
      if (type_it == camera_topic_types.end()) {
        throw std::runtime_error("Missing ROS 2 camera type for topic '" +
                                 bag_message->topic_name + "'");
      }
      if (type_it->second == CameraMessageType::kRaw) {
        const auto image =
            rosbag2_detail::deserialize<sensor_msgs::msg::Image>(bag_message);
        convert_image(image, result[cam_id]);
      } else {
        const auto image =
            rosbag2_detail::deserialize<sensor_msgs::msg::CompressedImage>(
                bag_message);
        convert_compressed_image(image, result[cam_id]);
      }
      image_loaded[cam_id] = true;
      ++images_loaded;
    }

    if (images_loaded != images_to_load) {
      throw std::runtime_error(
          "Failed to seek all camera images at timestamp " +
          std::to_string(t_ns));
    }

    return result;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  friend class Rosbag2IO;
};

class Rosbag2IO : public DatasetIoInterface {
 public:
  explicit Rosbag2IO(std::string expected_storage_id = {})
      : expected_storage_id_(std::move(expected_storage_id)) {}

  void read(const std::string& requested_path) override {
    if (!fs::exists(requested_path)) {
      throw std::runtime_error("No ROS 2 bag found in " + requested_path);
    }

    std::string path = requested_path;
    if (fs::is_regular_file(path) &&
        fs::path(path).filename() == "metadata.yaml") {
      path = fs::path(path).parent_path().string();
    }

    data.reset(new Rosbag2VioDataset);

    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = path;
    rosbag2_storage::MetadataIo metadata_io;
    if (fs::is_directory(path)) {
      if (!metadata_io.metadata_file_exists(path)) {
        throw std::runtime_error("ROS 2 bag directory has no metadata.yaml: " +
                                 path);
      }
      storage_options.storage_id =
          metadata_io.read_metadata(path).storage_identifier;
    } else if (fs::is_regular_file(path)) {
      storage_options.storage_id = rosbag2_detail::storage_id_from_path(path);
      if (storage_options.storage_id.empty()) {
        throw std::runtime_error(
            "Unsupported ROS 2 bag file '" + path +
            "'. Expected a .db3 or .mcap file, or a rosbag2 directory");
      }
    } else {
      throw std::runtime_error("Unsupported ROS 2 bag path: " + path);
    }

    if (storage_options.storage_id != "sqlite3" &&
        storage_options.storage_id != "mcap") {
      throw std::runtime_error("Unsupported ROS 2 storage plugin '" +
                               storage_options.storage_id +
                               "'. Only sqlite3 (DB3) and mcap are supported");
    }
    if (!expected_storage_id_.empty() &&
        storage_options.storage_id != expected_storage_id_) {
      throw std::runtime_error("ROS 2 dataset type requires storage plugin '" +
                               expected_storage_id_ + "', but the bag uses '" +
                               storage_options.storage_id + "'");
    }

    const char* rmw_serialization = rmw_get_serialization_format();
    if (rmw_serialization == nullptr ||
        std::string(rmw_serialization) != rosbag2_detail::kCdrSerialization) {
      throw std::runtime_error(
          "Basalt ROS 2 bag input requires an RMW implementation using CDR");
    }

    data->reader = std::make_shared<rosbag2_cpp::Reader>();
    // Keep the stored representation unchanged. Supported messages are
    // required to already be CDR; silently converting arbitrary formats would
    // make input compatibility dependent on optional converter plugins.
    data->reader->open(storage_options, rosbag2_cpp::ConverterOptions{});

    std::set<std::string> cam_topics;
    std::string imu_topic;
    std::string mocap_topic;
    std::string point_topic;
    std::unordered_map<std::string, std::string> topic_types;

    for (const auto& info : data->reader->get_all_topics_and_types()) {
      topic_types[info.name] = info.type;

      const bool supported_topic = rosbag2_detail::is_supported_type(info.type);
      if (supported_topic &&
          info.serialization_format != rosbag2_detail::kCdrSerialization) {
        throw std::runtime_error("Supported ROS 2 topic '" + info.name + "' (" +
                                 info.type + ") uses serialization format '" +
                                 info.serialization_format +
                                 "'; Basalt accepts CDR only");
      }

      if (info.type == rosbag2_detail::kImageType) {
        cam_topics.insert(info.name);
        data->camera_topic_types[info.name] =
            Rosbag2VioDataset::CameraMessageType::kRaw;
      } else if (info.type == rosbag2_detail::kCompressedImageType) {
        cam_topics.insert(info.name);
        data->camera_topic_types[info.name] =
            Rosbag2VioDataset::CameraMessageType::kCompressed;
      } else if (info.type == rosbag2_detail::kImuType &&
                 info.name.rfind("/fcu", 0) != 0) {
        imu_topic = info.name;
      } else if (info.type == rosbag2_detail::kTransformStampedType ||
                 info.type == rosbag2_detail::kPoseStampedType) {
        mocap_topic = info.name;
      } else if (info.type == rosbag2_detail::kPointStampedType) {
        point_topic = info.name;
      } else if (!supported_topic) {
        std::cout << "Ignoring unsupported bag topic '" << info.name << "' ("
                  << info.type << ")" << std::endl;
      }
    }

    if (cam_topics.empty()) {
      throw std::runtime_error(
          "ROS 2 bag has no supported camera topic. Expected CDR "
          "sensor_msgs/msg/Image or sensor_msgs/msg/CompressedImage. Other "
          "official messages, ROS 1 type names, and custom messages are not "
          "camera inputs");
    }

    std::cout << "ROS 2 storage: "
              << (storage_options.storage_id.empty()
                      ? "metadata/default"
                      : storage_options.storage_id)
              << std::endl;
    std::cout << "imu_topic: " << imu_topic << std::endl;
    std::cout << "mocap_topic: " << mocap_topic << std::endl;
    std::cout << "cam_topics: ";
    for (const std::string& topic : cam_topics) std::cout << topic << " ";
    std::cout << std::endl;

    data->camera_topics.assign(cam_topics.begin(), cam_topics.end());
    for (size_t cam_id = 0; cam_id < data->camera_topics.size(); ++cam_id) {
      data->camera_topic_to_id[data->camera_topics[cam_id]] = cam_id;
    }
    data->num_cams = cam_topics.size();

    int64_t min_time = std::numeric_limits<int64_t>::max();
    int64_t max_time = std::numeric_limits<int64_t>::min();
    size_t num_messages = 0;

    std::vector<geometry_msgs::msg::TransformStamped> mocap_messages;
    std::vector<geometry_msgs::msg::PointStamped> point_messages;
    std::vector<int64_t> system_to_imu_offset_vec;
    std::vector<int64_t> system_to_mocap_offset_vec;
    std::set<int64_t> image_timestamps;
    std::map<std::pair<std::string, int64_t>, uint32_t> image_ordinals;

    while (data->reader->has_next()) {
      auto bag_message = data->reader->read_next();
      const std::string& topic = bag_message->topic_name;

      if (cam_topics.find(topic) != cam_topics.end()) {
        int64_t timestamp_ns = 0;
        if (data->camera_topic_types.at(topic) ==
            Rosbag2VioDataset::CameraMessageType::kRaw) {
          const auto image =
              rosbag2_detail::deserialize<sensor_msgs::msg::Image>(bag_message);
          timestamp_ns = rosbag2_detail::time_to_ns(image.header.stamp);
        } else {
          const auto image =
              rosbag2_detail::deserialize<sensor_msgs::msg::CompressedImage>(
                  bag_message);
          timestamp_ns = rosbag2_detail::time_to_ns(image.header.stamp);
        }

        auto& image_vector = data->image_data_idx[timestamp_ns];
        if (image_vector.empty()) image_vector.resize(data->num_cams);
        const auto ordinal_key = std::make_pair(topic, bag_message->time_stamp);
        const uint32_t ordinal = image_ordinals[ordinal_key]++;
        image_vector[data->camera_topic_to_id.at(topic)] =
            Rosbag2VioDataset::ImageBagIndex{bag_message->time_stamp, ordinal};
        image_timestamps.insert(timestamp_ns);
        min_time = std::min(min_time, timestamp_ns);
        max_time = std::max(max_time, timestamp_ns);
      }

      if (topic == imu_topic) {
        const auto imu =
            rosbag2_detail::deserialize<sensor_msgs::msg::Imu>(bag_message);
        const int64_t timestamp_ns =
            rosbag2_detail::time_to_ns(imu.header.stamp);

        data->accel_data.emplace_back();
        data->accel_data.back().timestamp_ns = timestamp_ns;
        data->accel_data.back().data = Eigen::Vector3d(
            imu.linear_acceleration.x, imu.linear_acceleration.y,
            imu.linear_acceleration.z);

        data->gyro_data.emplace_back();
        data->gyro_data.back().timestamp_ns = timestamp_ns;
        data->gyro_data.back().data =
            Eigen::Vector3d(imu.angular_velocity.x, imu.angular_velocity.y,
                            imu.angular_velocity.z);

        min_time = std::min(min_time, timestamp_ns);
        max_time = std::max(max_time, timestamp_ns);
        system_to_imu_offset_vec.push_back(timestamp_ns -
                                           bag_message->time_stamp);
      }

      if (topic == mocap_topic) {
        geometry_msgs::msg::TransformStamped transform;
        const std::string& type = topic_types.at(topic);

        if (type == rosbag2_detail::kTransformStampedType) {
          transform =
              rosbag2_detail::deserialize<geometry_msgs::msg::TransformStamped>(
                  bag_message);
        } else {
          const auto pose =
              rosbag2_detail::deserialize<geometry_msgs::msg::PoseStamped>(
                  bag_message);
          transform.header = pose.header;
          transform.transform.rotation = pose.pose.orientation;
          transform.transform.translation.x = pose.pose.position.x;
          transform.transform.translation.y = pose.pose.position.y;
          transform.transform.translation.z = pose.pose.position.z;
        }

        const int64_t timestamp_ns =
            rosbag2_detail::time_to_ns(transform.header.stamp);
        mocap_messages.emplace_back(std::move(transform));
        system_to_mocap_offset_vec.push_back(timestamp_ns -
                                             bag_message->time_stamp);
      }

      if (topic == point_topic) {
        auto point =
            rosbag2_detail::deserialize<geometry_msgs::msg::PointStamped>(
                bag_message);
        const int64_t timestamp_ns =
            rosbag2_detail::time_to_ns(point.header.stamp);
        point_messages.emplace_back(std::move(point));
        system_to_mocap_offset_vec.push_back(timestamp_ns -
                                             bag_message->time_stamp);
      }

      ++num_messages;
    }

    rosbag2_storage::StorageFilter image_filter;
    image_filter.topics = data->camera_topics;
    data->reader->set_filter(image_filter);

    data->image_timestamps.assign(image_timestamps.begin(),
                                  image_timestamps.end());

    if (!system_to_imu_offset_vec.empty() &&
        !system_to_mocap_offset_vec.empty()) {
      const int64_t system_to_imu_offset =
          system_to_imu_offset_vec[system_to_imu_offset_vec.size() / 2];
      const int64_t system_to_mocap_offset =
          system_to_mocap_offset_vec[system_to_mocap_offset_vec.size() / 2];
      data->mocap_to_imu_offset_ns =
          system_to_imu_offset - system_to_mocap_offset;
    }

    data->gt_pose_data.clear();
    data->gt_timestamps.clear();

    if (!mocap_messages.empty()) {
      for (size_t i = 0; i + 1 < mocap_messages.size(); ++i) {
        const auto& mocap = mocap_messages[i];
        const int64_t timestamp_ns =
            rosbag2_detail::time_to_ns(mocap.header.stamp) +
            data->mocap_to_imu_offset_ns;

        const Eigen::Quaterniond rotation(
            mocap.transform.rotation.w, mocap.transform.rotation.x,
            mocap.transform.rotation.y, mocap.transform.rotation.z);
        const Eigen::Vector3d translation(mocap.transform.translation.x,
                                          mocap.transform.translation.y,
                                          mocap.transform.translation.z);

        data->gt_timestamps.emplace_back(timestamp_ns);
        data->gt_pose_data.emplace_back(rotation, translation);
      }
    }

    if (!point_messages.empty()) {
      for (size_t i = 0; i + 1 < point_messages.size(); ++i) {
        const auto& point = point_messages[i];
        data->gt_timestamps.emplace_back(
            rosbag2_detail::time_to_ns(point.header.stamp));
        data->gt_pose_data.emplace_back(
            Sophus::SO3d(),
            Eigen::Vector3d(point.point.x, point.point.y, point.point.z));
      }
    }

    std::cout << "Total number of messages: " << num_messages << std::endl;
    std::cout << "Image size: " << data->image_data_idx.size() << std::endl;
    if (min_time <= max_time) {
      std::cout << "Min time: " << min_time << " max time: " << max_time;
    } else {
      std::cout << "Min/max time: no image or IMU messages";
    }
    std::cout << " mocap to imu offset: " << data->mocap_to_imu_offset_ns
              << std::endl;
    std::cout << "Number of mocap poses: " << data->gt_timestamps.size()
              << std::endl;
  }

  void reset() override { data.reset(); }

  VioDatasetPtr get_data() override { return data; }

 private:
  std::string expected_storage_id_;
  std::shared_ptr<Rosbag2VioDataset> data;
};

}  // namespace basalt

#endif  // DATASET_IO_ROSBAG_H
