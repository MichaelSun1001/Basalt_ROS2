#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <basalt/io/dataset_io.h>

namespace {

void set_stamp(builtin_interfaces::msg::Time& stamp, int64_t nanoseconds) {
  stamp.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
  stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
}

template <class MessageT>
void write_with_declared_type(rosbag2_cpp::Writer& writer,
                              const MessageT& message, const std::string& topic,
                              const std::string& declared_type,
                              int64_t bag_time) {
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<MessageT> serialization;
  serialization.serialize_message(&message, serialized.get());
  writer.write(serialized, topic, declared_type, rclcpp::Time(bag_time));
}

sensor_msgs::msg::CompressedImage make_compressed_image(
    int64_t stamp, const cv::Mat& image, const std::string& frame_id = {}) {
  sensor_msgs::msg::CompressedImage message;
  set_stamp(message.header.stamp, stamp);
  message.header.frame_id = frame_id;
  message.format = "png";
  if (!cv::imencode(".png", image, message.data)) {
    throw std::runtime_error("Failed to encode test PNG");
  }
  return message;
}

std::filesystem::path write_test_bag(const std::string& storage_id) {
  const auto unique_id =
      std::chrono::steady_clock::now().time_since_epoch().count();
  const auto bag_path =
      std::filesystem::temp_directory_path() /
      ("basalt_rosbag2_" + storage_id + "_" + std::to_string(unique_id));

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path.string();
  storage_options.storage_id = storage_id;

  rosbag2_cpp::Writer writer;
  writer.open(storage_options, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});

  sensor_msgs::msg::Image cam0;
  set_stamp(cam0.header.stamp, 10000000000LL);
  cam0.header.frame_id = "5000000";
  cam0.height = 2;
  cam0.width = 2;
  cam0.encoding = "mono8";
  cam0.step = 3;
  cam0.data = {1, 2, 0xff, 3, 4, 0xff};
  writer.write(cam0, "/cam0/image_raw", rclcpp::Time(10000000100LL));

  sensor_msgs::msg::Image cam1;
  set_stamp(cam1.header.stamp, 10000000000LL);
  cam1.height = 2;
  cam1.width = 2;
  cam1.encoding = "mono16";
  cam1.is_bigendian = 1;
  cam1.step = 4;
  cam1.data = {0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0};
  writer.write(cam1, "/cam1/image_raw", rclcpp::Time(10000000200LL));

  sensor_msgs::msg::Image cam0_alias = cam0;
  set_stamp(cam0_alias.header.stamp, 10200000000LL);
  cam0_alias.header.frame_id.clear();
  cam0_alias.encoding = "8UC1";
  cam0_alias.step = 2;
  cam0_alias.data = {5, 6, 7, 8};
  writer.write(cam0_alias, "/cam0/image_raw", rclcpp::Time(10200000100LL));

  sensor_msgs::msg::Image cam1_alias = cam1;
  set_stamp(cam1_alias.header.stamp, 10200000000LL);
  cam1_alias.encoding = "16UC1";
  cam1_alias.is_bigendian = 0;
  cam1_alias.data = {0x11, 0x11, 0x22, 0x22, 0x33, 0x33, 0x44, 0x44};
  writer.write(cam1_alias, "/cam1/image_raw", rclcpp::Time(10200000200LL));

  cv::Mat compressed8(2, 2, CV_8UC1);
  compressed8.at<uint8_t>(0, 0) = 9;
  compressed8.at<uint8_t>(0, 1) = 10;
  compressed8.at<uint8_t>(1, 0) = 11;
  compressed8.at<uint8_t>(1, 1) = 12;
  const auto cam2 =
      make_compressed_image(10000000000LL, compressed8, "7000000");
  writer.write(cam2, "/cam2/image_raw/compressed", rclcpp::Time(10000000300LL));

  cv::Mat compressed16(2, 2, CV_16UC1);
  compressed16.at<uint16_t>(0, 0) = 0x1357;
  compressed16.at<uint16_t>(0, 1) = 0x2468;
  compressed16.at<uint16_t>(1, 0) = 0xabcd;
  compressed16.at<uint16_t>(1, 1) = 0xef01;
  const auto cam2_alias = make_compressed_image(10200000000LL, compressed16);
  writer.write(cam2_alias, "/cam2/image_raw/compressed",
               rclcpp::Time(10200000300LL));

  // These payloads deliberately advertise unsupported ROS 1/custom type
  // names. They must be ignored rather than deserialized as ROS 2 Image.
  write_with_declared_type(writer, cam0, "/legacy/image", "sensor_msgs/Image",
                           10000000400LL);
  write_with_declared_type(writer, cam0, "/custom/image",
                           "custom_camera_msgs/msg/Image", 10000000500LL);

  sensor_msgs::msg::CameraInfo camera_info;
  set_stamp(camera_info.header.stamp, 10000000000LL);
  writer.write(camera_info, "/cam0/camera_info", rclcpp::Time(10000000600LL));

  for (int sample = 0; sample < 2; ++sample) {
    sensor_msgs::msg::Imu imu;
    const int64_t stamp = 9900000000LL + sample * 200000000LL;
    set_stamp(imu.header.stamp, stamp);
    imu.linear_acceleration.x = 1.0 + sample;
    imu.linear_acceleration.y = 2.0 + sample;
    imu.linear_acceleration.z = 3.0 + sample;
    imu.angular_velocity.x = 4.0 + sample;
    imu.angular_velocity.y = 5.0 + sample;
    imu.angular_velocity.z = 6.0 + sample;
    writer.write(imu, "/imu0", rclcpp::Time(stamp + 100));
  }

  for (int sample = 0; sample < 2; ++sample) {
    geometry_msgs::msg::TransformStamped transform;
    const int64_t stamp = 9950000000LL + sample * 100000000LL;
    set_stamp(transform.header.stamp, stamp);
    transform.transform.translation.x = sample;
    transform.transform.translation.y = sample + 1;
    transform.transform.translation.z = sample + 2;
    transform.transform.rotation.w = 1.0;
    writer.write(transform, "/mocap", rclcpp::Time(stamp + 200));
  }

  writer.close();
  return bag_path;
}

std::filesystem::path find_storage_file(const std::filesystem::path& bag_path,
                                        const std::string& extension) {
  for (const auto& entry : std::filesystem::directory_iterator(bag_path)) {
    if (entry.path().extension() == extension) return entry.path();
  }
  return {};
}

void verify_bag(const std::filesystem::path& path,
                const std::string& dataset_type) {
  auto dataset_io = basalt::DatasetIoFactory::getDatasetIo(dataset_type);
  ASSERT_TRUE(dataset_io);
  ASSERT_NO_THROW(dataset_io->read(path.string()));

  auto dataset = dataset_io->get_data();
  ASSERT_TRUE(dataset);
  EXPECT_EQ(dataset->get_num_cams(), 3U);
  ASSERT_EQ(dataset->get_image_timestamps().size(), 2U);
  EXPECT_EQ(dataset->get_accel_data().size(), 2U);
  EXPECT_EQ(dataset->get_gyro_data().size(), 2U);
  EXPECT_EQ(dataset->get_gt_timestamps().size(), 1U);

  const auto images =
      dataset->get_image_data(dataset->get_image_timestamps().front());
  ASSERT_EQ(images.size(), 3U);
  ASSERT_TRUE(images[0].img);
  ASSERT_TRUE(images[1].img);
  ASSERT_TRUE(images[2].img);
  EXPECT_DOUBLE_EQ(images[0].exposure, 0.005);
  EXPECT_EQ((*images[0].img)(0, 0), 0x0100);
  EXPECT_EQ((*images[0].img)(1, 1), 0x0400);
  EXPECT_EQ((*images[1].img)(0, 0), 0x1234);
  EXPECT_EQ((*images[1].img)(1, 1), 0xdef0);
  EXPECT_DOUBLE_EQ(images[2].exposure, 0.007);
  EXPECT_EQ((*images[2].img)(0, 0), 0x0900);
  EXPECT_EQ((*images[2].img)(1, 1), 0x0c00);

  const auto alias_images =
      dataset->get_image_data(dataset->get_image_timestamps().back());
  ASSERT_EQ(alias_images.size(), 3U);
  ASSERT_TRUE(alias_images[0].img);
  ASSERT_TRUE(alias_images[1].img);
  ASSERT_TRUE(alias_images[2].img);
  EXPECT_DOUBLE_EQ(alias_images[0].exposure, -1.0);
  EXPECT_EQ((*alias_images[0].img)(0, 0), 0x0500);
  EXPECT_EQ((*alias_images[0].img)(1, 1), 0x0800);
  EXPECT_EQ((*alias_images[1].img)(0, 0), 0x1111);
  EXPECT_EQ((*alias_images[1].img)(1, 1), 0x4444);
  EXPECT_DOUBLE_EQ(alias_images[2].exposure, -1.0);
  EXPECT_EQ((*alias_images[2].img)(0, 0), 0x1357);
  EXPECT_EQ((*alias_images[2].img)(1, 1), 0xef01);
}

void run_storage_test(const std::string& storage_id,
                      const std::string& extension,
                      const std::string& dataset_type) {
  const auto bag_path = write_test_bag(storage_id);
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
  } cleanup{bag_path};

  verify_bag(bag_path, "rosbag2");
  verify_bag(bag_path / "metadata.yaml", "rosbag2");

  const auto storage_file = find_storage_file(bag_path, extension);
  ASSERT_FALSE(storage_file.empty());
  verify_bag(storage_file, dataset_type);
}

std::filesystem::path write_compressed_only_bag(
    const std::string& label, const sensor_msgs::msg::CompressedImage& image,
    const std::string& storage_id = "sqlite3") {
  const auto unique_id =
      std::chrono::steady_clock::now().time_since_epoch().count();
  const auto bag_path =
      std::filesystem::temp_directory_path() /
      ("basalt_rosbag2_" + label + "_" + std::to_string(unique_id));

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path.string();
  storage_options.storage_id = storage_id;
  rosbag2_cpp::Writer writer;
  writer.open(storage_options, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
  writer.write(image, "/camera/image/compressed", rclcpp::Time(10000000100LL));
  writer.close();
  return bag_path;
}

void expect_runtime_error_contains(const std::function<void()>& operation,
                                   const std::string& expected_text) {
  try {
    operation();
    FAIL() << "Expected std::runtime_error containing: " << expected_text;
  } catch (const std::runtime_error& error) {
    EXPECT_NE(std::string(error.what()).find(expected_text), std::string::npos)
        << error.what();
  }
}

TEST(Rosbag2Io, ReadsSqlite3DirectoryAndDb3File) {
  run_storage_test("sqlite3", ".db3", "db3");
}

TEST(Rosbag2Io, ReadsMcapDirectoryAndMcapFile) {
  run_storage_test("mcap", ".mcap", "mcap");
}

TEST(Rosbag2Io, RejectsDatasetTypeAndStorageMismatch) {
  sensor_msgs::msg::CompressedImage image;
  set_stamp(image.header.stamp, 10000000000LL);
  image.format = "png";
  image.data = {0xde, 0xad, 0xbe, 0xef};

  const auto sqlite_path =
      write_compressed_only_bag("sqlite3_mismatch", image, "sqlite3");
  const auto mcap_path =
      write_compressed_only_bag("mcap_mismatch", image, "mcap");
  struct Cleanup {
    std::filesystem::path first;
    std::filesystem::path second;
    ~Cleanup() {
      std::error_code error;
      std::filesystem::remove_all(first, error);
      error.clear();
      std::filesystem::remove_all(second, error);
    }
  } cleanup{sqlite_path, mcap_path};

  auto mcap_io = basalt::DatasetIoFactory::getDatasetIo("mcap");
  expect_runtime_error_contains([&] { mcap_io->read(sqlite_path.string()); },
                                "requires storage plugin 'mcap'");

  auto db3_io = basalt::DatasetIoFactory::getDatasetIo("db3");
  expect_runtime_error_contains([&] { db3_io->read(mcap_path.string()); },
                                "requires storage plugin 'sqlite3'");
}

TEST(Rosbag2Io, RejectsMalformedCompressedImageWhenFrameIsRequested) {
  sensor_msgs::msg::CompressedImage image;
  set_stamp(image.header.stamp, 10000000000LL);
  image.format = "png";
  image.data = {0xde, 0xad, 0xbe, 0xef};
  const auto bag_path = write_compressed_only_bag("bad_compressed", image);
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
  } cleanup{bag_path};

  auto dataset_io = basalt::DatasetIoFactory::getDatasetIo("rosbag2");
  ASSERT_NO_THROW(dataset_io->read(bag_path.string()));
  auto dataset = dataset_io->get_data();
  ASSERT_TRUE(dataset);
  ASSERT_EQ(dataset->get_image_timestamps().size(), 1U);
  expect_runtime_error_contains(
      [&] { dataset->get_image_data(dataset->get_image_timestamps().front()); },
      "Failed to decode sensor_msgs/msg/CompressedImage");
}

TEST(Rosbag2Io, RejectsColorCompressedImageWhenFrameIsRequested) {
  cv::Mat color(2, 2, CV_8UC3, cv::Scalar(1, 2, 3));
  const auto image = make_compressed_image(10000000000LL, color);
  const auto bag_path = write_compressed_only_bag("color_compressed", image);
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
  } cleanup{bag_path};

  auto dataset_io = basalt::DatasetIoFactory::getDatasetIo("rosbag2");
  ASSERT_NO_THROW(dataset_io->read(bag_path.string()));
  auto dataset = dataset_io->get_data();
  ASSERT_TRUE(dataset);
  expect_runtime_error_contains(
      [&] { dataset->get_image_data(dataset->get_image_timestamps().front()); },
      "decoded image must be single-channel 8-bit or 16-bit");
}

TEST(Rosbag2Io, RejectsRos1AndCustomCameraTypes) {
  const auto unique_id =
      std::chrono::steady_clock::now().time_since_epoch().count();
  const auto bag_path =
      std::filesystem::temp_directory_path() /
      ("basalt_rosbag2_unsupported_types_" + std::to_string(unique_id));
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
  } cleanup{bag_path};

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path.string();
  storage_options.storage_id = "sqlite3";
  rosbag2_cpp::Writer writer;
  writer.open(storage_options, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
  sensor_msgs::msg::Image image;
  set_stamp(image.header.stamp, 10000000000LL);
  image.height = 1;
  image.width = 1;
  image.encoding = "mono8";
  image.step = 1;
  image.data = {1};
  write_with_declared_type(writer, image, "/legacy/image", "sensor_msgs/Image",
                           10000000100LL);
  write_with_declared_type(writer, image, "/custom/image",
                           "custom_camera_msgs/msg/Image", 10000000200LL);
  writer.close();

  auto dataset_io = basalt::DatasetIoFactory::getDatasetIo("rosbag2");
  expect_runtime_error_contains(
      [&] { dataset_io->read(bag_path.string()); },
      "ROS 1 type names, and custom messages are not camera inputs");
}

TEST(Rosbag2Io, RejectsNonCdrSupportedTopic) {
  const auto unique_id =
      std::chrono::steady_clock::now().time_since_epoch().count();
  const auto bag_path = std::filesystem::temp_directory_path() /
                        ("basalt_rosbag2_non_cdr_" + std::to_string(unique_id));
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
  } cleanup{bag_path};

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path.string();
  storage_options.storage_id = "sqlite3";
  rosbag2_cpp::Writer writer;
  writer.open(storage_options);
  writer.create_topic(rosbag2_storage::TopicMetadata{
      "/camera/image", "sensor_msgs/msg/Image", "not_cdr", ""});
  writer.close();

  auto dataset_io = basalt::DatasetIoFactory::getDatasetIo("rosbag2");
  expect_runtime_error_contains([&] { dataset_io->read(bag_path.string()); },
                                "accepts CDR only");
}

TEST(Rosbag2Io, RejectsRos1BagFileExtension) {
  const auto unique_id =
      std::chrono::steady_clock::now().time_since_epoch().count();
  const auto bag_path = std::filesystem::temp_directory_path() /
                        ("basalt_ros1_" + std::to_string(unique_id) + ".bag");
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() {
      std::error_code error;
      std::filesystem::remove(path, error);
    }
  } cleanup{bag_path};
  std::ofstream(bag_path).put('\0');

  auto dataset_io = basalt::DatasetIoFactory::getDatasetIo("rosbag2");
  expect_runtime_error_contains(
      [&] { dataset_io->read(bag_path.string()); },
      "Expected a .db3 or .mcap file, or a rosbag2 directory");
}

}  // namespace
