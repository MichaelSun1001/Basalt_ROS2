#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

DATASET_TYPE="${BASALT_DATASET_TYPE:-rosbag2}"
TUMVI_CAMERA_DATASET="${BASALT_TUMVI_CAMERA_DATASET:-}"
TUMVI_IMU_DATASET="${BASALT_TUMVI_IMU_DATASET:-}"
EUROC_CAMERA_DATASET="${BASALT_EUROC_CAMERA_DATASET:-}"
EUROC_IMU_DATASET="${BASALT_EUROC_IMU_DATASET:-}"

DATA_DIR="${BASALT_DATA_DIR:-${HOME}/.local/etc/basalt}"
APRILGRID_PATH="${BASALT_APRILGRID_PATH:-}"
RESULT_ROOT="${BASALT_CALIB_RESULT_ROOT:-${REPO_ROOT}/calib_eval_results}"
CALIBRATE_BIN="${BASALT_CALIBRATE_BIN:-basalt_calibrate}"
CALIBRATE_IMU_BIN="${BASALT_CALIBRATE_IMU_BIN:-basalt_calibrate_imu}"

usage() {
  cat <<'EOF'
Evaluate Basalt calibration with ROS 2 Humble rosbag2 data.

Usage:
  eval_calib.sh [options]

Required dataset options (or matching environment variables):
  --tumvi-camera PATH   BASALT_TUMVI_CAMERA_DATASET
  --tumvi-imu PATH      BASALT_TUMVI_IMU_DATASET
  --euroc-camera PATH   BASALT_EUROC_CAMERA_DATASET
  --euroc-imu PATH      BASALT_EUROC_IMU_DATASET

Other options:
  --dataset-type TYPE   rosbag2, db3, or mcap (default: rosbag2;
                        environment: BASALT_DATASET_TYPE)
  --data-dir PATH       Reference calibration directory
                        (environment: BASALT_DATA_DIR)
  --aprilgrid PATH      AprilGrid JSON file
                        (environment: BASALT_APRILGRID_PATH)
  --result-root PATH    Output directory
                        (environment: BASALT_CALIB_RESULT_ROOT)
  -h, --help            Show this help

Each dataset PATH must be a ROS 2 bag directory containing metadata.yaml, or a
direct .db3/.mcap storage file. ROS 1 .bag files are intentionally rejected.
The bags must use ROS 2 CDR serialization. Supported official messages are
sensor_msgs/msg/Image, sensor_msgs/msg/CompressedImage, sensor_msgs/msg/Imu,
geometry_msgs/msg/TransformStamped, geometry_msgs/msg/PoseStamped, and
geometry_msgs/msg/PointStamped. Custom message definitions are ignored.
EOF
}

die() {
  echo "eval_calib.sh: $*" >&2
  exit 2
}

need_value() {
  [[ $# -ge 2 && -n "$2" ]] || die "missing value for $1"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dataset-type)
      need_value "$@"
      DATASET_TYPE="$2"
      shift 2
      ;;
    --tumvi-camera)
      need_value "$@"
      TUMVI_CAMERA_DATASET="$2"
      shift 2
      ;;
    --tumvi-imu)
      need_value "$@"
      TUMVI_IMU_DATASET="$2"
      shift 2
      ;;
    --euroc-camera)
      need_value "$@"
      EUROC_CAMERA_DATASET="$2"
      shift 2
      ;;
    --euroc-imu)
      need_value "$@"
      EUROC_IMU_DATASET="$2"
      shift 2
      ;;
    --data-dir)
      need_value "$@"
      DATA_DIR="$2"
      shift 2
      ;;
    --aprilgrid)
      need_value "$@"
      APRILGRID_PATH="$2"
      shift 2
      ;;
    --result-root)
      need_value "$@"
      RESULT_ROOT="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "unknown option '$1' (use --help)"
      ;;
  esac
done

if [[ -z "${APRILGRID_PATH}" ]]; then
  APRILGRID_PATH="${DATA_DIR}/aprilgrid_6x6.json"
fi

case "${DATASET_TYPE}" in
  rosbag2|db3|mcap) ;;
  *) die "unsupported dataset type '${DATASET_TYPE}'; use rosbag2, db3, or mcap" ;;
esac

resolve_executable() {
  local executable="$1"
  if [[ "${executable}" == */* ]]; then
    [[ -x "${executable}" ]] || die "executable not found: ${executable}"
    printf '%s\n' "${executable}"
  else
    command -v "${executable}" || die "executable not found in PATH: ${executable}"
  fi
}

CALIBRATE_BIN="$(resolve_executable "${CALIBRATE_BIN}")"
CALIBRATE_IMU_BIN="$(resolve_executable "${CALIBRATE_IMU_BIN}")"

[[ -f "${APRILGRID_PATH}" ]] || die "AprilGrid file not found: ${APRILGRID_PATH}"
[[ -f "${SCRIPT_DIR}/check_calibration.py" ]] || \
  die "calibration checker not found: ${SCRIPT_DIR}/check_calibration.py"

validate_dataset() {
  local label="$1"
  local path="$2"
  local storage_id=""

  [[ -n "${path}" ]] || die "${label} dataset was not provided"

  if [[ -d "${path}" ]]; then
    local metadata_path="${path}/metadata.yaml"
    [[ -f "${metadata_path}" ]] || \
      die "${label}: ROS 2 bag directory has no metadata.yaml: ${path}"
    storage_id="$(sed -n -E \
      's/^[[:space:]]*storage_identifier:[[:space:]]*"?([^"[:space:]]+)"?.*/\1/p' \
      "${metadata_path}" | head -n 1)"
    [[ -n "${storage_id}" ]] || \
      die "${label}: metadata.yaml has no storage_identifier: ${metadata_path}"
  elif [[ -f "${path}" ]]; then
    case "${path,,}" in
      *.db3) storage_id="sqlite3" ;;
      *.mcap) storage_id="mcap" ;;
      *.bag) die "${label}: ROS 1 .bag is not supported; convert it to a ROS 2 CDR bag" ;;
      *) die "${label}: direct bag file must end in .db3 or .mcap: ${path}" ;;
    esac
  else
    die "${label}: dataset path does not exist: ${path}"
  fi

  case "${storage_id}" in
    sqlite3|mcap) ;;
    *) die "${label}: unsupported rosbag2 storage '${storage_id}'" ;;
  esac

  if [[ "${DATASET_TYPE}" == "db3" && "${storage_id}" != "sqlite3" ]]; then
    die "${label}: --dataset-type db3 does not match '${storage_id}' storage"
  fi
  if [[ "${DATASET_TYPE}" == "mcap" && "${storage_id}" != "mcap" ]]; then
    die "${label}: --dataset-type mcap does not match '${storage_id}' storage"
  fi
}

validate_dataset "TUM-VI camera" "${TUMVI_CAMERA_DATASET}"
validate_dataset "TUM-VI camera+IMU" "${TUMVI_IMU_DATASET}"
validate_dataset "EuRoC camera" "${EUROC_CAMERA_DATASET}"
validate_dataset "EuRoC camera+IMU" "${EUROC_IMU_DATASET}"

for reference in \
  "${DATA_DIR}/tumvi_512_ds_calib.json" \
  "${DATA_DIR}/tumvi_512_eucm_calib.json" \
  "${DATA_DIR}/euroc_ds_calib.json" \
  "${DATA_DIR}/euroc_eucm_calib.json"; do
  [[ -f "${reference}" ]] || die "reference calibration not found: ${reference}"
done

mkdir -p "${RESULT_ROOT}"
SUMMARY_PATH="${RESULT_ROOT}/summary.txt"
: > "${SUMMARY_PATH}"

run_case() {
  local label="$1"
  local camera_dataset="$2"
  local imu_dataset="$3"
  local cam_model="$4"
  local reference="$5"
  local check_mocap_identity="${6:-0}"

  local result_dir="${RESULT_ROOT}/${label}"
  rm -rf "${result_dir}"
  mkdir -p "${result_dir}"

  echo "Running ${label} (${cam_model}, ${DATASET_TYPE})"

  "${CALIBRATE_BIN}" --no-gui \
    --dataset-path "${camera_dataset}" \
    --dataset-type "${DATASET_TYPE}" \
    --aprilgrid "${APRILGRID_PATH}" \
    --result-path "${result_dir}/" \
    --cam-types "${cam_model}" "${cam_model}"

  "${CALIBRATE_IMU_BIN}" --no-gui \
    --dataset-path "${imu_dataset}" \
    --dataset-type "${DATASET_TYPE}" \
    --aprilgrid "${APRILGRID_PATH}" \
    --result-path "${result_dir}/" \
    --gyro-noise-std 0.000282 \
    --accel-noise-std 0.016 \
    --gyro-bias-std 0.0001 \
    --accel-bias-std 0.001

  local args=(
    --generated "${result_dir}/calibration.json"
    --reference "${reference}"
    --label "${label}"
  )
  if [[ "${check_mocap_identity}" == "1" ]]; then
    args+=(--mocap "${result_dir}/mocap_calibration.json" --check-mocap-identity)
  fi

  python3 "${SCRIPT_DIR}/check_calibration.py" "${args[@]}" | tee -a "${SUMMARY_PATH}"
  echo "" | tee -a "${SUMMARY_PATH}"
}

run_case "tumvi_ds" \
  "${TUMVI_CAMERA_DATASET}" \
  "${TUMVI_IMU_DATASET}" \
  "ds" \
  "${DATA_DIR}/tumvi_512_ds_calib.json" \
  1

run_case "tumvi_eucm" \
  "${TUMVI_CAMERA_DATASET}" \
  "${TUMVI_IMU_DATASET}" \
  "eucm" \
  "${DATA_DIR}/tumvi_512_eucm_calib.json" \
  1

run_case "euroc_ds" \
  "${EUROC_CAMERA_DATASET}" \
  "${EUROC_IMU_DATASET}" \
  "ds" \
  "${DATA_DIR}/euroc_ds_calib.json"

run_case "euroc_eucm" \
  "${EUROC_CAMERA_DATASET}" \
  "${EUROC_IMU_DATASET}" \
  "eucm" \
  "${DATA_DIR}/euroc_eucm_calib.json"

echo "Calibration evaluation finished successfully."
