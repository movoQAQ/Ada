#!/usr/bin/env bash
set -euo pipefail

# Ada 定位工作区一键构建与测试脚本（Ubuntu 22.04 Humble / 24.04 Jazzy）
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

BUILD_TYPE="Release"
RUN_TESTS=0
CLEAN_BUILD=0
SYMLINK_INSTALL=0
JOBS="$(nproc 2>/dev/null || echo 4)"
GTSAM_DIR_ARG=""
PACKAGES_SELECT=()

usage() {
    cat <<'EOF'
Usage: ./scripts/build.sh [options]

Options:
  --test                    Build with tests enabled and run unit/integration/protocol tests
  --clean                   Remove build/, install/, and log/ before building
  --debug                   Use CMAKE_BUILD_TYPE=Debug
  --release                 Use CMAKE_BUILD_TYPE=Release (default)
  --symlink-install         Pass --symlink-install to colcon build
  --jobs N                  Parallel workers for colcon/make (default: nproc)
  --gtsam-dir PATH          Explicit GTSAM_DIR for GTSAM 4.2.x CMake config
  --packages-select PKG...  Build only selected packages
  -h, --help                Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --test)
            RUN_TESTS=1
            shift
            ;;
        --clean)
            CLEAN_BUILD=1
            shift
            ;;
        --debug)
            BUILD_TYPE="Debug"
            shift
            ;;
        --release)
            BUILD_TYPE="Release"
            shift
            ;;
        --symlink-install)
            SYMLINK_INSTALL=1
            shift
            ;;
        --jobs)
            JOBS="$2"
            shift 2
            ;;
        --gtsam-dir)
            GTSAM_DIR_ARG="$2"
            shift 2
            ;;
        --packages-select)
            shift
            while [[ $# -gt 0 && "$1" != --* ]]; do
                PACKAGES_SELECT+=("$1")
                shift
            done
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] Unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

# Auto-source ROS 2 if not already active in the environment.
if [[ -z "${ROS_DISTRO:-}" ]]; then
    for distro in humble jazzy iron rolling; do
        if [[ -f "/opt/ros/${distro}/setup.bash" ]]; then
            # shellcheck disable=SC1090
            set +u
            source "/opt/ros/${distro}/setup.bash"
            set -u
            break
        fi
    done
fi

if [[ -z "${ROS_DISTRO:-}" ]]; then
    echo "[ERROR] ROS 2 environment not detected. Please source /opt/ros/<distro>/setup.bash first." >&2
    exit 1
fi

if ! command -v colcon >/dev/null 2>&1; then
    echo "[ERROR] 'colcon' not found. Install python3-colcon-common-extensions." >&2
    exit 1
fi

cd "${WS_DIR}"

if [[ "${CLEAN_BUILD}" -eq 1 ]]; then
    echo "[Ada] Cleaning build/, install/, log/..."
    rm -rf "${WS_DIR}/build" "${WS_DIR}/install" "${WS_DIR}/log"
fi

BUILD_TESTING_FLAG="OFF"
if [[ "${RUN_TESTS}" -eq 1 ]]; then
    BUILD_TESTING_FLAG="ON"
fi

CMAKE_ARGS=(
    "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}"
    "-DBUILD_TESTING=${BUILD_TESTING_FLAG}"
)
if [[ -n "${GTSAM_DIR_ARG}" ]]; then
    CMAKE_ARGS+=("-DGTSAM_DIR=${GTSAM_DIR_ARG}")
fi

COLCON_BUILD_ARGS=(
    --parallel-workers "${JOBS}"
    --cmake-args "${CMAKE_ARGS[@]}"
)
if [[ "${SYMLINK_INSTALL}" -eq 1 ]]; then
    COLCON_BUILD_ARGS+=(--symlink-install)
fi
if [[ ${#PACKAGES_SELECT[@]} -gt 0 ]]; then
    COLCON_BUILD_ARGS+=(--packages-select "${PACKAGES_SELECT[@]}")
fi

echo "[Ada] Building workspace (${WS_DIR}) on ROS 2 ${ROS_DISTRO} (${BUILD_TYPE}, BUILD_TESTING=${BUILD_TESTING_FLAG})..."
colcon build "${COLCON_BUILD_ARGS[@]}"

if [[ "${RUN_TESTS}" -eq 1 ]]; then
    # shellcheck disable=SC1091
    set +u
    source "${WS_DIR}/install/setup.bash"
    set -u

    TEST_PACKAGES=(localization_interfaces adaptive_lio backend bringup)
    if [[ ${#PACKAGES_SELECT[@]} -gt 0 ]]; then
        TEST_PACKAGES=("${PACKAGES_SELECT[@]}")
    fi

    echo "[Ada] Running test suite for: ${TEST_PACKAGES[*]}..."
    # 排除第三方/上游格式化 linter，完整运行所有算法单测、后端回归和前后端协议测试。
    colcon test \
        --packages-select "${TEST_PACKAGES[@]}" \
        --event-handlers console_cohesion+ \
        --ctest-args -E "copyright|cpplint|flake8|lint_cmake|pep257|uncrustify|xmllint"

    colcon test-result --verbose
fi

echo "[Ada] Done. Run 'source ${WS_DIR}/install/setup.bash' before launching."
