#!/usr/bin/env bash
# Install what a plain `colcon build` cannot fetch on its own: the ROS apt
# layer, every package.xml key through rosdep, pip-only Python libraries, the
# frozen semantic Python prefix (third_party/python/pydeps-frozen/) and the offline perception
# checkpoints. Idempotent; re-run after a branch changes dependencies.
#
# Usage: scripts/setup/install_dependencies.sh [--ros-distro humble|jazzy]
#            [--site] [--cpu] [--with-optional]
#            [--skip-apt] [--skip-python] [--skip-assets] [--dry-run]
set -euo pipefail

WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WS"

DISTRO=humble SITE=0 CPU=0 OPTIONAL=0 DRY=0
APT=1 PY=1 ASSETS=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --ros-distro) DISTRO="$2"; shift 2 ;;
    --site) SITE=1; shift ;;
    --cpu) CPU=1; shift ;;
    --with-optional) OPTIONAL=1; shift ;;
    --skip-apt) APT=0; shift ;;
    --skip-python) PY=0; shift ;;
    --skip-assets) ASSETS=0; shift ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

# pip --user must land in the site ROS's own interpreter sees; a conda python3
# installs into miniconda's user site, where /usr/bin/python3 never looks.
if [[ "$(command -v python3 || true)" != /usr/bin/python3 ]]; then
  echo "python3 resolves to '$(command -v python3 || true)', expected /usr/bin/python3; run with PATH=/usr/bin:/bin:\$PATH or source scripts/setup/env.sh" >&2
  exit 2
fi

run() { if (( DRY )); then echo "+ $*"; else "$@"; fi; }
apt_install() {
  (( DRY )) && { echo "+ sudo apt-get install -y --no-install-recommends $*"; return; }
  sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "$@"
}
pip_install() {
  (( DRY )) && { echo "+ python3 -m pip install --user $*"; return; }
  python3 -m pip install --user "$@"
}

# Pinned to the reference host's deployed prefix DEPLOYED.json (cu128 wheels
# carry their own CUDA runtime; Blackwell GPUs need NVIDIA driver >= 570).
TORCH_VERSION=2.10.0
TORCHVISION_VERSION=0.25.0
ULTRALYTICS_VERSION=8.4.6
TORCH_INDEX=https://download.pytorch.org/whl/cu128
(( CPU )) && TORCH_INDEX=https://download.pytorch.org/whl/cpu

case "$DISTRO" in
  humble) . /etc/os-release; [[ "${UBUNTU_CODENAME:-}" == jammy ]] || { echo "humble needs Ubuntu 22.04, found ${UBUNTU_CODENAME:-unknown}" >&2; exit 1; }; SUITE=jammy ;;
  jazzy) . /etc/os-release; [[ "${UBUNTU_CODENAME:-}" == noble ]] || { echo "jazzy needs Ubuntu 24.04, found ${UBUNTU_CODENAME:-unknown}" >&2; exit 1; }; SUITE=noble ;;
  *) echo "unsupported --ros-distro $DISTRO" >&2; exit 2 ;;
esac

if (( ! CPU )) && ! nvidia-smi >/dev/null 2>&1; then
  echo "WARN: no working NVIDIA driver; consider --cpu (semantic sim then runs on CPU)" >&2
fi

if (( APT )); then
  run sudo apt-get update
  if ! apt-cache show "ros-${DISTRO}-desktop" >/dev/null 2>&1; then
    echo "== [apt] adding packages.ros.org for ${DISTRO}"
    apt_install curl gnupg
    if [[ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]]; then
      key="$(mktemp)"
      curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o "$key"
      run sudo install -m 0644 "$key" /usr/share/keyrings/ros-archive-keyring.gpg
      rm -f "$key"
    fi
    run sudo tee /etc/apt/sources.list.d/ros2.sources >/dev/null <<EOF
deb [arch=amd64,arm64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${SUITE} main
EOF
    run sudo apt-get update
  fi

  echo "== [apt] ROS ${DISTRO} desktop + colcon tooling"
  apt_install "ros-${DISTRO}-desktop" python3-colcon-common-extensions \
    python3-rosdep python3-vcstool python3-pip git curl

  echo "== [rosdep] package.xml keys under src/ (vendor packages are built in-tree, so their keys are skipped)"
  [[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || run sudo rosdep init
  run rosdep update
  rosdep_args=(install --from-paths src -y --ignore-src
    --skip-keys python3-trimesh
    --skip-keys ignition_rendering_vendor --skip-keys ignition_sensors_vendor)
  (( DRY )) && rosdep_args+=(--simulate)
  run rosdep "${rosdep_args[@]}"

  echo "== [apt] packages no package.xml declares (Dockerfile.humble parity, mcap bags, scripts)"
  apt_install "ros-${DISTRO}-rosbag2-storage-mcap" "ros-${DISTRO}-mujoco-ros2-control" \
    mesa-utils jq

  if (( SITE )); then
    echo "== [apt] real-cell stack (deployment_ws/README.md; its scripts name ros-jazzy-*)"
    apt_install "ros-${DISTRO}-control-msgs" "ros-${DISTRO}-moveit-msgs" \
      "ros-${DISTRO}-moveit-configs-utils" "ros-${DISTRO}-moveit-ros-move-group" \
      "ros-${DISTRO}-moveit-planners-ompl" "ros-${DISTRO}-moveit-kinematics" \
      "ros-${DISTRO}-moveit-simple-controller-manager" "ros-${DISTRO}-realsense2-camera" \
      "ros-${DISTRO}-robot-state-publisher" "ros-${DISTRO}-trajectory-msgs" \
      "ros-${DISTRO}-sensor-msgs"
    [[ -d deployment_ws/livox_ws ]] || run bash deployment_ws/scripts/setup_livox_driver.sh
  fi
fi

if (( PY )); then
  echo "== [pip] trimesh (luggage_planning; no apt package on jammy)"
  pip_install trimesh

  echo "== [pip] semantic stack: torch ${TORCH_VERSION} from ${TORCH_INDEX##*/}, ultralytics ${ULTRALYTICS_VERSION}"
  pip_install "torch==${TORCH_VERSION}" "torchvision==${TORCHVISION_VERSION}" --index-url "$TORCH_INDEX"
  pip_install "ultralytics==${ULTRALYTICS_VERSION}"

  if (( OPTIONAL )); then
    echo "== [pip] optional: OCC distance JIT (docs/runbooks/occ-distance-jit.md), mcap replay, plots, pointcloud tools"
    pip_install numba==0.68.0 llvmlite==0.50.0 mcap mcap-ros2-support plotly
    pip_install -r src/pointcloud/requirements.txt
  fi

  echo "== [pydeps-frozen] candidate-owned prefix; sim_world.launch.py refuses use_semantic:=true without it"
  if [[ -f third_party/python/pydeps-frozen/DEPLOYED.json ]]; then
    echo "   already deployed"
  elif [[ -d install/luggage_perception/share/luggage_perception ]]; then
    run bash scripts/dependencies/deploy_python_deps.sh
  else
    cat <<EOF
   NOT deployed. deploy_python_deps.sh proves the closure against the install/ overlay:
     source /opt/ros/${DISTRO}/setup.bash
     colcon build --symlink-install
     scripts/dependencies/deploy_python_deps.sh
EOF
  fi
fi

if (( ASSETS )); then
  echo "== [assets] offline checkpoints under third_party/perception/vendor/ (git-ignored)"
  run bash src/luggage_perception/scripts/download_yolo_world.sh
  if [[ ! -f third_party/perception/vendor/clip_models/ViT-B-32.pt || ! -d third_party/perception/vendor/clip_pkg ]]; then
    run bash src/luggage_perception/scripts/setup_clip_vendor.sh
  fi
  # scripts/g3/*, scripts/ab/* still resolve $WS/yolov8s-world.pt and the
  # former source location under src/luggage_perception/.
  run ln -sfn third_party/perception/vendor/yolov8s-world.pt yolov8s-world.pt
  run ln -sfn ../../third_party/perception/vendor/yolov8s-world.pt src/luggage_perception/yolov8s-world.pt
  echo "   rebuild luggage_perception so CMake installs share/.../models and vendor/"
fi

echo
echo "== done. Next:"
echo "  source /opt/ros/${DISTRO}/setup.bash"
echo "  colcon build --symlink-install      # or scripts/production/build.sh"
echo "  colcon list                         # src/ packages incl. src/vendor on a fresh clone"
