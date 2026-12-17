#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
# This guide also works before the ROS workspace is built.
case "${1:-}" in
  ""|-h|--help|help)
    cat <<'GUIDE'
S20 / Orin 只读验收    仓库根目录运行 ./deployment_ws/scripts/acceptance.sh <命令>
默认使用 Fast DDS 和域 7。已设置 ROS_DOMAIN_ID 时保留该值，两端用 dds 核对。

按现场状态选一行，勿重复启动设备或场景
  单机，尚未启动       local                     规划 + 场景 + 感知 + OCC
  单机，恢复预扫描     local --prescan 目录      用 packing.sh save 创建的原生地图
  G10 只读推演         g10 预扫描目录          试用相机粗标、冻结地面和单箱抓取区
  G10 选面研究         g10 预扫描目录 --plane-study   额外启动独立只读求解器
  单机，已有 orin      local --plan-only         复用感知和 OCC，补规划与场景
  双机，分开启动       规划机运行 plan，Orin 运行 orin
  双机，SSH 联启       plan --orin-host user@orin --orin-root /远端仓库绝对路径
  只看传感器           sensors                   D555 + YOLO + Livox，无 OCC

管理当前仓库和 ROS 域内新启动的本机任务
  dds                   查看生效的 ROS 域、DDS 和发现范围
  status                查看运行状态、未纳管进程和端口
  stop [角色]           停止登记任务，默认全部，先停录制
  cleanup [角色]        仅清理管理进程已退出的残留
  角色可选 local、plan、orin、sensors、web、record。local --plan-only 登记为 plan。

另开终端，按需使用
  web_lite.sh --prescan 目录  单独运行轻量查看器，默认 8789
  web --port 8788       Orin 查看器 http://127.0.0.1:8788
  check                 规划端检查整条链路，单查规划端用 check --s20-only
  inventory             查看 local 的华沿只读结果，可加 --output cps_inventory.json
  record --topics acceptance   录制已有话题，选题用 record --list
  record --topics all          全量 MCAP，含隐藏话题，可加 --skip-invalid-d555

local、plan、orin、sensors 可加 --dry-run 查看命令。local、plan 可加 --preflight 查冲突。
场景由规划端启动。只有 sensors 时不能用 --plan-only。更多说明见 deployment_ws/scripts/README.md
GUIDE
    exit 0 ;;
  status|stop|cleanup)
    exec /usr/bin/python3 -B "$here/acceptance_session.py" "$@" ;;
esac
if [[ ${ROS_DISTRO:-humble} != humble || -n ${CONDA_PREFIX:-} ]]; then
  echo "请在未激活 conda 的 ROS Humble 终端运行" >&2
  exit 2
fi
# Keep device and viewer setup in their original scripts.
case "$1" in
  g10)
    if [[ -z "${2:-}" || "$2" == -* ]]; then
      echo '用法 acceptance.sh g10 预扫描目录 [--dry-run]' >&2
      exit 2
    fi
    prescan="$2"
    shift 2
    if [[ ${1:-} == --plane-study ]]; then
      shift
      if (( $# > 1 )) || [[ $# == 1 && "$1" != --dry-run ]]; then
        echo 'g10 选面只接受预扫描目录和可选的 --dry-run' >&2
        exit 2
      fi
      source "$here/packing_review/environment.bash"
      exec /usr/bin/python3 -B "$here/packing_review/study_launch.py" "$prescan" "$@"
    fi
    if (( $# > 1 )) || [[ $# == 1 && "$1" != --dry-run ]]; then
      echo 'g10 仅接受预扫描目录和可选的 --dry-run' >&2
      exit 2
    fi
    exec "$here/orin_plan.sh" --pickup-policy g10 --g10-camera --prescan "$prescan" --pickup-region "$here/../config/g10_pickup.yaml" "$@" ;;
  local)
    shift
    exec "$here/orin_plan.sh" "$@" ;;
  web)
    shift
    exec "$here/perception_web.sh" "$@" ;;
  sensors)
    shift
    case "${1:-}" in
      -h|--help) echo 'sensors [--dry-run]  仅感知，无 OCC。需要建图请使用 orin。'; exit 0 ;;
      --dry-run) [[ $# == 1 ]] || exit 2; echo "ORIN_REQUIRE_JUMBO=1 $here/orin_perception.sh"; exit 0 ;;
    esac
    if (( $# )); then
      echo 'sensors 不接受启动参数。需要建图请使用 orin。' >&2
      exit 2
    fi
    export ORIN_REQUIRE_JUMBO=1
    exec "$here/orin_perception.sh" ;;
esac
# Only long-running operations need a foreground supervisor. Re-enter the
# selected role with the session marker so nested launch scripts share ownership.
if [[ -z ${ROBOTICARM_ACCEPTANCE_SESSION:-} ]]; then
  role="$1"
  case "$role" in
    plan|orin|record)
      for arg in "$@"; do
        case "$arg" in
          --dry-run|--preflight|--list|--help|-h) role=; break ;;
        esac
      done
      if [[ "$role" == plan ]]; then
        previous=
        for arg in "$@"; do
          if [[ "$arg" == --local-orin=start || ( "$previous" == --local-orin && "$arg" == start ) ]]; then
            role=local
          fi
          previous="$arg"
        done
      fi
      if [[ -n "$role" ]]; then
        exec /usr/bin/python3 -B "$here/acceptance_session.py" run "$role" "$here/acceptance.sh" "$@"
      fi ;;
  esac
fi
source "$repo/scripts/setup/env.sh" >/dev/null
source "$here/acceptance_dds.bash"
if [[ "$1" == inventory ]]; then
  shift
  exec /usr/bin/python3 -B "$here/cps_inventory_report.py" "$@"
fi
if [[ "$1" == dds ]]; then
  exec /usr/bin/python3 -B "$here/acceptance_dds_check.py"
fi
export PYTHONPATH="$repo/deployment_ws/src/elfin_trajectory_executor:${PYTHONPATH:-}"
exec /usr/bin/python3 -B "$here/acceptance.py" "$@"
