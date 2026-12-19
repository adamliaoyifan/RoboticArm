#!/usr/bin/env bash
# Read-only operator workflow. No execution entry point.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
case "${1:-}" in
  g10|save|preview|map|review) ;;
  ""|help|--help|-h)
    cat <<'HELP'
Orin G10 两箱人工复核（只读，不发送执行请求）
  packing.sh g10 1或2 [--check] [--config 文件]    默认读取 deployment_ws/config/g10_preview.yaml
  packing.sh g10 1 --plane-study [--check]   首箱手动选面，确认后重采，不可执行
  packing.sh g10 2 --previous-review 第一箱输出目录    粗标模式要求放后实测更新
  packing.sh save 新目录     保存在线原生预扫描和高程
  packing.sh map 快照目录 输出.html [--scene 场景文件]
  packing.sh preview 1或2 [--prescan 目录 | --static-prescan 目录] --run-dir 运行目录 --out 新目录 --operator-id 操作员 ...
  packing.sh preview 1 --help     查看 H2 核验参数，放置模式固定为 stack
  packing.sh review 交接目录 输出.html [--scene 场景文件]
每箱独立预览。箱号为人工标记，不证明前一箱已经完成。复核记录不能用于执行。
HELP
    exit 0 ;;
  *) echo '仅支持 g10、save、map、preview、review。没有实机执行入口。' >&2; exit 2 ;;
esac
if [[ ${ROS_DISTRO:-humble} != humble || -n ${CONDA_PREFIX:-} ]]; then
  echo '请在未激活 conda 的 Humble 终端运行' >&2; exit 2
fi
source "$here/packing_review/environment.bash"
if [[ "$1" == g10 ]]; then
  shift
  for arg in "$@"; do
    if [[ "$arg" == --plane-study ]]; then
      exec /usr/bin/python3 -B "$here/packing_review/study_operator.py" "$@"
    fi
  done
  exec /usr/bin/python3 -B "$here/packing_review/guided.py" "$@"
fi
if [[ "$1" == save ]]; then
  shift
  exec /usr/bin/python3 -B "$here/packing_review/save_prescan.py" "$@"
fi
if [[ "$1" == preview ]]; then
  shift
  missing=()
  previous=""
  for value in "$@"; do
    if [[ -z "$value" ]]; then
      missing+=("${previous:-参数}")
    elif [[ "$value" == --* ]]; then
      previous="$value"
    fi
  done
  if (( ${#missing[@]} )); then
    echo "以下参数含空值，请检查当前终端的变量：${missing[*]}" >&2
    exit 2
  fi
  exec /usr/bin/python3 -B "$here/packing_review/operator_session.py" "$@"
fi
exec /usr/bin/python3 -B "$here/packing_review/report.py" "$@"
