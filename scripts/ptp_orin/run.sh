#!/usr/bin/env bash
set -eo pipefail
here="$(dirname "$(realpath "$0")")"
root="$(realpath "$here/../..")"
source "$root/scripts/setup/env.sh" >&2
test -z "${CONDA_PREFIX:-}" || { echo 'Deactivate conda first.' >&2; exit 2; }
export PYTHONPATH="$root/scripts/g10_planes/lidar/fixture:$root/src/luggage_perception:$PYTHONPATH"
case "${1:-}" in
    report|host|observe) entry=$1; shift ;;
    check)
        shift
        export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
        exec /usr/bin/python3 -B -m pytest -p no:cacheprovider "$here"/test_*.py \
            "$root/src/luggage_perception/test/test_site_timing.py" "$@" ;;
    *) echo 'Usage: run.sh {report|host|observe} --help | check [-q]' >&2; exit 2 ;;
esac
exec /usr/bin/python3 -B "$here/$entry.py" "$@"
