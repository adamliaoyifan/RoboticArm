#!/usr/bin/env bash
set -euo pipefail
scripts/production/run.sh bash -c '
export PYTHONPATH="$PWD/src/luggage_planning:$PWD/src/luggage_perception:$PWD/src/luggage_description:$PWD/src/luggage_perception/test:$PWD/src/luggage_planning/test:$PYTHONPATH"
/usr/bin/python3 -m pytest -q src/luggage_planning/test/test_joint_operation_contact_search.py src/luggage_planning/test/test_joint_operation_contact_recovery.py src/luggage_planning/test/test_joint_operation_candidates.py src/luggage_planning/test/test_joint_operation_observation.py
/usr/bin/python3 -c "import sys; from test_joint_operation_contact_search import run_large_replay; print(run_large_replay(sys.argv[1]))" "$1"
' contact-replay "$1"
