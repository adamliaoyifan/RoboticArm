#!/usr/bin/env bash
set -euo pipefail
# Fresh output required; this script never modifies the supplied captured case.
scripts/production/run.sh bash -c '
export PYTHONPATH="$PWD/src/luggage_planning:$PWD/src/luggage_perception:$PWD/src/luggage_description:$PWD/src/luggage_packing:$PWD/src/luggage_mapping:$PWD/src/luggage_perception/test:$PYTHONPATH"
/usr/bin/python3 -m pytest -q src/luggage_planning/test/test_candidate_binding_context.py src/luggage_planning/test/test_early_candidate_admission.py src/luggage_planning/test/test_joint_operation_candidates.py
/usr/bin/python3 docs/status/evidence/packing_search_optimization/20261119/repair_g2/binding/replay_binding.py --case docs/status/evidence/packing_search_optimization/20261119/O6/claude_eval/original3 --profile docs/status/evidence/packing_search_optimization/20261119/analysis/profile03/summary.json --model src/luggage_description/config/suction_contact_model.yaml --output "$1"
' binding-replay "$1"
