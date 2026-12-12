# Run the P11 PPO control

Use a separate CPython 3.12.13 environment for training. Start in
`research/packing_learning` with ROS environment variables removed.
The pinned sibling source provides the actor, critic, advantage estimator,
and PPO update. Build its wheel without changing that repository.

```bash
V="$HOME/.local/share/elfin-envs/packing-pe-v1-train"
E="$(mktemp -d)"
uv venv --python 3.12.13 "$V"
uv pip sync --python "$V/bin/python" training/requirements.lock
training/prepare_topk.sh "$HOME/work/elfin_e2e" "$E/wheel" "$V/bin/python"
uv build --wheel --no-build-isolation --python "$V/bin/python" --out-dir "$E/wheel"
uv pip install --offline --no-deps --python "$V/bin/python" "$E"/wheel/*.whl
uv pip check --python "$V/bin/python"
"$V/bin/python" -I -m pytest -q -p no:cacheprovider tests training/tests
"$V/bin/packing-ml" train --config fixtures/train/control.json --out "$E/train"
"$V/bin/packing-ml" resume --checkpoint "$E/train/checkpoint.json"
"$V/bin/packing-ml" export --source "$E/train/resumed/training.json" --out "$E/model"
"$V/bin/packing-ml" check --weights "$E/model/model.safetensors" --vectors "$E/train/resumed/vectors.json"
```

The control uses generated windows and reports zero physics steps. It checks
the process boundary, optimizer, and export path. Its artifact carries
`source.model=P11-control`. Use the P11 wheel for the new actor format.

The learner uses the sibling PlacementActorCritic actor and critic. A
four-column input projection replaces its voxel and cargo context. The
critic pools valid candidate embeddings. The actor receives the same
public window as inference. Isaac Lab CircularBuffer preserves eight world
streams across 32 ticks for the external generalized advantage estimator.
A timeout bootstraps its final public window and resets the environment.
A terminal transition needs a final observation and bootstraps zero.
The learner runs on CPU. Newton owns physics and admission.

## Connect to P09

Set `PACKING_NEWTON_BIN` to the absolute installed packing-newton command.
Create a manifest using the control file's split structure with `mode=p09`
and `root` pointing to the absolute directory of frozen P09 cases. Replace
the example family labels and reserved list with the audited layout family
identities for the C2 cases, Q, and site data. Family identity must come
from the campaign manifest. Labels alone cannot establish disjointness.
Each of the 16 calibration cases must begin at its first decision with
at least two eligible positions. The adapter uses the P09 task port and
stores the task log and the response to every step. Each measured
transition needs a solver name and a positive physics-step count.

The first invocation writes an update-2 checkpoint. Start a separate
resume process for updates 3 and 4. Use a new output directory for each
attempt. A mismatch between a restored window and its checkpoint fails
before sampling. Compare the resulting weights with the calibration
vectors and assess the two separate F1 and F2 cases using P09.
