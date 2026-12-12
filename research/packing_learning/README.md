# Single-box position ranker

Build the wheel outside ROS. Use CPython 3.12.13 on Linux x86-64 with the
CUDA 13 dependencies in the lock. Run the following in this directory.
Use a new absolute output directory for each run.

```bash
export V="$HOME/.local/share/elfin-envs/packing-pe-v1"
export E="$(mktemp -d)"
unset PYTHONPATH PYTHONHOME
uv venv --python 3.12.13 "$V"
uv pip sync --python "$V/bin/python" requirements.lock
uv build --python "$V/bin/python" --wheel --no-build-isolation --out-dir "$E/wheel"
uv pip install --python "$V/bin/python" --offline --no-deps "$E"/wheel/*.whl
uv pip check --python "$V/bin/python"
"$V/bin/python" -I -m pytest -q -p no:cacheprovider tests
for model in WA WB; do
    training="$E/$model-source"
    release="$E/$model"
    "$V/bin/packing-ml" fixture --model "$model" --out "$training"
    "$V/bin/packing-ml" export --source "$training/training.json" --out "$release"
    for device in cpu cuda; do
        "$V/bin/packing-ml" check --weights "$release/model.safetensors" \
            --vectors "$training/vectors.json" --device "$device" --benchmark
    done
done
```

The reference process trains a bias-free FP32 linear layer with masked
mean squared error for 180 gradient steps. The fixtures use the same 64
generated eight-position windows. Seed 17 learns negative x and seed 29
learns positive x. The 16 held-out windows have translations and mirrors.
These weights test the wiring. They provide no evidence of packing quality.
Keep training files and model releases outside the source tree.

A successful check exits 0. Each valid score must match the original
training-process score within 1e-5 and each first choice must match.
The benchmark alternates training and release predictors for five rounds
of 100 batches. Each batch repeats the held-out set twice, uses host inputs
and host outputs, and synchronizes CUDA. The nearest-rank p95 gate uses
the median over five rounds and a 50 ms limit. Report the largest CUDA
reservation separately against 4 GiB. Measure cold process startup separately.
Omit `--benchmark` to check a copied reference without the source checkpoint.

## Public contract

The model accepts float32 [B,K,4] in the following order. The valid mask
is Boolean [B,K]. Only visible, eligible positions participate in ranking.

| Column | Meaning |
|---|---|
| x_container_m | Settled centre x in container_link, metres |
| y_container_m | Settled centre y in container_link, metres |
| z_container_m | Absolute settled centre z in container_link, metres |
| swapped_xy | 0 for wdh and 1 for dwh |

Normalization is the identity. Padding and unknown support have a false
mask and a null reference score. The controller owns measured support,
grasp eligibility, cutoffs, request identity and the observation digest.
It must never offer unknown space as free. IDs and future boxes are
excluded from the network. This model has no authority to admit a pose.

The default geometry is the normalized kernel hash for
`scene_tf_deploy_update.yaml`. Supply the same explicit `--geometry` hash
to `fixture` and `check` to test a different scene. A different hash alone
does not validate physical compatibility. An incorrect hash, modified
feature order or mismatched bytes exits 2. Both the release and training
paths must have their original companion files. The loader validates
the safetensors bytes against the adjacent manifest and its embedded
schema digest. These digests identify local artifacts. They cannot
authenticate the producer of an untrusted pair.

## Frozen H compatibility

```bash
"$V/bin/packing-ml" inspect-h --plan "$HOME/work/elfin_e2e/artifacts/h-rloo-v12-cosine-conv-delta-swept-20261212/run/plan.json"
```

Expected exit 3 means incompatible. The check hashes the fixed H-s29
initial and cohort 64 checkpoints and training source files without
deserializing either checkpoint. Missing or changed files exit 2.

| H input | Source in the frozen training package | PE-v1 availability |
|---|---|---|
| Placed objects and queue of up to five | channel_policy_model.py lines 89 and 162 | Current box only |
| Dimensions, poses, yaw, placed mask | channel_space_observation.py lines 39 to 48 | Candidate poses only |
| Seven-channel heightmap | channel_space_observation.py lines 58 and 247 | No layout tensor |
| Training extents in metres | plan.json task.size_m | Different axes and height |

## Private worker protocol

Start one worker before accepting a decision. Supply the active normalized
scene hash. Use a clean environment without ROS or the training repository
on the module path.

```bash
"$V/bin/packing-ml" serve --weights "$E/WA/model.safetensors" --geometry "$GEOMETRY"
```

The process defaults to CPU. It reads both model files once. After a
successful inference probe it writes a JSON object with `type=ready` and
the full model `receipt`. Replacing either file has no effect until the
next process. The client must compare the receipt to the selected artifact
before sending the first decision.

Use UTF-8 JSON Lines on private stdin and stdout pipes. Each packet,
including the newline, has a 1 MiB limit. Send one request at a time.
Filter the window to 1 through 4096 eligible, unique string IDs. A client
that has no eligible positions must handle the empty window locally.
For example, a rank request can contain two positions.

```json
{"type":"rank","request_id":"run-1","window":"w1","ids":["a","b"],"features":[[-0.2,0,0.65,0],[0.2,0,0.65,1]],"valid":[true,true]}
```

The response has `type=scores`, the same `request_id`, `window`, and
`ids`, and one finite score per ID in request order. The controller checks
the response identity and applies the selected ranking policy. Invalid
input yields `type=error` and exit 2. EOF between requests exits 0.
The parent enforces the smaller of 250 ms and the remaining decision time,
including transport and queuing. On cancellation, timeout, or protocol
failure it must terminate and reap the process and refuse dispatch.
