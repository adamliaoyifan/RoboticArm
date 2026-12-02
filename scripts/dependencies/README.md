# Third-party Python dependency deployment

`deploy_python_deps.sh --ws WORKSPACE` deploys to
`third_party/python/pydeps-frozen` using model assets from
`artifacts/production/install`. It preserves the existing bootstrap, dependency
hashing and user-site isolation behavior. New deployment receipts are written
inside the dependency prefix; only explicit historical compatibility mode
updates the old ST09 acceptance manifest. This is an explicit provisioning
operation, never something to run for every box.

The old `scripts/st09_i/deploy_python_deps.sh` forwards with `--legacy-layout`
for historical callers, retaining their old `pydeps-frozen` and `install-st09`
paths. The ST09 freeze/verify tools still use their original acceptance manifest;
they are historical proof tools, not certification of a new deployment.
Do not invoke them on shared mutable caches during routine startup.

Existing frozen dependencies must retain their recorded identity. Supply their
absolute path through `--semantic-deps` / `semantic_pydeps_dir` when replaying a
frozen run. Do not move a frozen prefix and silently rewrite its receipt.
