# Offline semantic assets

Canonical source directory: `third_party/perception/vendor/`.

- `yolov8s-world.pt`: YOLO-World checkpoint.
- `clip_pkg/`: ultralytics CLIP Python package.
- `deps/`: CLIP Python dependencies (interpreter-specific).
- `clip_models/ViT-B-32.pt`: CLIP text encoder checkpoint.

Provision from the repository root with:

```sh
bash src/luggage_perception/scripts/download_yolo_world.sh
bash src/luggage_perception/scripts/setup_clip_vendor.sh
```

Both scripts support `LUGGAGE_SEMANTIC_VENDOR_DIR`; configure CMake with
`-DLUGGAGE_SEMANTIC_VENDOR_DIR=/absolute/path` for the same override.
CMake installs YOLO into `share/luggage_perception/models/` and CLIP into
`share/luggage_perception/vendor/`. Closed-loop launch continues to resolve
these installed assets; explicit semantic model/vendor launch arguments override.
Runtime CLIP source lookup supports `LUGGAGE_CLIP_VENDOR_DIR`. CLIP loads from
`clip_models` directly without a user-cache symlink.

Local compatibility symlinks at the former source locations preserve existing
symlink installs. They contain no duplicate checkpoints and are not needed for
new builds. Root `yolov8s-world.pt` is also a local compatibility symlink.
Large checkpoints and downloaded packages remain ignored by Git.
