"""Generated production paths, independent of planning module ownership.

Historical frozen installations remain at their recorded paths. New builds use
the standard colcon build/install/log directories; never auto-select a
historical task-named overlay merely because it exists.
"""
from pathlib import Path
import argparse


def production_path(workspace: Path, kind: str) -> Path:
    if kind not in ("build", "install", "log"):
        raise ValueError(f"unknown production artifact kind: {kind}")
    return Path(workspace) / kind


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("build", "install", "log"))
    parser.add_argument("--workspace", type=Path,
                        default=Path(__file__).resolve().parents[2])
    args = parser.parse_args()
    print(production_path(args.workspace, args.kind))


if __name__ == "__main__":
    main()
