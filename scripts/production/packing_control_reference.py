#!/usr/bin/python3
"""Send a frozen P12 case to the isolated CPU Newton simulation process."""

import argparse
from pathlib import Path
import os
import subprocess


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--world", default="replay")
    parser.add_argument("--fault")
    parser.add_argument("--python", type=Path, required=True, help="absolute interpreter with Newton wheel")
    args = parser.parse_args()
    if not args.python.is_absolute():
        parser.error("use an absolute environment path")
    command = [str(args.python), "-I", "-m", "packing_newton.devices.control",
               "--case", str(args.case.resolve()), "--out", str(args.out.resolve()), "--world", args.world]
    if args.fault:
        command.extend(["--fault", args.fault])
    env = dict(HOME=os.environ["HOME"], PATH="/usr/bin:/bin", LANG="C.UTF-8",
               CUDA_VISIBLE_DEVICES="", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
    return subprocess.run(command, env=env, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
