"""Command line for the isolated model environment."""

import argparse
import sys
from pathlib import Path

import torch
from safetensors import SafetensorError

from packing_ml.contract import DEPLOY_GEOMETRY, VARIANTS, encode
from packing_ml.export import export
from packing_ml.export.check import check
from packing_ml.fixtures import train
from packing_ml.fixtures.legacy import inspect_h
from packing_ml.serve import serve


def commands():
    parser = argparse.ArgumentParser(prog="packing-ml")
    sub = parser.add_subparsers(dest="command", required=True)
    fixture = sub.add_parser("fixture", help="train a W wiring fixture")
    fixture.add_argument("--model", required=True, choices=VARIANTS)
    fixture.add_argument("--geometry", default=DEPLOY_GEOMETRY)
    fixture.add_argument("--out", type=Path, required=True)
    publish = sub.add_parser("export", help="export a training JSON and reference scores")
    publish.add_argument("--source", type=Path, required=True)
    publish.add_argument("--out", type=Path, required=True)
    verify = sub.add_parser("check", help="compare release scores with original vectors")
    verify.add_argument("--weights", type=Path, required=True)
    verify.add_argument("--geometry", default=DEPLOY_GEOMETRY)
    verify.add_argument("--device", default="cpu", choices=("cpu", "cuda"))
    verify.add_argument("--vectors", type=Path, required=True)
    verify.add_argument("--benchmark", action="store_true")
    legacy = sub.add_parser("inspect-h", help="check frozen H compatibility without loading a model")
    legacy.add_argument("--plan", dest="path", type=Path, required=True)
    worker = sub.add_parser("serve", help="run one private ranking session on stdin and stdout")
    worker.add_argument("--weights", type=Path, required=True)
    worker.add_argument("--geometry", required=True)
    worker.add_argument("--device", default="cpu", choices=("cpu", "cuda"))
    return parser.parse_args()


def main():
    args = vars(commands())
    command = args.pop("command")
    torch.set_num_threads(1)
    torch.set_float32_matmul_precision("highest")
    try:
        if command == "serve":
            serve(**args)
            return 0
        action = {"fixture": train, "export": export, "check": check, "inspect-h": inspect_h}
        result = action[command](**args)
        print(encode(result).decode())
        if result.get("status") == "incompatible":
            return 3
        return 0 if result.get("benchmark", {}).get("passed", True) else 1
    except (OSError, ValueError, TypeError, RuntimeError, LookupError, OverflowError, SafetensorError) as exc:
        stream = sys.stdout if command == "serve" else sys.stderr
        print(encode(dict(type="error", error=str(exc)[:512])).decode(), file=stream, flush=True)
        return 2
