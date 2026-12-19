"""Exchange CDR files and time identical 100-round batches in each installation."""
import argparse
import gc
import hashlib
import inspect
import json
from pathlib import Path
from time import perf_counter_ns

from luggage_msgs.msg import DetectionFrame
from rclpy.serialization import deserialize_message, serialize_message

FRAMES = {
    "4a25856c93": "bd4b170f93a1b2f07752ed04c57566884fe9488865c9cd242e8b08d45f59a54f",
    "0dc66dcceb": "a8e2b9103303b6a1ed13746e9b03390ce66ad527098e9932be05610dc4292065",
}


def fixtures(group, root):
    if group == "legacy":
        for name, digest in FRAMES.items():
            raw = (root / name / "frame.cdr").read_bytes()
            if hashlib.sha256(raw).hexdigest() != digest:
                raise ValueError(f"unexpected DetectionFrame input {name}")
            yield name, deserialize_message(raw, DetectionFrame)
        return

    from payloads import messages, sample, services
    classes = messages() + [c for s in services() for c in (s.Request, s.Response)]
    for cls in classes:
        yield cls.__name__ + "-default", cls()
        yield cls.__name__ + "-sample", sample(cls)


def exchange(folder, source, name, obj):
    data = serialize_message(obj)
    if source is None:
        (folder / (name + ".cdr")).write_bytes(data)
        return
    incoming = (source / (name + ".cdr")).read_bytes()
    if len(data) != len(incoming) or deserialize_message(incoming, type(obj)) != obj:
        raise ValueError(f"{name} field or length mismatch")
    try:
        deserialize_message(incoming[:4], type(obj))
    except RuntimeError:
        return
    raise ValueError(f"{name} accepted a header-only frame")


def measure(obj):
    cls = type(obj)
    outputs = []
    start = perf_counter_ns()
    for _ in range(100):
        raw = serialize_message(obj)
        outputs.append((len(raw), deserialize_message(raw, cls)))
    elapsed = perf_counter_ns() - start
    if any(size != len(raw) or decoded != obj for size, decoded in outputs):
        raise ValueError(f"round trip failed for {cls.__name__}")
    return dict(batch_ns=elapsed, count=len(outputs), size=len(raw))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["write", "read", "time"])
    parser.add_argument("group", choices=["legacy", "study"])
    parser.add_argument("frames", type=Path)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--source", type=Path)
    args = parser.parse_args()
    if (args.source is not None) != (args.mode == "read"):
        parser.error("supply --source only when reading peer data")
    args.folder.mkdir(parents=True)
    cases = list(fixtures(args.group, args.frames))
    schema = {}
    for name, obj in cases:
        cls = type(obj)
        source = Path(inspect.getfile(cls)).resolve()
        if not source.is_relative_to(Path.cwd() / "install/luggage_msgs"):
            raise ValueError(f"wrong overlay for {name}: {source}")
        schema[name] = [cls.__name__, cls.get_fields_and_field_types()]
    (args.folder / "schema.json").write_text(json.dumps(schema, indent=2))
    if args.mode == "read" and schema != json.loads((args.source / "schema.json").read_text()):
        raise ValueError("generated types differ")
    with (args.folder / "cases.jsonl").open("x") as log:
        if args.mode == "time":
            gc.collect()
            gc.disable()
            for _, obj in cases:
                measure(obj)
        for name, obj in cases:
            row = dict(case=name, mode=args.mode)
            if args.mode == "time":
                row.update(measure(obj))
            else:
                exchange(args.folder, args.source, name, obj)
            print(json.dumps(row), file=log, flush=True)


if __name__ == "__main__":
    main()
