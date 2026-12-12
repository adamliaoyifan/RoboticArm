"""Run N1 in separate processes and evaluate its wall-time and memory limits."""

import argparse
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile
from time import perf_counter


def measure_run(folder: Path, manifest: Path) -> dict:
    folder.mkdir()
    command = [
        Path(sys.executable).with_name("packing-newton"), "verify", "N1",
        "--manifest", manifest, "--out", folder / "live",
    ]
    start = perf_counter()
    samples = []
    with (folder / "console.log").open("w") as log, (folder / "memory.csv").open("w") as trace:
        trace.write("elapsed_s,pid,used_mib\n")
        with subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT) as process:
            while process.poll() is None:
                output = subprocess.check_output(
                    ["nvidia-smi", "--query-compute-apps=pid,used_memory",
                     "--format=csv,noheader,nounits"], text=True, timeout=10,
                )
                for line in output.splitlines():
                    pid, used = line.split(",")
                    if int(pid) == process.pid:
                        samples.append(int(used))
                        print(perf_counter() - start, pid, int(used), sep=",", file=trace, flush=True)
                try:
                    process.wait(timeout=0.1)
                except subprocess.TimeoutExpired:
                    pass
    if process.returncode:
        raise SystemExit(f"N1 failed. See {folder / 'console.log'}")
    report = json.loads((folder / "live/result.json").read_text())
    batch = next(case for case in report["cases"] if case["id"] == "batch")
    return {
        "run": folder.name, "batch_s": batch["wall_s"], "cli_s": report["elapsed_s"],
        "sampled_process_peak_mib": max(samples, default=None),
        "pool_high_bytes": max(case["pool_high_bytes"] for case in report["cases"]),
    }


def assess(samples: list[dict], limits: dict) -> dict:
    elapsed = [s["batch_s"] for s in samples]
    median = statistics.median(elapsed)
    spread = (max(elapsed) - min(elapsed)) / median
    peak = max(s["sampled_process_peak_mib"] or 0 for s in samples)
    pool_peak = max(s["pool_high_bytes"] for s in samples)
    if max(peak * 2**20, pool_peak) > limits["max_gpu_bytes"]:
        verdict = "failed"
    elif len(samples) != limits["samples"] or not all(s["sampled_process_peak_mib"] for s in samples):
        verdict = "not_evaluated"
    elif spread > limits["max_relative_range"]:
        verdict = "not_evaluated"
    elif median > limits["max_median_s"]:
        verdict = "failed"
    else:
        verdict = "passed"
    return {"median_s": median, "range_s": [min(elapsed), max(elapsed)],
            "relative_range": spread, "peak_mib": peak, "pool_high_bytes": pool_peak, "verdict": verdict}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True)
    with tempfile.TemporaryDirectory(prefix="packing-newton-") as cache:
        os.environ["WARP_CACHE_PATH"] = str(Path(cache) / "warp")
        os.environ["CUDA_CACHE_PATH"] = str(Path(cache) / "driver")
        limits = json.loads(Path(__file__).with_name("n1.json").read_text())["performance"]
        cold = measure_run(args.out / "cold", args.manifest)
        warm = measure_run(args.out / "warmup", args.manifest)
        runs = [measure_run(args.out / f"sample-{i+1}", args.manifest) for i in range(limits["samples"])]
    result = {"cold": cold, "warmup": warm, "samples": runs, **assess(runs, limits)}
    summary = json.dumps(result, indent=2)
    (args.out / "summary.json").write_text(summary + "\n")
    print(summary)
    return 0 if result["verdict"] == "passed" else 1


if __name__ == "__main__":
    sys.exit(main())
