"""Sample a local Orin grandmaster through read-only LinuxPTP and PHC interfaces."""

import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
import time

NS = 1_000_000_000
PHC_LIMIT_NS = 1_000_000
IFACE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}")
GM_ID = re.compile(r"[0-9a-f]{6}\.[0-9a-f]{4}\.[0-9a-f]{6}")
FIELDS = ("clockIdentity", "domainNumber", "grandmasterIdentity", "portIdentity",
          "portState", "timestamping", "interface", "currentUtcOffset",
          "currentUtcOffsetValid", "ptpTimescale")


def clock_fields(text):
    fields = {}
    for line in text.splitlines():
        pair = line.split()
        if pair and pair[0] in FIELDS:
            key = pair[0]
            if len(pair) != 2 or key in fields:
                raise ValueError(f"ambiguous pmc field {key}")
            fields[key] = pair[1]
    missing = set(FIELDS) - fields.keys()
    if missing:
        raise ValueError(f"missing pmc fields {sorted(missing)}")
    return fields


def read_clock(domain, socket):
    with tempfile.TemporaryDirectory(prefix="orin-pmc-") as folder:
        cmd = ["pmc", "-u", "-b", "0", "-d", str(domain), "-s", socket,
               "-i", f"{folder}/client", "GET DEFAULT_DATA_SET", "GET PARENT_DATA_SET",
               "GET PORT_PROPERTIES_NP", "GET TIME_PROPERTIES_DATA_SET"]
        response = subprocess.run(cmd, check=True, text=True, capture_output=True, timeout=2)
    return clock_fields(response.stdout)


def read_phc(fd):
    clock_id = (~fd << 3) | 3
    before = time.time_ns()
    phc = time.clock_gettime_ns(clock_id)
    after = time.time_ns()
    return dict(before_ns=before, phc_ns=phc, after_ns=after, mono_ns=time.monotonic_ns())


def assess(row, previous):
    cfg = row["expected"]
    iface, domain = cfg["iface"], cfg["domain"]
    expected_gm, offset_s = cfg["gm"], cfg["phc_minus_utc_s"]
    if (not IFACE.fullmatch(iface) or not GM_ID.fullmatch(expected_gm)
            or type(domain) is not int or not 0 <= domain <= 255 or type(offset_s) is not int
            or not re.fullmatch(r"/dev/ptp[0-9]+", row["device"])):
        raise ValueError("invalid host clock identity")
    for key in ("mono_ns", "before_ns", "after_ns", "phc_ns"):
        if type(row[key]) is not int or row[key] <= 0:
            raise ValueError(f"invalid clock reading {key}")
    issues = []
    if row["interface"] != iface or row["domainNumber"] != str(domain):
        issues.append("network")
    if row["portState"] != "MASTER" or row["timestamping"] != "HARDWARE":
        issues.append("role_or_timestamping")
    if (row["grandmasterIdentity"] != expected_gm or row["clockIdentity"] != expected_gm
            or not re.fullmatch(re.escape(expected_gm) + r"-[1-9]\d*", row["portIdentity"])):
        issues.append("grandmaster")
    if (row["ptpTimescale"] != "1" or row["currentUtcOffsetValid"] != "1"
            or row["currentUtcOffset"] != str(offset_s)):
        issues.append("time_scale")
    before, after = row["before_ns"], row["after_ns"]
    target = row["phc_ns"] - offset_s * NS
    row["offset_low_ns"], row["offset_high_ns"] = target - after, target - before
    if after < before or max(abs(target-after), abs(target-before)) > PHC_LIMIT_NS:
        issues.append("phc_or_read_width")
    if previous:
        if any(previous[k] != row[k] for k in ("expected", "device", "portIdentity")):
            issues.append("identity_change")
        elapsed = row["mono_ns"] - previous["mono_ns"]
        if elapsed <= 0 or elapsed > 2 * NS:
            issues.append("host_gap")
        if abs(after - previous["after_ns"] - elapsed) > PHC_LIMIT_NS:
            issues.append("realtime_step")
    return issues


def host_check(folder, begin, end):
    if folder is None or not (folder / "host.jsonl").is_file():
        return dict(state="UNKNOWN", reason="no Orin host trace")
    try:
        with (folder / "host.jsonl").open() as stream:
            rows = [json.loads(line) for line in stream]
        if not rows or any(r.get("host") == "UNKNOWN" for r in rows):
            return dict(state="UNKNOWN", reason="unfinished or unavailable host trace")
        if len(rows) < 2 or end <= begin:
            raise ValueError("no elapsed interval to compare")
        issues = set()
        previous = None
        for row in rows:
            issues.update(assess(row, previous))
            previous = row
        if rows[0]["after_ns"] > begin or rows[-1]["before_ns"] < end:
            issues.add("host_coverage")
        maximum = max(max(abs(r["offset_low_ns"]), abs(r["offset_high_ns"])) for r in rows)
        return dict(state="REJECTED" if issues else "WITHIN_HOST_LIMITS", issues=sorted(issues),
                    expected=rows[0]["expected"], n=len(rows), max_abs_bound_ns=maximum)
    except (AttributeError, ValueError, KeyError, TypeError) as error:
        return dict(state="REJECTED", reason=str(error))


def collect(args, output):
    ports = list(Path("/sys/class/net", args.iface, "device/ptp").glob("ptp[0-9]*"))
    if len(ports) != 1:
        raise ValueError("interface must map to one hardware clock via sysfs")
    device = Path("/dev", ports[0].name)
    with device.open("rb", buffering=0) as clock:
        previous = None
        latched = set()
        start = time.monotonic_ns()
        for i in range(args.seconds):
            due = start + i * NS
            time.sleep(max(0, due-time.monotonic_ns()) / NS)
            row = read_clock(args.domain, args.socket)
            row.update(read_phc(clock.fileno()), device=str(device),
                       expected=dict(iface=args.iface, domain=args.domain, gm=args.gm,
                                     phc_minus_utc_s=args.phc_minus_utc_s))
            issues = assess(row, previous)
            latched.update(issues)
            row.update(issues=issues, latched=sorted(latched))
            print(json.dumps(row), file=output, flush=True)
            previous = row
    return sorted(latched)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--iface", required=True)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--gm", required=True, help="Expected local ID in pmc notation")
    parser.add_argument("--phc-minus-utc-s", required=True, type=int)
    parser.add_argument("--socket", default="/var/run/ptp4l")
    parser.add_argument("--seconds", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if (not IFACE.fullmatch(args.iface)
            or not 0 <= args.domain <= 255 or not 2 <= args.seconds <= 3600
            or not GM_ID.fullmatch(args.gm)):
        parser.error("check interface, domain, GM ID and duration (2..3600 s)")
    with args.out.open("x") as out:
        try:
            issues = collect(args, out)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print(json.dumps({"host": "UNKNOWN", "reason": str(error)}), file=out)
            raise SystemExit(f"host UNKNOWN: {error}") from error
    print(json.dumps(dict(host_issues=issues, lidar_ptp="UNKNOWN")))
    if issues:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
