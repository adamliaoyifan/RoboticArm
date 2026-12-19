import argparse
import csv
import time
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument("folder", type=Path)
p.add_argument("phase", choices=["plate", "step", "removed"])
p.add_argument("speed", choices=["slow", "fast"])
p.add_argument("event", choices=["begin", "end"])
a = p.parse_args()
stamp = time.time_ns()
file = a.folder / "windows.csv"
with file.open() as f:
    table = list(csv.DictReader(f))
(row,) = [r for r in table if (r["phase"], r["speed"]) == (a.phase, a.speed)]
key = "lower_ns" if a.event == "begin" else "upper_ns"
if row[key] or (a.event == "end" and not row["lower_ns"]):
    raise SystemExit("Duplicate or out-of-order event")
row[key] = str(stamp)
temp = file.with_suffix(".tmp")
with temp.open("x") as out:
    w = csv.DictWriter(out, fieldnames=list(row))
    w.writeheader()
    w.writerows(table)
temp.replace(file)
print(a.phase, a.speed, a.event, stamp)
