import numpy as np
import pytest
from integrity import check_ptp, check_windows, get_truth


def test_ptp(tmp_path):
    p = tmp_path / "ptp.csv"
    header = "stamp_ns,locked,lidar_minus_host_ns,source\n"
    p.write_text(header + "0,1,42,sensor\n1000000000,1,-45,sensor\n")
    assert check_ptp(tmp_path, 1, 1000000000)[-1] == 45
    with pytest.raises(ValueError):
        check_ptp(tmp_path, 1, 1000000001)
    p.write_text(header + "0,0,42,sensor\n1000000000,1,-45,sensor\n")
    with pytest.raises(ValueError):
        check_ptp(tmp_path, 1, 100)


def test_windows(tmp_path):
    p = tmp_path / "windows.csv"
    rows = ["phase,speed,lower_ns,upper_ns"]
    i = 0
    for phase in ("plate", "step", "removed"):
        for speed in ("slow", "fast"):
            rows.append(f"{phase},{speed},{i},{i + 1000000000}")
            i += 1000000000
    p.write_text("\n".join(rows) + "\n")
    s = np.arange(0, i, 100000000)
    scans = np.c_[s, s + 90000000]
    j = np.arange(0, i + 1, 20000000)
    assert len(check_windows(tmp_path, j, scans)[0]) == 6
    with pytest.raises(ValueError):
        check_windows(tmp_path, j[1:], scans)
    with pytest.raises(ValueError):
        check_windows(tmp_path, np.delete(j, [2, 3, 4]), scans)
    with pytest.raises(ValueError):
        check_windows(tmp_path, j, scans[:-10])


def test_step(tmp_path):
    p = tmp_path / "truth.csv"
    header = (
        "object,"
        + ",".join(f"c{i}_{axis}_mm" for i in range(1, 5) for axis in "xyz")
        + ",measurement_uncertainty_mm,instrument\n"
    )
    for height in (25, 10):
        p.write_text(
            header
            + "plate,0,0,0,100,0,0,100,100,0,0,100,0,1,synthetic\n"
            + f"step,10,10,{height},50,10,{height},50,50,{height},10,50,{height},1,synthetic\n"
        )
        if height == 25:
            assert get_truth(tmp_path)[1] == [25] * 4
        else:
            with pytest.raises(ValueError):
                get_truth(tmp_path)


def test_mark_rejects_duplicate(tmp_path):
    import subprocess
    import sys
    from pathlib import Path

    here = Path(__file__).resolve().parent
    file = tmp_path / "windows.csv"
    file.write_bytes((here / "windows.csv").read_bytes())
    command = [sys.executable, str(here / "mark.py"), str(tmp_path), "plate", "slow"]
    assert subprocess.run(command + ["end"], check=False).returncode != 0
    subprocess.run(command + ["begin"], check=True)
    subprocess.run(command + ["end"], check=True)
    finished = file.read_bytes()
    assert subprocess.run(command + ["end"], check=False).returncode != 0
    assert file.read_bytes() == finished


def test_layout():
    from types import SimpleNamespace

    from integrity import validate_layout

    fields = [
        SimpleNamespace(name=name, offset=offset, datatype=kind, count=1)
        for name, offset, kind in [
            ("x", 0, 7),
            ("y", 4, 7),
            ("z", 8, 7),
            ("line", 17, 2),
            ("timestamp", 18, 8),
        ]
    ]
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id="livox_frame"),
        fields=fields,
        point_step=26,
        width=1,
        height=1,
        row_step=26,
        is_bigendian=False,
        data=bytes(26),
    )
    validate_layout(msg)
    msg.is_bigendian = True
    with pytest.raises(ValueError):
        validate_layout(msg)
    msg.is_bigendian = False
    msg.fields = fields[3:]
    with pytest.raises(ValueError):
        validate_layout(msg)
