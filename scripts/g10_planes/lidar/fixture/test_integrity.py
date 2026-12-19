import numpy as np
import pytest
from integrity import check_ptp, check_windows, get_truth


def test_ptp(tmp_path):
    p = tmp_path / "ptp.csv"
    header = "stamp_ns,locked,lidar_minus_host_ns,source\n"
    p.write_text(header + "0,1,42,livox_ptp:M360_17\n1000000000,1,-45,livox_ptp:M360_17\n")
    assert check_ptp(tmp_path, 1, 1000000000)[-1] == 45
    with pytest.raises(ValueError):
        check_ptp(tmp_path, 1, 1000000001)
    p.write_text(header + "0,0,42,livox_ptp:M360_17\n1000000000,1,-45,livox_ptp:M360_17\n")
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


@pytest.mark.parametrize("gap", [20_000_000, 49_999_000, 50_000_000, 50_001_000, 60_000_000, 73_100_000])
def test_joint_gap_boundary(tmp_path, gap):
    from integrity import WINDOWS

    rows = ["phase,speed,lower_ns,upper_ns"]
    for i, (phase, speed) in enumerate(WINDOWS):
        rows.append(f"{phase},{speed},{i * 10**9},{(i+1) * 10**9}")
    (tmp_path / "windows.csv").write_text("\n".join(rows))
    starts = np.arange(0, 6_000_000_000, 100_000_000)
    scans = np.c_[starts, starts + 99_000_000]
    joints = np.r_[0, np.arange(gap, 6_000_000_000, 20_000_000), 6_000_000_000]
    if gap <= 50_000_000:
        report, _, _ = check_windows(tmp_path, joints, scans)
        assert report[0]["max_gap_ms"] == gap / 1e6
        for incomplete in (joints[1:], joints[:-1]):
            with pytest.raises(ValueError, match="unbracketed"):
                check_windows(tmp_path, incomplete, scans)
    else:
        with pytest.raises(ValueError, match="invalid joint bracket"):
            check_windows(tmp_path, joints, scans)


def ptp_file(folder, offsets, source="livox_ptp:M360_17", gap=10**9):
    rows = ["stamp_ns,locked,lidar_minus_host_ns,source"]
    rows += [f"{i * gap},1,{offset},{source}" for i, offset in enumerate(offsets)]
    path = folder / "ptp.csv"
    path.write_text("\n".join(rows))
    return path


@pytest.mark.parametrize("source", ["", "D555", "/clock_sync/master", "livox_ptp:D555", "sensor", "ptp"])
def test_ptp_rejects_substitutes(tmp_path, source):
    ptp_file(tmp_path, [0, 0], source)
    with pytest.raises(ValueError, match="device-specific"):
        check_ptp(tmp_path, 0, 10**9)


def test_ptp_limits_and_per_window_offsets(tmp_path):
    ptp_file(tmp_path, [1_000_000] * 20 + [-2_000_000])
    assert check_ptp(tmp_path, 0, 20 * 10**9)[1:] == [1e6, 2e6]
    with pytest.raises(ValueError, match="offset"):
        check_ptp(tmp_path, 18 * 10**9, 20 * 10**9)
    ptp_file(tmp_path, [0] * 20 + [-2_000_001])
    with pytest.raises(ValueError, match="offset"):
        check_ptp(tmp_path, 0, 20 * 10**9)
    ptp_file(tmp_path, [-1_000_001] * 2)
    with pytest.raises(ValueError, match="offset"):
        check_ptp(tmp_path, 0, 10**9)
    check_ptp(tmp_path, 0, 10**9, p95_ms=1.2)
    with pytest.raises(ValueError, match="limits"):
        check_ptp(tmp_path, 0, 10**9, max_ms=float("inf"))


def test_ptp_gaps_loss_and_device_change(tmp_path):
    for gap in [0, 2_000_000_001]:
        ptp_file(tmp_path, [0, 0], gap=gap)
        with pytest.raises(ValueError, match="gaps"):
            check_ptp(tmp_path, 0, gap)
    p = ptp_file(tmp_path, [0] * 3, gap=2_000_000_000)
    check_ptp(tmp_path, 0, 4_000_000_000)
    p.write_text(p.read_text().replace("2000000000,1,", "2000000000,0,"))
    with pytest.raises(ValueError, match="unlocked"):
        check_ptp(tmp_path, 1, 3_999_999_999)
    p.write_text(p.read_text().replace("M360_17", "M360_18", 1))
    with pytest.raises(ValueError, match="device-specific"):
        check_ptp(tmp_path, 1, 3_999_999_999)


@pytest.mark.parametrize("field", ["x", "y", "z", "line", "timestamp"])
def test_packed_layout(field):
    from integrity import validate_layout

    msg = make_cloud([10**18])
    f = next(item for item in msg.fields if item.name == field)
    f.offset += 1
    with pytest.raises(ValueError, match="layout"):
        validate_layout(msg)
    f.offset -= 1
    f.datatype = 1
    with pytest.raises(ValueError, match="layout"):
        validate_layout(msg)


def make_cloud(times):
    import struct
    from sensor_msgs.msg import PointCloud2, PointField

    fields = [PointField(name=name, offset=offset, datatype=kind, count=1)
              for name, offset, kind in [("x", 0, 7), ("y", 4, 7), ("z", 8, 7),
                                         ("line", 17, 2), ("timestamp", 18, 8)]]
    msg = PointCloud2(width=len(times), height=1, fields=fields, point_step=26,
                      row_step=26 * len(times), data=b"".join(struct.pack("<18xd", t) for t in times))
    msg.header.frame_id = "livox_frame"
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(times[0]), 10**9)
    return msg


def test_epoch_and_scan_span():
    from integrity import points

    epoch = 1_790_000_000_000_000_000
    # The 256 ns float64 ULP at this epoch straddles the 130 ms limit.
    points(make_cloud([epoch, epoch + 129_999_872]), epoch)
    for stamps in ([epoch, epoch + 130_000_128], [epoch, float("nan")]):
        with pytest.raises(ValueError, match="stamps"):
            points(make_cloud(stamps), epoch)
    msg = make_cloud([0, 90_000_000])
    with pytest.raises(ValueError, match="epoch"):
        points(msg, epoch)
    msg.header.stamp.sec = epoch // 10**9
    with pytest.raises(ValueError, match="stamps"):
        points(msg, epoch)
    with pytest.raises(ValueError, match="epoch"):
        points(make_cloud([epoch]), epoch + 5_000_000_000)


@pytest.mark.parametrize("field,value", [("point_step", 27), ("row_step", 25), ("height", 2),
                                         ("width", 2), ("data", bytes(25))])
def test_bad_cloud_size(field, value):
    from integrity import validate_layout

    msg = make_cloud([10**18])
    setattr(msg, field, value)
    with pytest.raises(ValueError, match="layout"):
        validate_layout(msg)


@pytest.mark.parametrize("uncertainty", [5, 5.1, -1, "nan", "inf"])
def test_bad_truth_uncertainty(tmp_path, uncertainty):
    from pathlib import Path

    header = Path(__file__).with_name("truth.csv").read_text().splitlines()[0]
    (tmp_path / "truth.csv").write_text(
        header + f"\nplate,0,0,0,100,0,0,100,100,0,0,100,0,{uncertainty},caliper\n"
        "step,10,10,25,50,10,25,50,50,25,10,50,25,1,caliper\n"
    )
    with pytest.raises(ValueError, match="uncertainty"):
        get_truth(tmp_path)
