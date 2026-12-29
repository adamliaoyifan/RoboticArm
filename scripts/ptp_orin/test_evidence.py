import json
from types import SimpleNamespace

import pytest

from host import NS, assess, clock_fields, host_check, read_clock
from observe import Samples
from report import device_check, joint_brackets


GM = "123456.fffe.654321"
PMC = f"""
 sending: GET DEFAULT_DATA_SET
 {GM}-0 seq 0 RESPONSE MANAGEMENT DEFAULT_DATA_SET
    clockIdentity {GM}
    domainNumber 8
 {GM}-0 seq 1 RESPONSE MANAGEMENT PARENT_DATA_SET
    grandmasterIdentity {GM}
 {GM}-1 seq 2 RESPONSE MANAGEMENT PORT_PROPERTIES_NP
    portIdentity {GM}-1
    portState MASTER
    timestamping HARDWARE
    interface eno1
 {GM}-0 seq 3 RESPONSE MANAGEMENT TIME_PROPERTIES_DATA_SET
    currentUtcOffset 37
    currentUtcOffsetValid 1
    ptpTimescale 1
"""


def host_row(tick=0):
    t = 1700000000 * NS + tick * NS
    return dict(clock_fields(PMC), device="/dev/ptp5", before_ns=t, after_ns=t+100,
                mono_ns=5 * NS + tick * NS, phc_ns=t+37*NS+25,
                expected=dict(iface="eno1", domain=8, gm=GM, phc_minus_utc_s=37))


def test_only_local_management_gets(monkeypatch):
    def run(args, **kwargs):
        assert args[:6] == ["pmc", "-u", "-b", "0", "-d", "8"]
        assert args[6:8] == ["-s", "/tmp/socket"]
        assert args[8] == "-i"
        assert len(args[10:]) == 4 and all(s.startswith("GET ") for s in args[10:])
        assert kwargs["timeout"] <= 2
        return SimpleNamespace(stdout=PMC)
    monkeypatch.setattr("host.subprocess.run", run)
    assert read_clock(8, "/tmp/socket")["clockIdentity"] == GM


@pytest.mark.parametrize("reply", ["", "sending: GET DEFAULT_DATA_SET", PMC + PMC])
def test_unsuitable_management_reply(reply):
    with pytest.raises(ValueError):
        clock_fields(reply)


def test_phc_is_bracketed_and_sign_is_explicit():
    row = host_row()
    assert assess(row, None) == []
    assert (row["offset_low_ns"], row["offset_high_ns"]) == (-75, 25)
    row["expected"]["phc_minus_utc_s"] = -37
    assert set(assess(row, None)) == {"time_scale", "phc_or_read_width"}


@pytest.mark.parametrize("key,value,reason", [
    ("portState", "SLAVE", "role_or_timestamping"),
    ("timestamping", "SOFTWARE", "role_or_timestamping"),
    ("currentUtcOffsetValid", "0", "time_scale"),
    ("domainNumber", "0", "network"),
    ("interface", "eth1", "network"),
    ("grandmasterIdentity", "aa", "grandmaster"),
    ("device", "/dev/ptp6", "identity_change"),
    ("mono_ns", 10*NS, "host_gap"),
])
def test_wrong_or_changed_source(key, value, reason):
    row = host_row(1)
    row[key] = value
    assert reason in assess(row, host_row())


def test_wall_clock_step_is_visible_even_if_phc_follows():
    row = host_row(1)
    for key in ("before_ns", "after_ns", "phc_ns"):
        row[key] += 10_000_000
    assert assess(row, host_row()) == ["realtime_step"]


def test_host_does_not_qualify_lidar(tmp_path):
    rows = [host_row(i) for i in range(4)]
    begin, end = rows[1]["before_ns"], rows[2]["after_ns"]
    target = tmp_path / "host.jsonl"
    target.write_text("".join(json.dumps(r)+"\n" for r in rows))
    assert host_check(tmp_path, begin, end)["state"] == "WITHIN_HOST_LIMITS"
    assert host_check(tmp_path, begin-2*NS, end)["issues"] == ["host_coverage"]
    assert device_check(tmp_path, begin, end)["state"] == "UNKNOWN"
    rows[1]["grandmasterIdentity"] = "123456.fffe.777777"
    target.write_text("".join(json.dumps(r)+"\n" for r in rows))
    assert host_check(tmp_path, begin, end)["issues"] == ["grandmaster"]
    target.write_text('{"host": "UNKNOWN"}\n')
    assert host_check(tmp_path, begin, end)["state"] == "UNKNOWN"


def test_lidar_lock_is_required_throughout_the_recording(tmp_path):
    text = ("stamp_ns,locked,lidar_minus_host_ns,source\n"
            "0,1,-200,livox_ptp:LAB123\n1000000000,1,300,livox_ptp:LAB123\n"
            "2000000000,1,100,livox_ptp:LAB123\n")
    target = tmp_path / "ptp.csv"
    target.write_text(text)
    assert device_check(tmp_path, 1, 2*NS)["state"] == "WITHIN_U1_LIMITS"
    assert host_check(tmp_path, 1, 2*NS)["state"] == "UNKNOWN"
    for trace in ("", text.replace(",1,300", ",0,300"), text.replace("livox_ptp:LAB123", "host")):
        target.write_text(trace)
        assert device_check(tmp_path, 1, 2*NS)["state"] == "REJECTED"


@pytest.mark.parametrize("key,bad", [("phc_ns", float("nan")), ("before_ns", True),
                                     ("mono_ns", -1), ("after_ns", float("inf"))])
def test_host_check_rejects_invalid_samples(tmp_path, key, bad):
    rows = [host_row(i) for i in range(3)]
    rows[0][key] = bad
    (tmp_path/"host.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
    t = rows[1]["before_ns"]
    assert host_check(tmp_path, t, t+NS)["state"] == "REJECTED"


def test_zero_interval_is_not_an_offset_measurement(tmp_path):
    row = host_row()
    row["before_ns"] = row["after_ns"] = row["mono_ns"] = 0
    row["phc_ns"] = 37*NS
    (tmp_path/"host.jsonl").write_text(json.dumps(row)+"\n")
    assert host_check(tmp_path, 0, 0)["state"] == "REJECTED"


def test_joint_brackets_apply_to_entire_scan():
    ms = 1_000_000
    spans = [(1, 51*ms), (0, 50*ms), (50*ms, 101*ms), (101*ms, 102*ms)]
    assert joint_brackets([0, 50*ms, 101*ms], spans) == [
        ("joint_gap", 51*ms), ("covered", 50*ms),
        ("joint_gap", 51*ms), ("unbracketed", None)]
    assert joint_brackets([0, 4, 3], [(0, 2)]) == [("joint_order", None)]
    assert joint_brackets([], [(0, 2)]) == [("missing_joints", None)]


def test_invalid_or_stale_metadata_is_never_reused():
    log = Samples(50)
    log.metadata("cps", '{"schema":"elfin_cps_telemetry/v6"}', 5.)
    assert log.summary(5.)["cps"]["pose_stamp_source"] is None
    assert log.summary(6.)["cps"] is None
    log.metadata("camera", '{"epoch":0,"quality":"unlocked"}', 6.)
    log.metadata("camera", '{"epoch":0,"quality":"locked"}', 6.1)
    assert log.summary(6.2)["faults"] == {"camera:unlocked": 1, "camera:lock_change": 1}
    log.metadata("camera", '[]', 6.3)
    assert log.summary(6.3)["d555"] is None
    assert log.summary(6.3)["lidar_ptp"] == "UNKNOWN"


def test_reset_breaks_pairs_on_clock_rollback_and_camera_restart():
    log = Samples(100)
    log.add("color", NS, NS, 1.)
    log.add("imu", NS, NS, 1.)
    log.add("imu", NS-5, NS, 1.1)
    log.add("depth", NS, NS, 1.2)
    assert log.summary(1.6)["pairs"] == {"matched": 0, "unmatched": 1}
    log.metadata("camera", '{"epoch":0,"quality":"locked"}', 1.6)
    log.metadata("camera", '{"epoch":1,"quality":"locked"}', 1.7)
    assert log.summary(1.8)["epoch"] == 2
    assert log.summary(1.8)["streams"]["depth"]["issues"] == ["missing"]


def test_callback_log_preserves_epoch_and_both_clocks(monkeypatch):
    from observe import OrinObserver

    captured = []
    node = SimpleNamespace(samples=Samples(50), arrivals=SimpleNamespace(writerow=captured.append))
    monkeypatch.setattr("observe.time.time_ns", lambda: 7 * NS)
    monkeypatch.setattr("observe.time.monotonic_ns", lambda: 5 * NS)
    on_cloud = OrinObserver.receiver(node, "lidar")
    for sec in (4, 3):
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=50)))
        on_cloud(msg)
    assert [tuple(row) for row in captured] == [
        (0, 4*NS + 50, 7*NS, 5*NS), (1, 3*NS + 50, 7*NS, 5*NS)]


def test_camera_cannot_pair_across_relock_in_same_device_epoch():
    log = Samples(50)
    log.metadata("camera", '{"epoch":0,"quality":"locked"}', 1.)
    log.add("color", NS, NS, 1.)
    log.metadata("camera", '{"epoch":0,"quality":"unlocked"}', 1.1)
    log.metadata("camera", '{"epoch":0,"quality":"locked"}', 1.2)
    log.add("depth", NS, NS, 1.3)
    status = log.summary(1.6)
    assert status["pairs"]["matched"] == 0
    assert status["faults"]["camera:unlocked"] == 1


def test_cps_protocol_is_not_evidence_for_selected_joint_rate():
    log = Samples(100)
    log.metadata("cps", '{"schema":"elfin_cps_telemetry/v6","rate_hz_set":50}', 1.)
    status = log.summary(1.1)
    assert status["faults"]["cps:rate_mismatch"] == 1
    assert status["cps"]["rate_hz_set"] == 50
    assert status["cps"]["pose_rtt_ms"] is None
