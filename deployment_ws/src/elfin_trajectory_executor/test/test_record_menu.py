from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from elfin_trajectory_executor import record_menu
from elfin_trajectory_executor.record_topics import PRESETS


def samples(ids, *, failures=None):
    readings = {
        key: SimpleNamespace(count=20, hz=10.0, bytes_per_second=1000000,
                             issue=(failures or {}).get(key, ""))
        for key in ids
    }
    return SimpleNamespace(readings=readings, error="")


def run(*keys, **options):
    answers = iter(keys)
    display = []
    options.setdefault("probe", samples)
    options.setdefault("jazzy", False)
    options.setdefault("mcap", True)
    options.setdefault("has_recorder", True)
    args = record_menu.choose(read_line=lambda: next(answers), write=display.append, **options)
    return args, "\n".join(display)


def test_default_attach_is_four_enters_with_raw_live_observations():
    probe = Mock(side_effect=samples)
    args, screen = run("", "", "", "", probe=probe, out="/tmp", name="录像 1")
    assert args == ["continuous", "--topics", "raw", "-o", "/tmp", "-n", "录像 1",
                    "--storage", "mcap"]
    probe.assert_called_once_with(PRESETS["raw"])
    for word in ("Ubuntu", "ROS", "域", "可用", "MCAP", "RGB", "Depth", "彩色内参",
                 "深度内参", "IMU", "LiDAR", "关节", "TF", "10.0 Hz", "16.00 MB/s",
                 "57.60 GB/h", "/tmp/录像 1"):
        assert word in screen
    assert "本机是否发布" not in screen
    assert "/luggage/semantic/" not in screen


def test_driver_modes_disabled_even_if_typed_and_back_never_launches():
    probe = Mock()
    args, screen = run("2", "real", "4", "", "b", "q", probe=probe)
    assert args is None
    assert "不可用" in screen and "Jazzy" in screen
    probe.assert_not_called()


@pytest.mark.parametrize("key,topic", [("1", "raw"), ("2", "motion"), ("3", "pick"), ("4", "occ")])
def test_annotated_choices_use_existing_presets(key, topic):
    probe = Mock(side_effect=samples)
    args, _ = run("1", "1", key, "", probe=probe)
    assert args[:3] == ["continuous", "--topics", topic]
    probe.assert_called_once_with(PRESETS[topic])


def test_attach_advanced_native_occ_offers_map_receipts():
    probe = Mock(side_effect=samples)
    args, screen = run("", "", "a", "4", "", probe=probe)
    assert "地图回执" in screen
    assert args[:3] == ["continuous", "--topics", "native_occ"]
    probe.assert_called_once_with(PRESETS["native_occ"])


def test_only_selected_custom_topics_probed_and_hidden_until_requested():
    probe = Mock(side_effect=samples)
    args, screen = run("", "", "d", "6", "23,19", "", "", probe=probe)
    assert args[2] == "color_info,color_raw"
    assert "/camera/d555/color/image_raw" in screen
    assert "23" in screen and "19" in screen
    probe.assert_called_once_with(("color_info", "color_raw"))
    review = screen.split("4/4")[-1]
    assert "深度内参" not in review and "LiDAR" not in review


def test_custom_rejects_invalid_selection_and_only_context_and_conflicting_livox():
    args, screen = run("", "", "6", "2,999", "30", "", "15 29", "", "15", "", "")
    assert args[2] == "livox_cloud,tf_static"
    assert "普通" in screen and "只能留一种" in screen


def test_event_only_never_offers_all_and_probes_trigger_outside_selection():
    probe = Mock(side_effect=samples)
    args, screen = run("", "5", "6", "1", "", "", event_only=True, probe=probe)
    assert args[:7] == ["event", "--mode", "attach", "--joints", "n", "--topics", "joint_states"]
    assert "sqlite3" in args
    assert "All" not in screen
    assert "10 秒" in screen and "2 秒" in screen and "/elfin/robot_fault" in screen
    assert "1.00 MB/s" in screen
    probe.assert_called_once_with(("joint_states", "robot_fault"))


@pytest.mark.parametrize("key,reason", [
    ("color_info", "未发现发布者"), ("robot_fault", "样本无效"),
])
def test_trigger_and_key_stream_issues_cannot_be_overridden(key, reason):
    probe = Mock(side_effect=lambda ids: samples(ids, failures={key: reason}))
    args, screen = run("", "2", "", "", "y", "q", probe=probe)
    assert args is None
    assert reason in screen


def test_retry_after_global_error_or_missing_input_replaces_observations():
    ids = PRESETS["raw"]
    probe = Mock(side_effect=[SimpleNamespace(readings={}, error="ROS 初始化失败"),
                              samples(ids, failures={"livox_imu": "类型不符"}), samples(ids)])
    args, screen = run("", "", "", "r", "r", "", probe=probe)
    assert args[0] == "continuous"
    assert "ROS 初始化失败" in screen and "类型不符" in screen
    assert probe.call_count == 3


def test_optional_gap_requires_explicit_ack():
    probe = Mock(side_effect=lambda ids: samples(ids, failures={"current_box": "无消息"}))
    args, screen = run("", "", "", "", "q", probe=probe)
    assert args is None and "无消息" in screen
    args, _ = run("", "", "", "y", probe=probe)
    assert args[2] == "raw"


def test_all_explains_hidden_topics_and_limits_estimate_to_sample():
    args, screen = run("", "", "5", "")
    assert args[2] == "all"
    assert "隐藏" in screen and "部分" in screen and "总量" in screen


def test_dry_run_is_offline_and_name_and_note_are_individual_arguments():
    probe = Mock()
    args, screen = run("", "", "a", "1", "n", "新 名字", "m", "温度 18; $TEST", "",
                       dry_run=True, probe=probe, storage="sqlite3")
    probe.assert_not_called()
    assert args[2] == "native"
    assert args[-7:] == ["-n", "新 名字", "--note", "温度 18; $TEST",
                         "--storage", "sqlite3", "--dry-run"]
    assert "未探测" in screen and "MB/s" not in screen


def test_real_needs_enable_confirmation_and_never_probes_before_driver_start():
    probe = Mock()
    args, screen = run("3", "n", "", "", "", "y", "REAL", jazzy=True, probe=probe)
    assert args[:6] == ["site", "real", "--joints", "n", "--topics", "native"]
    assert "使能" in screen and "待启动" in screen
    probe.assert_not_called()
    args, _ = run("3", "y", "2", "", "", "y", "q", jazzy=True)
    assert args is None


def test_pendant_event_uses_local_joints_when_requested():
    args, screen = run("2", "y", "2", "2", "", jazzy=True)
    assert args[:7] == ["event", "--mode", "pendant", "--joints", "y", "--topics", "motion"]
    assert "本机是否发布" in screen


def test_case_timed_only_and_requires_explicit_confirmation():
    args, screen = run("4", "", "t", "30", "CASE", jazzy=True)
    assert args[0] == "case" and args[3:5] == ["-t", "30"]
    assert "本机是否发布" not in screen and "使能" in screen
    args, _ = run("4", "", "", "y", "q", jazzy=True)
    assert args is None


def test_main_dispatches_once_only_after_confirmation():
    with patch.object(record_menu, "choose", side_effect=[None, ["continuous", "-n", "名称 1"]]), \
            patch("os.execv") as execute:
        record_menu.main(["--script", "/tmp/record.sh"])
        execute.assert_not_called()
        record_menu.main(["--script", "/tmp/record.sh"])
        execute.assert_called_once_with("/tmp/record.sh", ["/tmp/record.sh", "continuous", "-n", "名称 1"])


@pytest.mark.parametrize("mode,pack,extra", [
    ("2", "3", "instance_mask"), ("2", "4", "receipts"), ("4", "3", "yolo"),
])
def test_driver_data_packs_use_native_and_keep_requested_extras(mode, pack, extra):
    keys = ["2", "n", "", pack, ""] if mode == "2" else ["4", pack, "CASE"]
    args, _ = run(*keys, jazzy=True)
    ids = args[args.index("--topics") + 1].split(",")
    assert {"color_raw", "color_info", "depth_raw", "depth_info", "livox_cloud", extra} <= set(ids)
    assert not {"depth_zstd", "livox_zstd"} & set(ids)


def test_case_only_permits_its_native_lidar_and_raw_camera_formats():
    args, screen = run("4", "6", "15 31 32", "29", "", "CASE", jazzy=True)
    assert args[:3] == ["case", "--topics", "livox_cloud"]
    assert "/livox/lidar/zstd" not in screen and "CustomMsg" not in screen


def test_unavailable_event_rejected_for_live_only():
    args, screen = run("", "2", "q", has_recorder=False)
    assert args is None and "event_recorder" in screen and "实录不可用" in screen
    args, screen = run("", "", "", event_only=True, has_recorder=False, dry_run=True)
    assert args[0] == "event" and "实录不可用" in screen


def test_driver_all_only_for_continuous_and_case():
    site_args, _ = run("2", "n", "", "5", "", jazzy=True)
    case_args, _ = run("4", "5", "CASE", jazzy=True)
    assert site_args[:6] == ["site", "pendant", "--joints", "n", "--topics", "all"]
    assert case_args[:3] == ["case", "--topics", "all"]


def test_fallback_writer_and_live_check_for_one_sample_or_no_samples():
    def probe(ids):
        result = samples(ids)
        result.readings["tf_static"].hz = None
        result.readings["tf_static"].count = 1
        result.readings["depth_info"].count = 0
        return result

    args, screen = run("", "", "", "y", "q", probe=probe, mcap=False)
    assert args is None
    assert "静态 TF 1 条" in screen and "深度内参" in screen and "未收到消息" in screen
    args, _ = run("", "", "", "", mcap=False)
    assert args[-2:] == ["--storage", "sqlite3"]


def test_edit_and_back_recompute_selected_streams_without_launching_first_choice():
    probe = Mock(side_effect=samples)
    args, _ = run("", "", "e 1", "23", "", "b", "b", "2", "2", "", probe=probe)
    assert "color_raw" not in probe.call_args_list[0].args[0]
    probe.assert_called_with(PRESETS["motion"])
    assert args[0] == "event" and args[6] == "motion"


@pytest.mark.parametrize("error", [EOFError, KeyboardInterrupt])
def test_interrupt_is_a_clean_cancel(error):
    assert record_menu.choose(read_line=Mock(side_effect=error), write=lambda line: None,
                              jazzy=False, mcap=False, has_recorder=True) is None
