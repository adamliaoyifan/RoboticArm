#!/usr/bin/env python3
"""Check M3 placement records without the retired segmented drivers."""

import unittest

from luggage_sim_runtime.integration_acceptance import (
    EVENT_ORDER,
    FROZEN_HASHES,
    extract_acceptance,
)
from luggage_sim_runtime.rehearsal_evidence import case_from_artifacts


class TestPlacePhaseEvents(unittest.TestCase):
    def setUp(self):
        states = (
            "CARRY_READY", "SLOT_RESOLVED", "SEQUENCE_BUILT", "DESCEND",
            "RELEASED", "VERIFIED", "HOME",
        )
        self.trial = {
            "catalog_id": "carryon",
            "place_state": "HOME",
            "vac_attach": True,
            "lost_payload": False,
            "extras": {
                "rehearsal_request_id": "m3-box-01",
                "state_timeline": [
                    {"to": state, "t_ros": i} for i, state in enumerate(states, 1)
                ],
                "selector": {
                    "winner_method": "grid",
                    "probe": {"mode": "on", "probed": 1, "unavailable": 0},
                },
                "integrate": {
                    "success": True,
                    "expected_map_revision": 1,
                    "resulting_map_revision": 2,
                },
            },
        }

    def test_route_precedes_execution_and_return_follows_map_update_once(self):
        events = case_from_artifacts(self.trial)["events"]
        self.assertEqual([event["stage"] for event in events], [
            "observation", "slot", "selected_path", "probe", "execution",
            "attach", "release", "measured_verification", "measured_integration",
            "map_update", "return_complete",
        ])
        self.assertTrue(all(event["success"] for event in events))
        self.assertEqual({event["request_id"] for event in events}, {"m3-box-01"})
        self.assertEqual(events[-1]["acquisition_ns"], 7_000_000_000)

    def test_no_home_transition_means_no_return_event(self):
        self.trial["extras"]["state_timeline"].pop()
        events = case_from_artifacts(self.trial)["events"]
        self.assertNotIn("return_complete", [event["stage"] for event in events])

    def test_failed_exit_cannot_count_as_successful_return(self):
        self.trial["fail_code"] = "EXIT_FAILED_STUCK"
        case = case_from_artifacts(self.trial)
        self.assertFalse(case["measured"]["return_success"])
        self.assertFalse(case["events"][-1]["success"])

    def test_unattached_vacuum_fails_attach_and_retention(self):
        self.trial["vac_attach"] = False
        case = case_from_artifacts(self.trial)
        attach = next(e for e in case["events"] if e["stage"] == "attach")
        self.assertFalse(attach["success"])
        self.assertFalse(case["measured"]["payload_retained"])


def _passing_case():
    hashes = {key: "a" * 64 for key in FROZEN_HASHES}
    hashes["scene"] = "b" * 64
    hashes["hull"] = "c" * 64
    events = []
    for index, stage in enumerate(EVENT_ORDER):
        row = {
            "stage": stage,
            "request_id": "m3-box-01",
            "success": True,
            "scene_revision": hashes["scene"],
            "geometry_hash": hashes["hull"],
            "input_map_revision": 1,
            "acquisition_stamp_ns": 40_000_000_000 + index * 1_000_000_000,
            "receiver_stamp_ns": 1_000 + index,
            "event_seq": index + 1,
            "stamp_source": "measured_note",
        }
        if stage in ("measured_integration", "map_update"):
            row["output_map_revision"] = 2
        events.append(row)
    evidence = {
        "complete": True,
        "hashes": dict(hashes),
        "cases": [{
            "box_id": "carryon@01",
            "request_id": "m3-box-01",
            "events": events,
            "measured": {
                "integration_success": True,
                "return_success": True,
                "payload_retained": True,
                "input_map_revision": 1,
                "output_map_revision": 2,
                "sensor_occupied_cells": 66,
                "floor_through_candidates": 0,
            },
            "gt_reference": {
                "xy_error_m": 0.0042,
                "z_error_m": -0.0008,
                "drift_m": 0.0,
                "roll_deg": -0.14,
                "pitch_deg": 0.27,
                "center_inside_hull": True,
                "footprint_reference_cells": 80,
                "footprint_sensor_cells": 51,
            },
        }],
        "handoffs": [],
    }
    frozen = {
        "hashes": hashes,
        "box_count": 1,
        "sequence_ids": ["carryon"],
        "event_order": list(EVENT_ORDER),
        "release_sample_interval_s": 0.15,
        "drift_sample_interval_s": 1.0,
        "replay_command": ["python3", "replay"],
    }
    return evidence, frozen


class TestSingleBoxAcceptanceFixture(unittest.TestCase):
    def test_ordered_place_phase_events_pass(self):
        evidence, frozen = _passing_case()
        verdict = extract_acceptance(evidence, frozen)
        self.assertEqual(verdict["status"], "pass", verdict)

    def test_return_complete_before_observation_fails_causal_order(self):
        evidence, frozen = _passing_case()
        events = evidence["cases"][0]["events"]
        by_stage = {row["stage"]: row for row in events}
        by_stage["return_complete"]["acquisition_stamp_ns"] = (
            by_stage["observation"]["acquisition_stamp_ns"] - 1)
        verdict = extract_acceptance(evidence, frozen)
        self.assertIn("case[0]:EVENT_CAUSAL_ORDER", verdict["failures"])
        self.assertNotEqual(verdict["status"], "pass")

    def test_duplicate_return_does_not_complete_the_case(self):
        evidence, frozen = _passing_case()
        events = evidence["cases"][0]["events"]
        events.append(dict(events[-1], event_seq=len(events) + 1))
        verdict = extract_acceptance(evidence, frozen)
        self.assertEqual(verdict["status"], "not_evaluated")
        self.assertIn("case[0].ordered boundary events", verdict["missing"])

    def test_repeated_sequence_number_fails_despite_ordered_timestamps(self):
        evidence, frozen = _passing_case()
        events = evidence["cases"][0]["events"]
        events[-1]["event_seq"] = events[-2]["event_seq"]
        verdict = extract_acceptance(evidence, frozen)
        self.assertEqual(verdict["status"], "fail")
        self.assertIn("case[0]:EVENT_SEQ_ORDER", verdict["failures"])

    def test_single_box_rejects_spurious_handoff(self):
        evidence, frozen = _passing_case()
        evidence["handoffs"].append({"from": 1, "to": 2})
        verdict = extract_acceptance(evidence, frozen)
        self.assertEqual(verdict["status"], "fail")
        self.assertIn("revision handoffs: observed 1 expected 0", verdict["failures"])


if __name__ == "__main__":
    unittest.main()
