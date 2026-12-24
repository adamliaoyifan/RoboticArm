"""ST09 integration acceptance and capture windows."""
import copy
import unittest

from luggage_sim_runtime.integration_acceptance import (
    COMMIT_STAGES, EVENT_ORDER, FROZEN_HASHES, capture_window, extract_acceptance,
)


def frozen_inputs():
    return dict(hashes={key: "a"*64 for key in FROZEN_HASHES}, release_sample_interval_s=0.1,
                drift_sample_interval_s=0.1, event_order=list(EVENT_ORDER), replay_command=["replay", "case.json"])


def valid_evidence():
    cases=[]
    for number,box in enumerate(("carryon","standard")):
        request=str(number)
        cases.append(dict(box_id=box,request_id=request,
                          events=[dict(stage=stage,request_id=request,stamp_ns=i,success=True,scene_revision="a"*64,geometry_hash="a"*64) for i,stage in enumerate(EVENT_ORDER)],
                          measured=dict(integration_success=True,return_success=True,payload_retained=True,
                                        input_map_revision=number,output_map_revision=number+1,
                                        sensor_occupied_cells=1,floor_through_candidates=0),
                          gt_reference=dict(xy_error_m=0.04,z_error_m=-0.03,drift_m=0.02,
                                            roll_deg=-2,pitch_deg=2,center_inside_hull=True,
                                            footprint_reference_cells=10,footprint_sensor_cells=4)))
    return dict(complete=True,hashes=frozen_inputs()["hashes"],cases=cases)


def three_box_frozen():
    frozen=frozen_inputs()
    frozen.update(box_count=3,sequence_ids=["carryon","standard","carryon"])
    return frozen


def three_box_evidence():
    """S5 unified form: 11 raw-stamped seq-ordered stages, per-event
    input/output revisions, unique @ordinal box ids, joined handoffs."""
    cases=[]
    for index,name in enumerate(("carryon","standard","carryon"),start=1):
        request="m3-%d"%index
        input_revision,output_revision=index,index+1
        events=[]
        for seq,stage in enumerate(EVENT_ORDER):
            event=dict(stage=stage,request_id=request,success=True,
                       scene_revision="a"*64,geometry_hash="a"*64,
                       acquisition_stamp_ns=10000*index+10*seq,
                       receiver_stamp_ns=20000*index+10*seq,
                       event_seq=seq,input_map_revision=input_revision)
            if stage in COMMIT_STAGES:
                event["output_map_revision"]=output_revision
            events.append(event)
        cases.append(dict(box_id="%s@%02d"%(name,index),request_id=request,
                          events=events,
                          measured=dict(integration_success=True,return_success=True,
                                        payload_retained=True,input_map_revision=input_revision,
                                        output_map_revision=output_revision,
                                        sensor_occupied_cells=1,floor_through_candidates=0,
                                        selection_map=dict(
                                            map_source=("static_empty" if index==1
                                                        else "release_integrated"),
                                            map_revision=input_revision),
                                        retreat_start=dict(status="ready",max_delta=0.005)),
                          gt_reference=dict(xy_error_m=0.01,z_error_m=0.01,drift_m=0.005,
                                            roll_deg=0.5,pitch_deg=-0.5,center_inside_hull=True,
                                            footprint_reference_cells=10,footprint_sensor_cells=5)))
    handoffs=[dict(box_id="standard@02",request_id="m3-1",**{"from":1,"to":2},
                   from_revision=2,to_revision=2),
              dict(box_id="carryon@03",request_id="m3-2",**{"from":2,"to":3},
                   from_revision=3,to_revision=3)]
    return dict(complete=True,hashes=frozen_inputs()["hashes"],cases=cases,handoffs=handoffs)


class IntegrationExtractor(unittest.TestCase):
    def test_missing_stale_threshold_and_truncated(self):
        frozen=frozen_inputs(); evidence=valid_evidence()
        self.assertEqual(extract_acceptance(evidence,frozen)["status"],"pass")
        mutations=[lambda e:e["cases"][0]["events"].pop(),
                   lambda e:e["cases"][0]["gt_reference"].pop("xy_error_m"),
                   lambda e:e["cases"][1]["measured"].update(input_map_revision=0),
                   lambda e:e["cases"][0]["gt_reference"].update(drift_m=0.021),
                   lambda e:e.update(complete=False),
                   lambda e:e["cases"][0]["gt_reference"].update(footprint_reference_cells=0),
                   lambda e:e["cases"][0]["measured"].update(sensor_occupied_cells=0)]
        for mutation in mutations:
            broken=copy.deepcopy(evidence); mutation(broken)
            self.assertNotEqual(extract_acceptance(broken,frozen)["status"],"pass")

    def test_three_box_strict_passes_and_disguise_fails(self):
        frozen=three_box_frozen(); evidence=three_box_evidence()
        result=extract_acceptance(evidence,frozen)
        self.assertEqual(result["status"],"pass")
        self.assertEqual(result["box_count"],3)
        self.assertEqual(result["revision_handoff_count"],2)
        stripped=copy.deepcopy(evidence)
        for case in stripped["cases"]:
            case.pop("gt_reference")
        self.assertNotEqual(extract_acceptance(stripped,frozen)["status"],"pass")
        disguise=copy.deepcopy(evidence)
        for case in disguise["cases"]:
            for event in case["events"]:
                event["input_map_revision"]=1
                if "output_map_revision" in event:
                    event["output_map_revision"]=1
            case["measured"]["input_map_revision"]=1
            case["measured"]["output_map_revision"]=1
        self.assertNotEqual(extract_acceptance(disguise,frozen)["status"],"pass")
        conflict=copy.deepcopy(evidence)
        events=conflict["cases"][0]["events"]
        events[2]["acquisition_stamp_ns"],events[3]["acquisition_stamp_ns"]= \
            events[3]["acquisition_stamp_ns"],events[2]["acquisition_stamp_ns"]
        result=extract_acceptance(conflict,frozen)
        self.assertEqual(result["status"],"fail")
        self.assertIn("case[0]:EVENT_CAUSAL_ORDER",result["failures"])
        self.assertEqual(events[2]["acquisition_stamp_ns"],10000+30)
        unjoined=copy.deepcopy(evidence)
        unjoined["handoffs"][1]["from_revision"]=9
        self.assertNotEqual(extract_acceptance(unjoined,frozen)["status"],"pass")

    def test_three_box_map_source_and_retreat_start_gates(self):
        frozen=three_box_frozen(); evidence=three_box_evidence()
        self.assertEqual(extract_acceptance(evidence,frozen)["status"],"pass")
        measured=lambda e,i:e["cases"][i]["measured"]
        empty=copy.deepcopy(evidence)
        measured(empty,1)["selection_map"]["map_source"]="static_empty"
        result=extract_acceptance(empty,frozen)
        self.assertIn("case[1]:STATIC_EMPTY_MAP",result["failures"])
        absent=copy.deepcopy(evidence)
        measured(absent,2).pop("selection_map")
        result=extract_acceptance(absent,frozen)
        self.assertNotEqual(result["status"],"pass")
        self.assertIn("case[2].measured.selection_map.map_source",result["missing"])
        for retreat in (None,dict(status="mismatch",max_delta=0.011),
                        dict(status="ready",max_delta=0.0101)):
            broken=copy.deepcopy(evidence)
            measured(broken,1)["retreat_start"]=retreat
            result=extract_acceptance(broken,frozen)
            self.assertIn("case[1]:RETREAT_START_UNVERIFIED",result["failures"])
        edge=copy.deepcopy(evidence)
        measured(edge,2)["retreat_start"]["max_delta"]=0.01
        self.assertEqual(extract_acceptance(edge,frozen)["status"],"pass")

    def test_latency_requires_observations(self):
        self.assertEqual(capture_window([0.7,1.1],[2.3]),dict(pre_seconds=3,post_seconds=3))
        for upstream,downstream in (([],[1]),([1],[]),([0],[1])):
            with self.assertRaises(ValueError): capture_window(upstream,downstream)
