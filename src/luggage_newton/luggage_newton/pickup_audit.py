"""Replay PR09a membership and check each uninterrupted body trajectory independently."""
from dataclasses import asdict
import json

import numpy as np

from research.newton_scene.body_balance import balance
from research.newton_scene.shape_roles import canonical_ids
from .entity import Arrival
from .inputs import checked, digest
from .reference import LIMIT, read_step
from .session import Session


def intervals(session, events, steps):
    previous = 0
    active = None
    first = None
    spans = []
    for event in events:
        seq = event["seq"]
        session.check(event, "entity_ack", seq)
        if type(seq) is not int or not previous <= seq < steps:
            raise ValueError("out of order mutation")
        arrival = Arrival(**event["arrival"])
        epoch = session.identity["epoch"]
        generation = 1 if first is None else 3 + 2 * len(spans)
        if arrival != Arrival(f"carryon_{epoch}_{generation}", generation):
            raise ValueError("wrong mutation identity")
        if first is None:
            expected = "finalize"
            first = arrival
        elif active is None:
            expected = "spawn"
            active = arrival
        else:
            expected = "clear"
            if previous >= seq:
                raise ValueError("unobserved pickup body")
            spans.append((previous, seq, active))
            active = None
        bodies = [asdict(first)] + ([asdict(active)] if active else [])
        if event["operation"] != expected or event["bodies"] != bodies:
            raise ValueError("wrong physical membership")
        previous = seq
    if active or len(spans) < 2:
        raise ValueError("missing pickup cycle")
    return first, spans


def trajectory(spec, shapes, records):
    config = dict(spec, shape_receipt=shapes, gravity_m_s2=[0., 0., spec["gravity_m_s2"]])
    canonical_ids(config)
    state = [list(np.float32(spec["release"])) + [0.] * 6]
    raw = []
    for sample, rows in records:
        state[-1].append(len(rows))
        state.append(sample["pose"] + sample["twist"])
        raw.append(rows)
    state[-1].append(0)
    rows = np.vstack(raw)
    result = balance(config, np.array(state), rows)
    if not len(rows) or not result["passed"]:
        raise ValueError(f"missing or inconsistent body forces {result}")
    return dict(steps=len(raw), contacts=len(rows), **result)


def check_lifecycle(folder, hello, info):
    shapes = checked(folder/"shapes.json", hello["shapes_sha256"])
    deck = checked(folder/"platform.json", hello["platform_sha256"])
    if (deck["parent_sha256"] != info["candidate_sha256"]
            or deck["uld"] != [*info["uld"], deck["floor_path"]]
            or deck["sha256"] != {**info["sha256"], deck["floor_path"]: digest(folder/"pickup_platform.stl")}
            or hello["pickup_loaded"] != deck["sha256"]
            or any(deck[key] != info[key] for key in ("mass_kg", "inertia_kg_m2", "dt", "cargo", "mu"))):
        raise ValueError("wrong pickup inputs")
    session = Session(hello["world"], hello["epoch"], hello["dt_ns"])
    trace = [json.loads(line) for line in (folder/"steps.jsonl").read_text().splitlines()]
    events = [json.loads(line) for line in (folder/"entities.jsonl").read_text().splitlines()]
    first, spans = intervals(session, events, len(trace))
    if (folder/"pickup_removal").exists() or any("removal" in e for e in events):
        from .removal import audit_removals
        audit_removals(folder/"pickup_removal", events, trace, deck)
    bodies = {}
    with (folder/"contacts.bin").open("rb") as stream:
        bodies[first.model_name] = trajectory(info, shapes["released"], (
            (s, read_step(stream, s, len(info["uld"])+1, info["contact_max"])) for s in trace))
    if any(s["arrival"] != asdict(first) for s in trace):
        raise ValueError("changed released body")
    with (folder/"pickup.bin").open("rb") as stream:
        for start, end, arrival in spans:
            records = []
            for seq in range(start+1, end+1):
                s = trace[seq-1].pop("pickup")
                session.check(s, "state", seq)
                if s["arrival"] != asdict(arrival):
                    raise ValueError("wrong pickup step identity")
                rows = read_step(stream, s, len(deck["uld"])+1, deck["contact_max"])
                if np.any(rows[:,0] != 0) or np.any(rows[:,1] != len(deck["uld"])) or np.any(rows[:,15] < -1e-6):
                    raise ValueError("wrong or reversed platform contact")
                records.append((s, rows))
            bodies[arrival.model_name] = trajectory(deck, shapes["pickup"], records)
        if any("pickup" in s for s in trace) or stream.tell() > LIMIT or stream.read(1):
            raise ValueError("unowned pickup records")
        return dict(trajectories=bodies, pickup_bytes=stream.tell())
