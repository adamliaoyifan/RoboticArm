"""Run once per overlay with opposite roles, a fresh shared run ID and output root."""
import argparse
from functools import partial
import inspect
import json
import os
from pathlib import Path
import re
import time

import rclpy
from rclpy.serialization import serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from payloads import messages, sample, services


VARIANTS = ("default", "sample")


def fixture(cls, variant, case_id):
    value = cls() if variant == "default" else sample(cls)
    if variant == "sample" and hasattr(value, "request_id"):
        value.request_id = case_id
    return value


class Peer:
    def __init__(self, node, output, timeout):
        self.node = node
        self.output = output
        self.run_id = output.parent.name
        self.deadline = time.monotonic() + timeout
        self.seen = set()

    def wait(self, pending):
        while missing := pending():
            remaining = self.deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"waiting for {missing}")
            rclpy.spin_once(self.node, timeout_sec=min(remaining, 0.1))

    def record(self, case_id, stage, value, expected=None):
        key = (case_id, stage)
        duplicate = key in self.seen
        stem = f"{case_id}.{stage}" + (".duplicate" if duplicate else "")
        path = self.output / f"{stem}.cdr"
        path.write_bytes(serialize_message(value))
        matches = expected is None or (
            message_to_ordereddict(value) == message_to_ordereddict(expected))
        event = dict(time_ns=time.monotonic_ns(), run_id=self.run_id,
                     case_id=case_id, stage=stage,
                     request_id=getattr(value, "request_id", None),
                     type=type(value).__name__, source=inspect.getfile(type(value)),
                     cdr=path.name, matches=matches, duplicate=duplicate)
        with (self.output / "trace.jsonl").open("a") as stream:
            print(json.dumps(event), file=stream)
        if duplicate:
            raise ValueError(f"duplicate {key}")
        if not matches:
            (self.output / f"{stem}.expected.cdr").write_bytes(serialize_message(expected))
            raise ValueError(f"field mismatch {key}")
        self.seen.add(key)

    def serve(self, topics, calls):
        pending = set(calls)
        for name, cls in topics.items():
            pending.update(f"{name}_{variant}" for variant in VARIANTS)
            self.node.create_subscription(cls, name, partial(self.receive, name, cls, pending), 2)
        for name, (srv, variant) in calls.items():
            callback = partial(self.reply, name, srv, variant, pending)
            self.node.create_service(srv, name, callback)
        self.wait(lambda: sorted(pending))

    def receive(self, name, cls, pending, message):
        variant = "default" if f"{name}_default" in pending else "sample"
        key = f"{name}_{variant}"
        self.record(key, "message_rx", message, fixture(cls, variant, key))
        pending.remove(key)

    def reply(self, key, srv, variant, pending, request, _response):
        self.record(key, "request_rx", request, fixture(srv.Request, variant, key))
        pending.remove(key)
        response = fixture(srv.Response, variant, key)
        self.record(key, "response_tx", response)
        return response

    def send(self, topics, calls):
        pubs = {name: self.node.create_publisher(cls, name, 2) for name, cls in topics.items()}
        clients = {key: self.node.create_client(srv, key) for key, (srv, _) in calls.items()}
        self.wait(lambda: [name for name, pub in pubs.items() if not pub.get_subscription_count()]
                  + [key for key, client in clients.items() if not client.service_is_ready()])
        for name, cls in topics.items():
            for variant in VARIANTS:
                key = f"{name}_{variant}"
                value = fixture(cls, variant, key)
                self.record(key, "message_tx", value)
                pubs[name].publish(value)
        for key, (srv, variant) in calls.items():
            request = fixture(srv.Request, variant, key)
            self.record(key, "request_tx", request)
            future = clients[key].call_async(request)
            self.wait(lambda: [] if future.done() else [key])
            self.record(key, "response_rx", future.result(), fixture(srv.Response, variant, key))

    def run(self, role):
        topics = {cls.__name__: cls for cls in messages()}
        # ReadStudyView has an empty request. Its endpoint identifies the expected response.
        calls = {f"call_{self.run_id}_{srv.__name__}_{variant}": (srv, variant)
                 for srv in services() for variant in VARIANTS}
        if role == "server":
            self.serve(topics, calls)
            other = "client"
        else:
            self.send(topics, calls)
            other = "server"
        # Keep both DDS writers alive until each process has checked all incoming payloads.
        (self.output / "received").touch()
        receipt = self.output.parent / other / "received"
        self.wait(lambda: [] if receipt.exists() else [str(receipt)])
        print(f"{role} verified {len(self.seen)} boundaries in {self.output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=("server", "client"))
    parser.add_argument("run_id")
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--timeout", type=float, default=60)
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9]+(?:_[a-zA-Z0-9]+)*", args.run_id):
        parser.error("run_id must use ASCII letters and digits with optional underscore separators")
    if os.getenv("ROS_DOMAIN_ID") != "169" or os.getenv("ROS_LOCALHOST_ONLY") != "1":
        parser.error("requires ROS_DOMAIN_ID=169 ROS_LOCALHOST_ONLY=1")
    output = args.out_dir / args.run_id / args.role
    output.mkdir(parents=True)
    rclpy.init(args=[])
    node = rclpy.create_node(f"c1_{args.role}", namespace=f"/c1_{args.run_id}")
    try:
        Peer(node, output, args.timeout).run(args.role)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
