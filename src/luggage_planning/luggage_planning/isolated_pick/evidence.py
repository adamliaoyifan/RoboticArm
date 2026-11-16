"""Bounded, lossless standalone pickup service/native boundary records."""
import gzip
import hashlib
import json
from pathlib import Path
import threading
import time


class PickBoundaryEvidence:
    def __init__(self,directory,*,max_bytes=256*1024*1024):
        self.root = Path(directory) if directory else None
        self.limit,self.written,self.sequence = max_bytes,0,0
        self.lock = threading.Lock()
        if self.root:self.root.mkdir(parents=True,exist_ok=False)

    def __call__(self,boundary,message):
        if self.root is None:return
        from rclpy.serialization import serialize_message
        raw = message if isinstance(message,bytes) else serialize_message(message)
        stored = gzip.compress(raw,compresslevel=1,mtime=0)
        with self.lock:
            if self.written+len(stored)>self.limit:
                raise RuntimeError('ISOLATED_PICK_EVIDENCE_BUDGET_EXHAUSTED')
            self.sequence+=1;self.written+=len(stored)
            name='%05d.cdr.gz'%self.sequence
            (self.root/name).write_bytes(stored)
            with (self.root/'boundaries.jsonl').open('a') as stream:
                stream.write(json.dumps(dict(file=name,boundary=boundary,bytes=len(raw),
                    sha256=hashlib.sha256(raw).hexdigest(),monotonic_ns=time.monotonic_ns(),
                    type=type(message).__module__+'.'+type(message).__name__))+'\n')
