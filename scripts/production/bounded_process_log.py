"""Bound only a child's stdout pipe, without limiting its evidence files.

Overflow is explicit evidence failure. Continue draining until the owner stops
the child, so a full diagnostic log cannot deadlock process teardown.
"""
import threading


class BoundedProcessLog:
    def __init__(self, source, destination, max_bytes):
        if type(max_bytes) is not int or max_bytes<1:
            raise ValueError('POSITIVE_LOG_LIMIT_REQUIRED')
        self.source,self.destination,self.max_bytes=source,destination,max_bytes
        self.seen_bytes=self.retained_bytes=0
        self.error=''
        self.overflow=threading.Event()
        self.thread=threading.Thread(target=self._drain,name='bounded-process-log',daemon=True)
        self.thread.start()

    def _drain(self):
        try:
            while True:
                data=self.source.read1(65536)
                if not data:break
                self.seen_bytes+=len(data)
                retained=data[:max(0,self.max_bytes-self.retained_bytes)]
                self.destination.write(retained)
                self.retained_bytes+=len(retained)
                if len(retained)!=len(data):self.overflow.set()
            self.destination.flush()
        except Exception as error:
            self.error=type(error).__name__+': '+str(error)
            self.overflow.set()

    def finish(self):
        """Call after the child and its output-owning descendants have stopped."""
        self.thread.join(timeout=10.)
        if self.thread.is_alive():
            raise RuntimeError('CHILD_OUTPUT_PIPE_DID_NOT_CLOSE')
        self.source.close()
        return dict(seen_bytes=self.seen_bytes,retained_bytes=self.retained_bytes,
                    max_bytes=self.max_bytes,truncated=self.seen_bytes>self.retained_bytes,
                    error=self.error)
