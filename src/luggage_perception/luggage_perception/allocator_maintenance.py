"""Optional node-runtime maintenance; no perception state or ROS dependency."""

def start_malloc_trim_timer(interval_sec=10.0):
    """PF-R10 C2: release freed arena tails to the OS on a low-rate timer."""
    import ctypes
    import threading
    try:
        libc = ctypes.CDLL("libc.so.6")
        libc.malloc_trim.argtypes = [ctypes.c_size_t]
        trim = libc.malloc_trim
    except Exception:
        return None
    stop = threading.Event()

    def _tick():
        while not stop.wait(interval_sec):
            try:
                trim(0)
            except Exception:
                return

    threading.Thread(target=_tick, daemon=True).start()
    return stop
