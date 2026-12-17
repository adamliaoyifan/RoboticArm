"""Run the real collector under the G7 read-only boundary monitor."""
from pathlib import Path
import runpy
import sys

from watch_study import monitor

calls = Path(sys.argv[1])
del sys.argv[:2]
monitor(lambda: runpy.run_path(sys.argv[0], run_name='__main__'), calls)
