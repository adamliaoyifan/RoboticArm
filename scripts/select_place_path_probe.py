#!/usr/bin/env python3
"""Retired CLI path; preserved for explicit refusal and historical inventories."""
import sys


if __name__ == "__main__":
    print(
        "RETIRED_V1_WIRE_TOOL: select_place_path_probe.py has been retired. "
        "Use the current entry points documented in src/luggage_planning/README.md. "
        "Original: docs/archive/code/v1_wire_tools_20261118/README.md",
        file=sys.stderr,
    )
    raise SystemExit(2)
