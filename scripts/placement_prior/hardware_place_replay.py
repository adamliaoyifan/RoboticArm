#!/usr/bin/env python3
"""Reject historical standalone place requests before importing ROS."""
import sys


def main():
    print("LEGACY_SEGMENTED_ROUTING_RETIRED: use hardware_packing.launch.py "
          "for joint preparation. Historical replay requires an isolated "
          "checkout of d5fbf79e.", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
