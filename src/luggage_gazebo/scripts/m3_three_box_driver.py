#!/usr/bin/env python3
"""Retired segmented packing command; historical replay uses fdecaf3e."""
import sys

def main():
    print('LEGACY_SEGMENTED_ROUTING_RETIRED: use the joint-operation driver; historical replay requires an isolated checkout of fdecaf3e.', file=sys.stderr)
    return 2

if __name__ == '__main__':
    raise SystemExit(main())
