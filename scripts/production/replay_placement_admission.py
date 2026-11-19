#!/usr/bin/env python3
"""Replay exact bound-admission records without simulation or ROS messages."""
import argparse
import json
from pathlib import Path
from luggage_planning.joint_operation.admission_replay import replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--store', required=True, type=Path)
    parser.add_argument('--sha256', required=True)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    try:
        result = replay(args.store,args.sha256)
    except (ValueError,OSError,TypeError) as error:
        result = dict(status='fail',parity=False,error=str(error))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,sort_keys=True,indent=2)+'\n')
    print(json.dumps(result,sort_keys=True))
    return 0 if result['status']=='pass' else 2


if __name__=='__main__':
    raise SystemExit(main())
