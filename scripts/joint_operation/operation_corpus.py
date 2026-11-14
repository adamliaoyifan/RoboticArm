#!/usr/bin/env python3
"""Freeze or verify current whole-operation evidence; never starts a ROS node."""
import argparse
import json
from pathlib import Path
import subprocess

from luggage_planning.eval.operation_corpus import extract_corpus
from luggage_planning.eval.operation_record_files import verify_corpus


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    extract = commands.add_parser('extract')
    extract.add_argument('--run', type=Path, action='append', required=True)
    extract.add_argument('--output', type=Path, required=True)
    verify = commands.add_parser('verify')
    verify.add_argument('--corpus', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'extract':
        revision = subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
        result = extract_corpus(args.run,args.output,extractor_revision=revision)
        print(json.dumps(dict(cases=len(result['cases']),
            completed_cases=sum(c['executed_successfully'] for c in result['cases']),
            available_strata=sum(r['status']=='available' for r in result['strata']),
            strata=len(result['strata']), native_replay=result['native_replay'])))
    else:
        print(json.dumps(verify_corpus(args.corpus)))


if __name__ == '__main__':
    main()
