#!/usr/bin/env python3
"""Freeze spawn-only mixed catalog input; never supplies perception or OCC."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import random

import yaml

from luggage_description.box_catalog_utils import (
    box_catalog_entries, choose_catalog_entry, default_box_catalog_path,
)


def freeze_workload(profile_path, catalog_path, output, *, seed, count=64,
                    balanced_ids=None, prefix_profile=None, exploration_budgets=False):
    if not 1 <= count <= 64:
        raise ValueError('experiment cap must be 1..64')
    profile_raw, catalog_raw = Path(profile_path).read_bytes(), Path(catalog_path).read_bytes()
    profile = copy.deepcopy(yaml.safe_load(profile_raw))
    catalog = box_catalog_entries(yaml.safe_load(catalog_raw))
    rng = random.Random(seed)
    if balanced_ids is None:
        rows = [choose_catalog_entry(catalog, rng) for _ in range(count)]
    else:
        ids = list(balanced_ids)
        by_id = {row['id']: row for row in catalog}
        if (not ids or len(set(ids)) != len(ids) or count % len(ids)
                or any(identifier not in by_id for identifier in ids)):
            raise ValueError('BALANCED_CATALOG_IDS_REQUIRE_UNIQUE_KNOWN_IDS_AND_DIVISIBLE_COUNT')
        rows = [by_id[identifier] for identifier in ids for _ in range(count // len(ids))]
        rng.shuffle(rows)
    prefix_raw = None
    if prefix_profile is not None:
        prefix_raw = Path(prefix_profile).read_bytes()
        prefix_ids = yaml.safe_load(prefix_raw)['spawner']['sequence_ids']
        by_id = {row['id']: row for row in catalog}
        if not prefix_ids or len(prefix_ids) > count or any(i not in by_id for i in prefix_ids):
            raise ValueError('KNOWN_BOUNDED_PREFIX_REQUIRED')
        rows[:len(prefix_ids)] = [by_id[i] for i in prefix_ids]
    if exploration_budgets:
        profile.setdefault('runtime',{}).update(operation_prepare_budget_s=1200.,
            operation_execution_budget_s=1200.,operation_candidate_limit=32,
            operation_max_native_candidates=64,operation_max_branch_attempts=32,
            operation_max_branch_attempts_per_candidate=2)
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    if prefix_raw is not None:(output/'prefix_profile.yaml').write_bytes(prefix_raw)
    frozen_catalog = output/'catalog.yaml'
    frozen_catalog.write_bytes(catalog_raw)
    (output/'original_profile.yaml').write_bytes(profile_raw)
    profile.setdefault('spawner', {}).update(size_mode='catalog',
        sequence_ids=[row['id'] for row in rows], random_seed=seed,
        box_catalog_config=str(frozen_catalog))
    frozen_profile = output/'profile.yaml'
    frozen_profile.write_text(yaml.safe_dump(profile,sort_keys=False))
    manifest = dict(schema='mixed_capacity_workload_v1',seed=seed,box_limit=count,
        randomness_scope='catalog selection only; not OMPL seed control',
        use='spawn/evaluation only; online inputs remain measured',
        catalog_sha256=hashlib.sha256(catalog_raw).hexdigest(),
        source_profile_sha256=hashlib.sha256(profile_raw).hexdigest(),
        profile_sha256=hashlib.sha256(frozen_profile.read_bytes()).hexdigest(),
        exploration_budgets=exploration_budgets,
        prefix_sha256=hashlib.sha256(prefix_raw).hexdigest() if prefix_raw is not None else None,
        prefix_count=len(prefix_ids) if prefix_raw is not None else 0,
        balanced_ids=list(balanced_ids) if balanced_ids is not None else None,
        boxes=[dict(index=i+1,catalog_id=row['id'],model=row['model'],
                    nominal_dimensions_wdh=row['size'])
               for i,row in enumerate(rows)])
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',required=True,type=Path)
    parser.add_argument('--catalog',type=Path,default=default_box_catalog_path())
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--seed',required=True,type=int,choices=(0,1,2))
    parser.add_argument('--count',type=int,default=64)
    parser.add_argument('--balanced-ids',nargs='+')
    parser.add_argument('--prefix-profile',type=Path,help='Preserve its exact spawn sequence prefix')
    parser.add_argument('--exploration-budgets',action='store_true',help='Separate 1200/1200 s and 32/64/32 search profile')
    args = parser.parse_args()
    manifest = freeze_workload(args.profile,args.catalog,args.output,seed=args.seed,
                               count=args.count,balanced_ids=args.balanced_ids,prefix_profile=args.prefix_profile,
                               exploration_budgets=args.exploration_budgets)
    print(json.dumps(dict(output=str(args.output),boxes=manifest['box_limit'],
                          profile_sha256=manifest['profile_sha256'])))


if __name__ == '__main__':
    main()
