"""Recompute finite paired results from immutable campaign receipts.

Run via production/run.sh so the layout comparator comes from the certified
installation. This report never retries a unit or promotes a production mode.
"""
import argparse
import hashlib
import json
from pathlib import Path
from statistics import median


def compare_layout(old, new):
    """Use the actual preference bands, neutralizing motion/ID tie breakers."""
    from luggage_planning.joint_operation.certified_layout import CertifiedLayoutSelection
    policy = old.get('layout_policy')
    if not policy or policy != new.get('layout_policy'):
        return dict(verdict='not_evaluated', reason='MISSING_OR_DIFFERENT_LAYOUT_POLICY')
    scores = {mode: data.get('selected', {}).get('layout_comparison_key')
              for mode, data in (('batched', old), ('canonical', new))}
    if any(score is None or len(score) != 11 for score in scores.values()):
        return dict(verdict='not_evaluated', reason='MISSING_LAYOUT_SCORE')
    # The comparator expects duration and stable candidate identity after the
    # eleven layout fields. Neither is part of this layout-only comparison.
    scores = {mode: (*score, 0., '') for mode, score in scores.items()}
    if not policy['adjacent_depth_regions']:
        verdict = ('equal' if scores['batched'] == scores['canonical'] else
                   'canonical_better' if scores['canonical'] < scores['batched'] else 'canonical_worse')
        return dict(verdict=verdict, rule='original lexicographic layout preference')
    winners, decisions = [], []
    for order in (('batched', 'canonical'), ('canonical', 'batched')):
        selection = CertifiedLayoutSelection(area_tolerance_cells=policy['area_tolerance_cells'])
        for mode in order:
            _, winner = selection.retain(scores[mode], mode)
        winners.append(winner)
        decisions.append(dict(order=order, decision=selection.last_decision))
    verdict = ('canonical_better' if winners == ['canonical', 'canonical'] else
               'canonical_worse' if winners == ['batched', 'batched'] else 'equal')
    return dict(verdict=verdict, decisions=decisions,
                rule='same installed comparator; neutral motion and ID; both insertion orders')


def paired_summary(pairs):
    successful = [pair for pair in pairs if pair['both_certified']]
    if len(successful) < 2:
        return dict(status='not_evaluated', both_certified_pairs=len(successful), minimum_pairs=2)
    old = [pair['batched']['prepare_callback_wall_s'] for pair in successful]
    new = [pair['canonical']['prepare_callback_wall_s'] for pair in successful]
    return dict(status='evaluated', both_certified_pairs=len(successful),
                batched_median_s=median(old), canonical_median_s=median(new),
                paired_delta_median_s=median(b-a for a, b in zip(old, new)),
                paired_ratio_median=median(b/a for a, b in zip(old, new)),
                aggregate_median_change_fraction=median(new)/median(old)-1,
                rule='Three finite case pairs, one seed each; no P95 or reliability inference.')


def load_hashed(reference):
    path = Path(reference['path'])
    payload = path.read_bytes()
    if hashlib.sha256(payload).hexdigest() != reference['sha256']:
        raise ValueError('RECEIPT_HASH_MISMATCH: ' + str(path))
    return json.loads(payload)


def analyze(campaign_path):
    campaign = json.loads(campaign_path.read_text())
    contract = load_hashed(campaign['contract'])
    units = {}
    for receipt in campaign['units']:
        key = receipt['case'], receipt['mode']
        if key in units:
            raise ValueError('DUPLICATE_CASE_MODE')
        manifest = load_hashed(receipt['manifest']) if receipt.get('manifest') else {}
        certified = bool(receipt.get('terminal') and receipt.get('exit_code') == 0
                         and manifest.get('capture_complete') and manifest.get('success'))
        units[key] = dict(status='certified' if certified else 'failed_or_incomplete',
            success=certified, reason=manifest.get('reason', receipt.get('error', 'MISSING_MANIFEST')),
            prepare_callback_wall_s=manifest.get('prepare_callback_wall_s'),
            first_certificate_s=manifest.get('first_certificate_s'),
            process_wall_s=receipt.get('wall_s'), manifest=receipt.get('manifest'),
            decision_metrics=manifest.get('decision_metrics', {}),
            nominal_sequential_leg_duration_s=manifest.get('plan_metrics', {}).get('nominal_sequential_leg_duration_s'),
            timings=manifest.get('timings'), boundary_metrics=manifest.get('boundary_metrics'),
            memory_metrics=manifest.get('memory_metrics'))
    pairs = []
    for case in range(3):
        row = dict(case=case)
        for mode in ('batched', 'canonical'):
            row[mode] = units.get((case, mode), dict(status='not_evaluated', success=False))
        row['both_certified'] = row['batched']['success'] and row['canonical']['success']
        row['layout'] = (compare_layout(row['batched']['decision_metrics'], row['canonical']['decision_metrics'])
                         if row['both_certified'] else dict(verdict='not_evaluated'))
        pairs.append(row)
    return dict(schema='canonical-campaign-analysis-v1', revision=contract['revision'],
        campaign=dict(path=str(campaign_path.resolve()), sha256=hashlib.sha256(campaign_path.read_bytes()).hexdigest()),
        capture_complete=campaign['capture_complete'], pairs=pairs, timing=paired_summary(pairs),
        certified_counts={mode: sum(pair[mode]['success'] for pair in pairs) for mode in ('batched','canonical')},
        limitations=['Combined geometry, support and scheduling change, not a single-factor ablation.',
          'Native IK/search and shared-host load are uncontrolled sources of variation; one attempt per cell.',
          'Timed leg duration excludes suction/release, observation, and post-place return; no execution was performed.',
          'Primitive overlap is not physical ground truth; real settled qualification is a separate gate.',
          'This offline report cannot pass the original3 or natural stacking2 live gates.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = analyze(args.campaign)
    with args.output.open('x') as stream:
        stream.write(json.dumps(report, indent=2) + '\n')
    print(json.dumps(dict(timing=report['timing'], certified=report['certified_counts'],
                         layout=[p['layout']['verdict'] for p in report['pairs']])))


if __name__ == '__main__':
    main()
