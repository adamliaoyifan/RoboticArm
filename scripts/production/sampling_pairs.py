"""Compare matched resource capture runs. Do not pool startup and full cycles."""
import argparse
import json
from pathlib import Path
from statistics import median


def compare(root, prefix, count):
    ratios = []
    for i in range(1,count+1):
        runs = []
        for flag in ('on','off'):
            path = root/f'{prefix}-{flag}{i}'
            receipt = json.loads((path/'process.json').read_text())
            if receipt["seconds"] <= 0 or receipt["exit"] or receipt['residuals'] or receipt['sampled'] != (flag=='on'):
                raise ValueError(f'invalid process {path}')
            if flag=='on' and not json.loads((path/'summary.json').read_text())['capture_ok']:
                raise ValueError(f'bad sampling {path}')
            if (path/'world').is_dir():
                audit = json.loads((path/'recheck.json').read_text())
                if audit['verdict']!='PASS':
                    raise ValueError(f'invalid audit {path}')
                identity = audit['engine'],audit['mode'],audit['revision'],audit['asset_digest']
            else:
                w, = json.loads((path/'windows.json').read_text())
                if w['n']<=0:
                    raise ValueError('no work')
                identity = w['case']
            runs.append((identity,receipt['seconds']))
        if runs[0][0]!=runs[1][0]:
            raise ValueError('workloads differ')
        ratios.append(runs[0][1]/runs[1][1])
    return dict(pairs=ratios,median=median(ratios),passed=median(ratios)<=1.05)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('prefix')
    args=parser.parse_args()
    result=compare(args.root,args.prefix,5)
    print(json.dumps(result,indent=2))
    raise SystemExit(int(not result['passed']))
