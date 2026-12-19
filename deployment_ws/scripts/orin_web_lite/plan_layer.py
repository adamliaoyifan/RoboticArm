"""Read one G10 review snapshot. Never fall back to a previous box."""
import json
import math


def read_review(root, scene_hash, explicit=None):
    try:
        folder = explicit or max(root.glob('g10-box[12]-review-*'),
                                 key=lambda p: p.name.split('-review-')[1], default=None)
        if not folder:
            return {'status': '等待 G10 复核'}
        result = {'run': folder.name}
        if (folder/'stopped.json').exists():
            reason = json.loads((folder/'stopped.json').read_text())['reason']
            return dict(result, status='复核已停止 · '+str(reason)[:80])
        path = folder/'box-view.json'
        if not path.exists():
            return dict(result, status='暂无联合规划快照')
        data = json.loads(path.read_text())
        if data['scene'] != scene_hash:
            return dict(result, status='场景不匹配')
        plan = data['plan']
        for key in ('target', 'pick', 'settled', 'measured', 'bound',
                    'sourceCorners', 'boundCorners', 'destinationCorners'):
            corners = key.endswith('Corners')
            points = plan[key] if corners else [plan[key]]
            if len(points) != (8 if corners else 1):
                raise ValueError(key)
            for point in points:
                if len(point) != 3 or not all(math.isfinite(x) for x in point):
                    raise ValueError(key)
        mode = '静态推演' if data['static'] else '规划快照'
        return dict(result, status=f"{mode} · {data['box']} · R{data['revision']}", plan=plan)
    except (OSError, KeyError, ValueError, TypeError, OverflowError):
        return {'status': '复核快照不可读'}
