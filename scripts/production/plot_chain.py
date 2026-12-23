"""Plot policy input and committed cargo motion from a verified simulation run."""
import argparse
from hashlib import sha256
from pathlib import Path

from luggage_newton.step_trace import iter_steps
from chain_timing import read, report, stream


def draw(folder, out, *, recheck=False):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.patches import Patch, Rectangle

    result = report(folder, recheck=recheck)
    boxes = result['boxes']
    if not boxes or not result['mode'].endswith('_pickup_truth'):
        raise ValueError('requires a complete pickup-truth run')
    world = folder / 'world'
    events = list(stream(world / 'vacuum.jsonl'))
    points = {b['arrival']['model_name']: [] for b in boxes}
    for row in iter_steps(world):
        points[row['arrival']['model_name']].append((row['sim_ns'], row['pose'][2]))
    plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'axes.unicode_minus': False,
                         'text.color': '#17324b', 'axes.labelcolor': '#17324b',
                         'axes.spines.top': False, 'axes.spines.right': False})
    colors = ['#e5eaf1', '#b2ded7', '#107572', '#c34318']
    fig, axes = plt.subplots(len(boxes), 2, squeeze=False, figsize=(11, 4.9*len(boxes)+1.1),
                             width_ratios=[1, 1.85])
    for b, (plan, motion) in zip(boxes, axes):
        d = b['decision']
        root = world/'operation/prepare/cpp'/sha256(d['request'].encode()).hexdigest()
        scene = read(root/'input.json')['geometry']
        target = read(root/'result.json')['selected']['placement']
        def region(p, **kwargs):
            x, y = p['lower'][:2]
            u, v = p['upper'][:2]
            plan.add_patch(Rectangle((x,y), u-x, v-y, **kwargs))
        low, high = scene['hull']['lower'], scene['hull']['upper']
        region(scene['hull'], color=colors[0])
        for p in scene['supports']:
            if not p.get('non_bearing'):
                region(p, facecolor=colors[1 if abs(p['z_container']-low[2]) < 1e-9 else 2])
        region(target, edgecolor=colors[3], linewidth=2, fill=False)
        x, y, z = d['target_container_m']
        plan.scatter(x, y, s=26, color=colors[3], zorder=4)
        plan.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), aspect='equal',
                 xlabel='X  (m)', ylabel='Y  (m)')
        plan.set_title(f"第 {b['index']} 箱   ·   OCC 版本 {d['map_revision']}", loc='left', pad=12)
        times, heights = zip(*points[b['arrival']['model_name']])
        t0 = b['truth_stamp_ns']
        motion.plot([(t-t0)/1e9 for t in times], heights, color='#174f78', lw=2)
        for e, label, color in zip([e for e in events if e['switch']['arrival']==b['arrival']],
                                    ['吸附','释放'], colors[2:], strict=True):
            stamp = (e['switch']['sim_ns']-t0)/1e9
            motion.axvline(stamp, color=color, ls='--', lw=1)
            motion.text(stamp+2, .91, label, transform=motion.get_xaxis_transform(), color=color)
        motion.set(xlim=(0, (times[-1]-t0)/1e9), xlabel='从取箱真值采样开始的仿真时间  (s)',
                   ylabel='箱体原点高度  (m)')
        motion.set_title(f'策略箱心  ({x:.3f}, {y:.3f}, {z:.3f}) m    ·    偏航 {d["yaw_deg"]:.0f}°',
                         loc='left', pad=12)
        motion.grid(axis='y', alpha=.22)
    fig.suptitle(f"{result['engine']}   /   {result['dt_ms']} ms      支撑面、策略落点和实际箱体运动",
                 fontsize=17, y=.98)
    labels = ['无承重面片', '地板支撑', '高于地板的支撑面片', '选中足迹与箱心']
    fig.legend([Patch(color=c) for c in colors], labels, loc='upper center', ncol=4,
               bbox_to_anchor=(.5, 1-.55/fig.get_figheight()), frameon=False)
    fig.tight_layout(rect=[0,0,1,1-1.03/fig.get_figheight()], h_pad=2)
    fig.savefig(out, dpi=145)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--recheck', action='store_true')
    args = parser.parse_args()
    draw(args.folder, args.out, recheck=args.recheck)
