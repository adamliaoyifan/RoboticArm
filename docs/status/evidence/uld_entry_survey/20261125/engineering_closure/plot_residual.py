"""Reproduce orthogonal projections of the final native leased evidence."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root = Path(__file__).resolve().parent
summary = json.loads((root/'analysis05/summary.json').read_bytes())
final = next(row for row in summary['maps'] if row['revision'] == 219)
unknown = np.load(root/f"analysis05/map{final['index']:02}.npz")['states'] == 0
fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout='constrained')
origin = np.array([-summary['descriptor']['length']/2, -summary['descriptor']['width']/2, summary['descriptor']['floor_z']])
end = origin+np.array(summary['dimensions_xyz'])*.02
for ax, data, extent, title, xlabel, ylabel in [
    (axes[0, 0], unknown.sum(axis=0), [origin[0], end[0], origin[1], end[1]], 'Unknown cells per XY column', 'Container X (m)', 'Container Y (m)'),
    (axes[0, 1], unknown.sum(axis=1), [origin[0], end[0], origin[2], end[2]], 'Unknown cells along Y', 'Container X (m)', 'Container absolute Z (m)'),
    (axes[1, 0], unknown.sum(axis=2), [origin[1], end[1], origin[2], end[2]], 'Unknown cells along X', 'Container Y (m)', 'Container absolute Z (m)')]:
    image = ax.imshow(data, origin='lower', extent=extent, aspect='auto', cmap='magma')
    ax.set(title=title, xlabel=xlabel, ylabel=ylabel)
    fig.colorbar(image, ax=ax)
axes[0, 0].plot([-.745]*2, [-.928, .398], c='cyan', lw=4, label='Configured opening')
axes[0, 0].legend(loc='lower right')
records = []
for path in sorted((root/'survey03/driver').glob('*_entry_survey.json.cdr')):
    row = json.loads(path.read_bytes())
    if row['stage'] == 'view_result':
        records.append(row)
axes[1, 1].bar(range(1, len(records)+1), [row['actual_newly_confirmed'] for row in records])
axes[1, 1].set(yscale='log', xlabel='View attempt', ylabel='Actual newly confirmed cells', title='Measured gain; logarithmic scale')
axes[1, 1].set_xticks(range(1, len(records)+1))
fig.suptitle(f"Survey03: {final['unknown']:,} / {final['active']:,} active cells remain unknown\nFour guarded views and return completed; full-volume gate refused loading")
fig.savefig(root/'analysis05/entry_survey_unknown.png', dpi=150)
print('wrote analysis05/entry_survey_unknown.png')
