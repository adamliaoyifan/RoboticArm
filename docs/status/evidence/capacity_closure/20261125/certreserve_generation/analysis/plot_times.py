"""Presentation only; saved from the first executed plotting command."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

r=Path(__file__).resolve().parents[1]/'final'
d=json.loads((r/'summary.json').read_text())
rows=d['boxes']
labels=[f"{x['case']} / box {x['box']} ({x['fixture_kind']})"+
        (' [STOP]' if x['status']!='complete' else '') for x in rows]
fig,ax=plt.subplots(figsize=(10,6))
left=[0.]*len(rows)
for key,label,color in [('prepare_driver_s','Prepare','#4477aa'),('execute_s','Execute','#228833'),
                        ('return_s','Return','#ccbb44'),('spawn_s','Spawn','#999999')]:
    values=[x[key] for x in rows]
    ax.barh(labels,values,left=left,label=label,color=color)
    left=[a+b for a,b in zip(left,values)]
ax.invert_yaxis()
ax.set_xlabel('Host wall time (s); nested carry time excluded from stack')
ax.set_title('Current-policy mixed sequences: completed prefixes 3 / 1 / 2')
ax.legend(loc='lower right')
ax.grid(axis='x',alpha=.2)
fig.tight_layout()
fig.savefig(r/'box_times.png',dpi=160)
plt.close(fig)
