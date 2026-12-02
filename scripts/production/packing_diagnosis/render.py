"""Static figures from preserved measured geometry and native O evidence."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon, Rectangle
import numpy as np
from scipy.spatial import ConvexHull

from .evidence import read_json, write_json


def outline(ax, corners, axes, color, label, linestyle='-'):
    points = np.asarray(corners)[:,axes]
    hull = ConvexHull(points)
    ax.add_patch(Polygon(points[hull.vertices], fill=False, edgecolor=color,
                         linewidth=1.7, linestyle=linestyle, label=label))


def render(output):
    output = Path(output)
    statistics = read_json(output / 'statistics.json')
    policy = statistics['collision_policy']
    annotations = []
    for case in statistics['cases']:
        index = case['index']
        admissions = read_json(output / f'box{index}_admissions.json')
        selected = case['selected_pose_admission']
        samples = [admissions[0]]
        occupied = next((a for a in admissions if a['reason']=='release_envelope_volume_occupied'), None)
        samples.append(occupied or admissions[min(8,len(admissions)-1)])
        samples.append(selected)
        surface = read_json(output / f'box{index}_surface.json')
        volume = np.load(output / f'box{index}_volume.npz', allow_pickle=False)
        origin, resolution = volume['origin_container'], float(volume['resolution_m'])
        states, active = volume['states'], volume['active']
        nz, ny, nx = states.shape
        state = np.array([[{'free':0,'occupied':1,'unknown':2}[s] for s in row] for row in surface['state']])
        hull = case['hull_descriptor']
        fig, axes = plt.subplots(2,3,figsize=(16,10),constrained_layout=True)
        for column, admission in enumerate(samples):
            top, side = axes[:,column]
            top.imshow(state.T, origin='lower', extent=(origin[0],origin[0]+nx*resolution,
                origin[1],origin[1]+ny*resolution), cmap=ListedColormap(['#eff8ee','#e3a35a','#aaaaaa']),
                vmin=0,vmax=2,interpolation='nearest')
            top.add_patch(Rectangle((-hull['length']/2,-hull['width']/2),hull['length'],hull['width'],
                                   fill=False,edgecolor='black',label='ULD outer XY bound'))
            if hull.get('chamfer'):
                top.axhline(hull['chamfer']['floor_y'],color='black',linestyle=':',label='chamfer floor edge')
            for depth in np.arange(case['region_width_m'],hull['length'],case['region_width_m']):
                top.axvline(hull['length']/2-depth,color='#777777',linestyle=':',linewidth=.6)
            nominal = admission['settled_measured_corners_container']
            enclosure = admission['release_envelope_corners_container']
            outline(top,nominal,[0,1],'#0055b7','measured size at candidate')
            outline(top,enclosure,[0,1],'#c32632','frozen release enclosure')
            top.scatter(*admission['center_container'][:2],c='black',s=14)
            top.set(xlabel='container X (m); deep end right',ylabel='container Y (m)',
                xlim=(-.88,.88),ylim=(-1.08,1.08),aspect='equal',
                title=admission['candidate_id'].split(':')[0]+'\n'+str(admission['reason'] or 'ADOPTED'))
            # This is an explicitly named source-voxel slice, not a fabricated
            # box obstacle and not a projection substituted for online volume.
            iy=int(np.clip(np.floor((admission['center_container'][1]-origin[1])/resolution),0,ny-1))
            voxels=states[:,iy,:]
            palette=np.where(~active[:,iy,:],3,np.where(voxels==2,1,np.where(voxels==1,0,2)))
            side.imshow(palette,origin='lower',extent=(origin[0],origin[0]+nx*resolution,
                origin[2],origin[2]+nz*resolution),cmap=ListedColormap(['#eff8ee','#e3a35a','#aaaaaa','#dddddd']),
                vmin=0,vmax=3,interpolation='nearest')
            side.add_patch(Rectangle((-hull['length']/2,hull['floor_z']),hull['length'],hull['ceiling_z']-hull['floor_z'],
                                    fill=False,edgecolor='black'))
            outline(side,nominal,[0,2],'#0055b7','predicted settled measured box')
            release=np.asarray(nominal)+np.array([0,0,admission['release_gap_m']])
            outline(side,release,[0,2],'#0055b7','nominal release pose','--')
            outline(side,enclosure,[0,2],'#c32632','frozen release enclosure')
            side.set(xlabel='container X (m)',ylabel='container absolute Z (m)',
                xlim=(-.88,.88),ylim=(.4,2.1),aspect='equal',
                title=f'O voxel slice at container Y={origin[1]+(iy+.5)*resolution:.3f} m')
            top.legend(fontsize=7,loc='upper left')
            side.legend(fontsize=7,loc='upper left')
        caption = (f'Box {index} | O epoch {case["map_epoch"]}, revision {case["map_revision"]} | all coordinates container absolute\n'
            'Green: O free (includes declared empty); orange: occupied; grey: unknown/inactive. '
            'Blue poses are predictions from measured geometry, not observed placement.\n'
            f'Release enclosure shown before separate occupied-obstacle margins: XY={policy["collision_margin_m"]:.3f} m, '
            f'Z={policy["vertical_collision_margin_m"]:.3f} m; no robot-route claim.')
        fig.suptitle(caption,fontsize=11)
        annotations.append(dict(box=index,map_epoch=case['map_epoch'],caption=caption))
        fig.savefig(output/f'box{index}.png',dpi=150)
        plt.close(fig)
    fig, axes=plt.subplots(3,1,figsize=(12,9),constrained_layout=True)
    for ax,case in zip(axes,statistics['cases']):
        leg=next(row for row in case['trajectories'] if row['name']=='carry')
        times=np.r_[0,np.cumsum([edge['duration_s'] for edge in leg['edges']])]
        joints=np.vstack([leg['start_q_rad'],np.asarray(leg['start_q_rad'])+
                          np.cumsum([edge['delta_q_rad'] for edge in leg['edges']],axis=0)])
        for j,name in enumerate(leg['joint_names']):ax.plot(times,joints[:,j],'.-',label=name)
        ax.set(xlabel='planned carry time (s)',ylabel='raw joint angle (rad)',
               title=f'Box {case["index"]}: {leg["duration_s"]:.3f} s; preserved winding')
        ax.grid(alpha=.2)
    axes[0].legend(ncol=3,fontsize=8)
    fig.savefig(output/'carry_paths.png',dpi=150)
    plt.close(fig)
    stages=statistics['driver_stages'];start=min(s['begin'] for s in stages)
    fig,ax=plt.subplots(figsize=(12,7),constrained_layout=True)
    for i,stage in enumerate(stages):
        color='#d87745' if 'execute' in stage['stage'] else '#3979ac' if 'prepare' in stage['stage'] else '#8b9f8c'
        ax.barh(i,stage['elapsed_s'],left=stage['begin']-start,color=color)
        ax.text(stage['begin']-start+stage['elapsed_s']+.8,i,f'{stage["elapsed_s"]:.2f}s',va='center',fontsize=8)
    unassigned=statistics['timing_reconciliation']['driver_unassigned_s']
    timeline_caption=f'Recorded driver intervals; {unassigned:.3f} s outside named stages'
    ax.set(yticks=range(len(stages)),yticklabels=[s['stage'] for s in stages],
           xlabel='host monotonic seconds since driver readiness',title=timeline_caption)
    ax.invert_yaxis();ax.grid(axis='x',alpha=.2)
    fig.savefig(output/'wall_timeline.png',dpi=150)
    plt.close(fig)
    write_json(output/'render_metadata.json',dict(case_annotations=annotations,
        collision_policy=policy,driver_unassigned_s=unassigned,timeline_caption=timeline_caption))


if __name__=='__main__':
    import sys
    render(sys.argv[1])
