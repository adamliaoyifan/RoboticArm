"""A worker keeps the solver, maps and ranker private to a single policy."""
import json
from pathlib import Path
import time
import traceback


def configure(commands):
    parser = commands.add_parser('evaluate')
    parser.add_argument('--jobs', type=Path, required=True)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--position-ranker', choices=['native', 'hybrid', 'learned'], default='native')
    parser.add_argument('--policy-weights', default='')
    parser.add_argument('--weights-sha256', default='')
    parser.add_argument('--manifest-sha256', default='')
    parser.add_argument('--placement-policy', choices=['legacy', 'priority'], default='legacy')


def evaluate(args):
    from ..episodes.cli import episode
    from ..episodes.environment import Task
    jobs = json.loads(args.jobs.read_bytes())
    task = Task(args)
    try:
        with (args.out/'results.jsonl').open('x') as log:
            for world, job in enumerate(jobs):
                start = time.monotonic()
                try:
                    result = episode(task, **job, world=world)
                    folder = Path(result['folder'])
                    actions = result['actions']
                    volume = 0.
                    observations = []
                    for i in range(len(actions)+1):
                        obs = json.loads((folder/str(i)/'observation.json').read_bytes())
                        observations.append(obs['view'])
                        if i < len(actions) and actions[i]['outcome']['success']:
                            x, y, z = task.worlds[world]['queue'][i].dimensions
                            volume += x*y*z
                    result.update(volume_m3=volume, observations=observations,
                                  stable=sum(a['outcome']['success'] for a in actions))
                except Exception as error:
                    result = dict(**job, error=str(error), traceback=traceback.format_exc())
                finally:
                    task.worlds.pop(world, None)
                result.update(elapsed_s=time.monotonic()-start)
                log.write(json.dumps(result, allow_nan=False)+'\n')
                log.flush()
    finally:
        task.close()
    return 0
