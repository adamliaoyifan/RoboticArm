"""Independent episode and training ports."""
import contextlib
import json
from pathlib import Path
import sys
import traceback


def add_commands(commands):
    for name in ('task', 'episode'):
        parser = commands.add_parser(name)
        if name == 'task':
            parser.add_argument('--root', type=Path, required=True)
        else:
            parser.add_argument('--case', type=Path, required=True)
            parser.add_argument('--restore', type=Path)
            parser.add_argument('--order', choices=['A', 'B'], default='A')
            parser.add_argument('--seed', type=int, default=0)
        parser.add_argument('--out', type=Path, required=True)
        parser.add_argument('--position-ranker', choices=['native','learned','hybrid'], default='native')
        parser.add_argument('--policy-weights', default='')
        parser.add_argument('--placement-policy', choices=['legacy','priority'], default='legacy')


def episode(task, case, seed, order, snapshot=None, world=0):
    if snapshot:
        frozen = json.loads(Path(snapshot['path']).read_bytes())
        if frozen['case'] != case:
            raise ValueError('RESTORE_CASE_MISMATCH')
        order, seed = frozen['order'], frozen['seed']
        task.restore(world, snapshot)
    else:
        task.reset(world, case, seed, order)
    state = task.worlds[world]
    while not state.get('terminal') and state['observation']['order']:
        task.step(world, state['observation']['order'][0])
    return dict(case=case, seed=seed, order=order, terminal=state.get('terminal') or 'NO_POSITION',
                actions=state['actions'], snapshot=state['snapshot'], folder=str(state['folder']))


def run(args):
    if args.command == 'episode':
        args.root = args.case.resolve().parent
    output = sys.stdout
    with contextlib.redirect_stdout(sys.stderr):
        from .environment import Task
        task = Task(args)
        try:
            if args.command == 'episode':
                pointer = json.loads(args.restore.read_bytes()) if args.restore else None
                result = episode(task, args.case.name, args.seed, args.order, pointer)
                (args.out/'result.json').write_text(json.dumps(result, indent=2))
                print(args.out/'result.json', file=output)
                return 0
            operations = dict(reset=task.reset, step=task.step, restore=task.restore)
            for line in sys.stdin:
                try:
                    message = json.loads(line)
                    response = operations[message.pop('op')](**message)
                except Exception as error:
                    traceback.print_exc()
                    response = dict(error=type(error).__name__, detail=str(error))
                print(json.dumps(response, allow_nan=False), file=output, flush=True)
        finally:
            task.close()
    return 0
