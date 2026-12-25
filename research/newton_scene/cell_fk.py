"""Compute S20 link frames in the isolated Newton environment."""
import json
from pathlib import Path
import sys


def main(root):
    import newton
    from packing_newton.arm.kinematics import S20
    import warp

    if (newton.__version__, warp.__version__) != ('1.6.1', '1.17.0'):
        raise ValueError('unexpected FK engine')
    source = Path(__file__).parents[1] / 'packing_newton/arm/kinematics.py'
    if Path(S20.__init__.__code__.co_filename).read_bytes() != source.read_bytes():
        raise ValueError('S20 kinematics differ from replay')
    arm = S20((root / 'scene.urdf').read_text())
    poses = json.loads((root / 'joints.json').read_bytes())
    frames = {label: {k: v.tolist() for k, v in arm.fk(joints).items()}
              for label, joints in poses.items()}
    with (root / 'base_fk.json').open('x') as stream:
        json.dump(frames, stream, allow_nan=False)


if __name__ == '__main__':
    main(Path(sys.argv[1]))
