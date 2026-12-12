"""Small deterministic model files for launch metadata checks. No worker is started."""
import hashlib
import json
import struct

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import load_scene_tf_config


def release_files(folder, scene, sign=1):
    folder.mkdir()
    path = folder / 'model.safetensors'
    header = json.dumps({'weight': dict(dtype='F32', shape=[1, 4], data_offsets=[0, 16])}).encode()
    header += b' ' * (-len(header) % 8)
    path.write_bytes(struct.pack('<Q', len(header)) + header + struct.pack('<4f', sign, 0, 0, 0))
    model = dict(geometry=descriptor_from_scene_config(load_scene_tf_config(scene)).geometry_hash,
                 architecture='linear-v1', features='position-v1', dtype='float32',
                 normalization='identity-v1', weights_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                 columns=['x_container_m', 'y_container_m', 'z_container_m', 'swapped_xy'])
    (folder / 'model.json').write_text(json.dumps(model))
    return str(path)
