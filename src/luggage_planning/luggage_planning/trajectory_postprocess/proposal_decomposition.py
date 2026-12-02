"""Verified offline mesh assets for optimizer proposals, never final geometry.

Approximate convex decomposition does not establish conservative containment.
Every output still requires the unchanged original-scene native certificate.
"""
import copy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def read_assets(manifest_path, *, recorder=None):
    path=Path(manifest_path).resolve(strict=True)
    raw=path.read_bytes()
    if len(raw)>1024*1024:
        raise ValueError('DECOMPOSITION_MANIFEST_LIMIT')
    if recorder is not None:recorder("manifest.json",raw)
    manifest=json.loads(raw)
    if manifest.get('schema')!=1 or manifest.get('role')!='proposal_only':
        raise ValueError('DECOMPOSITION_PROPOSAL_SCHEMA_REQUIRED')
    entries=manifest.get('meshes')
    if not isinstance(entries,list) or not 1<=len(entries)<=32:
        raise ValueError('DECOMPOSITION_MESH_LIMIT')
    evidence=[('manifest.json',raw)];seen=set();total=0;parts_count=0
    for entry in entries:
        key=(entry.get('link_name'),entry.get('collision_index'))
        if not isinstance(key[0],str) or type(key[1]) is not int or key[1]<0 or key in seen:
            raise ValueError('DECOMPOSITION_TARGET_INVALID')
        seen.add(key)
        parts=entry.get('parts')
        if not isinstance(parts,list) or not parts:
            raise ValueError('DECOMPOSITION_PARTS_REQUIRED')
        for part in parts:
            relative=Path(part['file'])
            asset=(path.parent/relative).resolve(strict=True)
            if relative.is_absolute() or not asset.is_relative_to(path.parent) or asset.suffix!='.ply':
                raise ValueError('DECOMPOSITION_ASSET_PATH')
            size=asset.stat().st_size;total+=size;parts_count+=1
            if size>8*1024*1024 or total>64*1024*1024 or parts_count>512:
                raise ValueError('DECOMPOSITION_ASSET_LIMIT')
            data=asset.read_bytes()
            if recorder is not None:recorder(str(relative),data)
            if hashlib.sha256(data).hexdigest()!=part.get('sha256'):
                raise ValueError('DECOMPOSITION_ASSET_HASH')
            evidence.append((str(relative),data))
    return path,manifest,evidence


def apply_assets(robot,manifest_path,*,exact_robot_links=()):
    path,manifest,_=read_assets(manifest_path)
    links={link.attrib['name']:link for link in robot.findall('link')}
    originals={name:tuple(link.findall('collision')) for name,link in links.items()}
    for entry in manifest['meshes']:
        name=entry['link_name'];index=entry['collision_index']
        if name in exact_robot_links:
            raise ValueError('DECOMPOSITION_EXACT_LINK_CONFLICT')
        if name not in links or index>=len(originals[name]):
            raise ValueError('DECOMPOSITION_TARGET_MISSING')
        link=links[name];original=originals[name][index]
        geometry=original.find('geometry')
        shapes=list(geometry) if geometry is not None else []
        if len(shapes)!=1 or shapes[0].tag not in ('mesh','convex_mesh'):
            raise ValueError('DECOMPOSITION_SOURCE_MESH_REQUIRED')
        mesh=shapes[0];source=Path(mesh.attrib['filename']).resolve(strict=True)
        if hashlib.sha256(source.read_bytes()).hexdigest()!=entry.get('source_sha256'):
            raise ValueError('DECOMPOSITION_SOURCE_HASH')
        # Decomposed vertices stay in source mesh coordinates; preserve the
        # original collision origin and mesh scale exactly.
        location=list(link).index(original);link.remove(original)
        for part_index,part in enumerate(entry['parts']):
            collision=copy.deepcopy(original)
            collision.set('name',f'proposal_decomposition_{index}_{part_index}')
            target=collision.find('geometry');target.clear()
            attributes=dict(filename=str(path.parent/part['file']),convert='true')
            if 'scale' in mesh.attrib:attributes['scale']=mesh.attrib['scale']
            ET.SubElement(target,'convex_mesh',**attributes)
            link.insert(location+part_index,collision)


def snapshot_assets(manifest_path, destination, *, recorder=None):
    """Copy verified bytes once so the worker consumes exactly recorded assets."""
    _, _, evidence = read_assets(manifest_path, recorder=recorder)
    destination = Path(destination)
    destination.mkdir(exist_ok=False)
    root = destination.resolve(strict=True)
    for name, data in evidence:
        target = (root / name).resolve()
        if not target.is_relative_to(root):
            raise ValueError('DECOMPOSITION_SNAPSHOT_PATH')
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    return root / 'manifest.json'
