"""Audit the archived G12 identity refusal; never load or authorize an atlas."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--analysis', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    launch_path = args.run/'runtime/launch.json'
    launch = json.loads(launch_path.read_text())
    receipt_path = Path(launch['operation_atlas']['parameters']['atlas_qualification_file'])
    source = receipt_path.parent
    receipt = json.loads(receipt_path.read_text())
    runtime_urdf = (args.run/'runtime/robot.urdf').read_bytes()
    runtime_srdf = (args.run/'runtime/robot.srdf').read_bytes()
    reviewed_urdf = (source/'robot_description.xml').read_bytes()
    reviewed_srdf = (source/'robot_description_semantic.xml').read_bytes()
    differences = []

    def compare(left, right, path=''):
        assert left.tag == right.tag and len(left) == len(right), 'XML_STRUCTURE_DIFFERS'
        current = path+'/'+left.tag
        if (left.attrib != right.attrib or (left.text or '').strip() != (right.text or '').strip()):
            differences.append(dict(xpath=current, runtime_attributes=left.attrib,
                reviewed_attributes=right.attrib, runtime_text=(left.text or '').strip(),
                reviewed_text=(right.text or '').strip()))
        for index, (a, b) in enumerate(zip(left, right)):
            compare(a, b, current+f'[{index}]')

    compare(ET.fromstring(runtime_urdf), ET.fromstring(reviewed_urdf))
    assert len(differences) == 1, differences
    difference = differences[0]
    assert difference['xpath'].endswith('/gazebo[0]/plugin[2]/parameters'), difference
    current_path, old_path = difference['runtime_text'], difference['reviewed_text']
    assert Path(current_path).is_absolute() and Path(old_path).is_absolute()
    current_resource, old_resource = Path(current_path).read_bytes(), Path(old_path).read_bytes()
    checks = dict(
        analysis_expected=sha(args.analysis.read_bytes()) == '9fc5cf28f77b4f4853bd78c1c21129c6fe2d04c65a5fe148a2588386d784cd31',
        runtime_raw_hash=sha(runtime_urdf+runtime_srdf) == launch['model_sha256'],
        reviewed_raw_hash=sha(reviewed_urdf+reviewed_srdf) == receipt['model_sha256'],
        runtime_and_reviewed_raw_differ=launch['model_sha256'] != receipt['model_sha256'],
        scene_revision_matches=launch['scene_revision'] == receipt['scene_revision'],
        srdf_identical=runtime_srdf == reviewed_srdf,
        single_path_replacement_byte_exact=runtime_urdf.replace(current_path.encode(),old_path.encode()) == reviewed_urdf,
        referenced_resources_byte_identical=current_resource == old_resource,
        consumer_records_refusal=launch['operation_atlas']['status'] == 'REVIEWED_IDENTITY_MISMATCH_ONLINE_IK',
    )
    result = dict(schema='g12-historical-model-binding-audit-v1', passed=all(checks.values()),
        checks=checks, runtime_raw_sha256=sha(runtime_urdf+runtime_srdf),
        reviewed_raw_sha256=sha(reviewed_urdf+reviewed_srdf), difference=difference,
        resource_sha256=sha(current_resource), raw_urdf_sizes=[len(runtime_urdf),len(reviewed_urdf)],
        inputs={str(p.resolve()):sha(p.read_bytes()) for p in (launch_path,receipt_path,args.analysis,
            args.run/'runtime/robot.urdf',args.run/'runtime/robot.srdf',source/'robot_description.xml',
            source/'robot_description_semantic.xml',Path(current_path),Path(old_path))},
        scope='This one archived pair only. No receipt migration, portable identity implementation, atlas activation or motion success is certified.')
    with args.output.open('x') as stream:
        stream.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],checks=len(checks),resource_sha256=result['resource_sha256'])))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
