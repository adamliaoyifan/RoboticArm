"""Optional dependency behavior controls; no robot execution or ROS graph."""
import time
import xml.etree.ElementTree as ET
import numpy as np
import pytest

pytest.importorskip('tesseract_robotics')
pytest.importorskip('moveit_msgs')
from moveit_msgs.msg import PlanningScene, Constraints
from luggage_planning.trajectory_postprocess.scene_bridge import export_scene, tesseract_scene


def simple_model():
    robot = ET.Element('robot', name='postprocess_control')
    ET.SubElement(robot, 'link', name='world')
    parent = 'world'
    for i in range(1, 7):
        name = 'suction_contact_frame' if i == 6 else f'link{i}'
        ET.SubElement(robot, 'link', name=name)
        joint = ET.SubElement(robot, 'joint', name=f'elfin_joint{i}', type='revolute')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz='0 0 0.1')
        ET.SubElement(joint, 'axis', xyz='0 0 1')
        ET.SubElement(joint, 'limit', lower='-3', upper='3', velocity='1', effort='10')
        parent = name
    semantic = '<robot name="postprocess_control"><group name="elfin_arm"><chain base_link="world" tip_link="suction_contact_frame"/></group></robot>'
    return ET.tostring(robot, encoding='unicode'), semantic


def test_scene_rejects_diff_and_malformed_acm(tmp_path):
    robot, semantic = simple_model()
    scene = PlanningScene(is_diff=True)
    with pytest.raises(ValueError, match='FULL_SCENE'):
        export_scene(robot, semantic, scene, tmp_path)
    scene.is_diff = False
    scene.allowed_collision_matrix.entry_names = ['world']
    with pytest.raises(ValueError, match='INVALID_ACM'):
        export_scene(robot, semantic, scene, tmp_path)


def test_trajopt_moves_free_waypoint_preserves_anchors(tmp_path):
    from luggage_planning.trajectory_postprocess.trajopt_backend import optimize_rows
    retained = tesseract_scene(*simple_model(), PlanningScene(), tmp_path)
    rows = np.zeros((5, 6)); rows[-1] = .2; rows[1] = .6; rows[2] = -.4; rows[3] = .1
    result = optimize_rows(retained[0], [f'elfin_joint{i}' for i in range(1, 7)],
                           rows, (3,), remaining_s=8.)
    assert np.array_equal(result[[0, 3, 4]], rows[[0, 3, 4]])
    assert np.linalg.norm(np.diff(result, axis=0)) < np.linalg.norm(np.diff(rows, axis=0))


def test_drake_timed_spline_preserves_endpoints(tmp_path):
    pytest.importorskip('pydrake')
    from luggage_planning.trajectory_postprocess.drake_backend import optimize_spline
    retained = tesseract_scene(*simple_model(), PlanningScene(), tmp_path)
    rows = np.array([[0.]*6, [.1]*6, [.2]*6])
    stamps, positions, velocities, accelerations, anchors = optimize_spline(
        retained[0], [f'elfin_joint{i}' for i in range(1, 7)], rows, (), [Constraints()],
        duration_s=10., velocity_limit=.2, acceleration_limit=.2,
        deadline=time.monotonic()+8.)
    assert anchors == () and stamps[0] == 0 and np.all(np.diff(stamps)>0)
    assert stamps[-1] < 10e9
    assert np.array_equal(positions[[0, -1]], rows[[0, -1]])
    assert np.array_equal(velocities[[0, -1]], np.zeros((2, 6)))
    assert np.array_equal(accelerations[[0, -1]], np.zeros((2, 6)))


@pytest.mark.parametrize("robot_mesh_policy", ["exact", "convex"])
@pytest.mark.parametrize("contact_manager", ["bullet", "fcl"])
def test_concave_opening_stays_open_but_wall_contact_is_rejected(tmp_path,robot_mesh_policy,contact_manager):
    from geometry_msgs.msg import Point,Pose
    from shape_msgs.msg import Mesh,MeshTriangle
    from moveit_msgs.msg import CollisionObject
    from luggage_planning.trajectory_postprocess.tesseract_oracle import StateOracle
    robot,semantic=simple_model();xml=ET.fromstring(robot)
    tool=next(link for link in xml.findall('link') if link.attrib['name']=='suction_contact_frame')
    collision=ET.SubElement(tool,'collision')
    ET.SubElement(ET.SubElement(collision,'geometry'),'sphere',radius='.02')
    robot=ET.tostring(xml,encoding='unicode')
    vertices=[Point(x=x,y=y,z=z) for z in (.4,.8) for x,y in ((-.1,-.1),(.1,-.1),(.1,.1),(-.1,.1))]
    faces=[]
    for i in range(4):
        j=(i+1)%4;faces.extend([MeshTriangle(vertex_indices=[i,j,j+4]),MeshTriangle(vertex_indices=[i,j+4,i+4])])
    for name,offset,expected in [('opening',0.,True),('wall',.1,False)]:
        scene=PlanningScene();obj=CollisionObject(id='open_tunnel');obj.header.frame_id='world'
        pose=Pose();pose.orientation.w=1.;pose.position.x=offset
        obj.meshes=[Mesh(vertices=vertices,triangles=faces)];obj.mesh_poses=[pose]
        scene.world.collision_objects=[obj];folder=tmp_path/name;folder.mkdir()
        if contact_manager == 'fcl':
            with pytest.raises(ValueError,match='FCL_MESH_UNQUALIFIED'):
                tesseract_scene(robot,semantic,scene,folder,robot_mesh_policy=robot_mesh_policy,contact_manager=contact_manager)
            continue
        retained=tesseract_scene(robot,semantic,scene,folder,robot_mesh_policy=robot_mesh_policy,contact_manager=contact_manager)
        oracle=StateOracle(retained[0],[f'elfin_joint{i}' for i in range(1,7)],deadline=time.monotonic()+3.)
        assert (oracle.margins(np.zeros(6),Constraints())[0]>=0)==expected


@pytest.mark.parametrize('policy,expected', [('exact',7),('convex',8)])
def test_robot_mesh_policy_builds_requested_geometry(tmp_path,policy,expected):
    mesh=tmp_path/'tetra.ply'
    mesh.write_text('ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\nelement face 4\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n0.1 0 0\n0 0.1 0\n0 0 0.1\n3 0 2 1\n3 0 1 3\n3 0 3 2\n3 1 2 3\n')
    robot,semantic=simple_model();xml=ET.fromstring(robot)
    link=next(link for link in xml.findall('link') if link.attrib['name']=='link1')
    ET.SubElement(ET.SubElement(ET.SubElement(link,'collision'),'geometry'),'mesh',filename=str(mesh))
    retained=tesseract_scene(ET.tostring(xml,encoding='unicode'),semantic,PlanningScene(),tmp_path,robot_mesh_policy=policy)
    graph=retained[0].getSceneGraph();actual=graph.getLink('link1')
    assert actual.collision[0].geometry.getType()==expected
