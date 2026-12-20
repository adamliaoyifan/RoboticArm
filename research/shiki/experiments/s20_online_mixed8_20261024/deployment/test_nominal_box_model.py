import copy
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from nominal_box_model import planning_box, centered_grasp, validate_centered_grasp, add_attachment_collisions


class NominalGeometryTests(unittest.TestCase):
    def setUp(self):
        self.profile=dict(task_mode='stacked14',packing=dict(
            nominal_arrivals_m=[[.54,.35,.23],[.54,.36,.23]],
            nominal_pose_anchor='observed_top_center_symmetric'))
        self.fitted=dict(dimensions_m=[.486,.334,.233],
            top_center_world_m=[.1,1.2,.3],T_world_box=np.eye(4).tolist())

    def test_measured_size_does_not_change_planning_geometry(self):
        before=copy.deepcopy(self.fitted)
        reference=planning_box(self.fitted,self.profile,0)
        for dims in ([.01,.01,.01],[2.,1.,.5],[.486,.334,.233]):
            fitted=copy.deepcopy(self.fitted);fitted['dimensions_m']=dims
            model=planning_box(fitted,self.profile,0)
            self.assertEqual(model['dimensions_m'],[.54,.35,.23])
            np.testing.assert_allclose(model['T_world_box'],reference['T_world_box'])
            self.assertEqual(model['observed_dimensions_m'],dims)
        self.assertEqual(self.fitted,before)

    def test_arrival_mapping_and_top_anchor(self):
        for index,dims in enumerate(([.54,.35,.23],[.54,.36,.23])):
            model=planning_box(self.fitted,self.profile,index)
            self.assertEqual(model['dimensions_m'],dims)
            transform=np.asarray(model['T_world_box'])
            np.testing.assert_allclose(transform[:3,3]+transform[:3,2]*dims[2]/2,
                                       self.fitted['top_center_world_m'])
        with self.assertRaises(ValueError):planning_box(self.fitted,self.profile,2)

    def test_invalid_observation_and_anchor_are_rejected(self):
        fitted=copy.deepcopy(self.fitted);fitted['top_center_world_m'][0]=float('nan')
        with self.assertRaises(ValueError):planning_box(fitted,self.profile,0)
        profile=copy.deepcopy(self.profile);profile['packing']['nominal_pose_anchor']='unknown'
        with self.assertRaises(ValueError):planning_box(self.fitted,profile,0)

    def test_upright_is_unchanged(self):
        self.assertEqual(planning_box(self.fitted,dict(task_mode='upright',packing={}),0),self.fitted)

    def test_centred_grasp_and_nominal_attachment_for_any_observed_size(self):
        tool=dict(components=[dict(name='panel',vertices_tcp=[[-.09,-.09,0],[.09,-.09,0],
                [.09,.09,0],[-.09,.09,0]]),dict(name='sensor',vertices_tcp=[
                [.24,-.03,.1],[.25,-.03,.1],[.25,.03,.1],[.24,.03,.1]])],
            contact_vertices_tcp=[[-.09,-.09,0],[.09,-.09,0],[.09,.09,0],[-.09,.09,0]],
            fixture_direction_tcp=[1,0,0])
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'tool.json';path.write_text(json.dumps(tool))
            for dims in ([.01,.01,.01],[2.,1.,.5],[.486,.334,.233]):
                fitted=copy.deepcopy(self.fitted);fitted['dimensions_m']=dims
                grasp=centered_grasp(path,fitted,self.profile,0,-.02)
                model=planning_box(fitted,self.profile,0)
                for candidate in grasp['candidates']:
                    self.assertTrue(validate_centered_grasp(candidate,fitted['top_center_world_m']))
                    np.testing.assert_allclose(np.asarray(candidate['T_world_tcp'])@
                        np.asarray(candidate['T_tcp_box_estimated']),model['T_world_box'],atol=1e-12)
                    self.assertEqual(candidate['contact_offset_world_m'],[0.,0.,-.02])
                self.assertEqual(grasp['planning_dimensions_m'],[.54,.35,.23])

    def test_lidar_collision_is_planning_copy_and_not_duplicated(self):
        xml=ET.fromstring('<robot><link name="mid360_mount_frame"><visual><origin xyz="0 0 .03"/>'
            '<geometry><box size=".065 .065 .060"/></geometry></visual></link></robot>')
        self.assertEqual(add_attachment_collisions(xml,self.profile),['mid360_mount_frame'])
        self.assertEqual(add_attachment_collisions(xml,self.profile),[])
        link=xml.find('link')
        self.assertEqual(len(link.findall('collision')),1)
        self.assertEqual(ET.tostring(link.find('visual/geometry')),
                         ET.tostring(link.find('collision/geometry')))


if __name__=='__main__':unittest.main()
