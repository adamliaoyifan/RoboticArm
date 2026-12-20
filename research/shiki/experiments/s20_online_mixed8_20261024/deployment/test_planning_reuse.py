import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import numpy as np

from planning_runtime import RuntimePool, model_key, runtime_catalog

EXPERIMENT = Path(__file__).resolve().parent.parent
sys.path.insert(0,str(EXPERIMENT))
from straight_place.verified_ik_seeds import VerifiedIKSeeds


class RuntimeReuseTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)
        self.robot = self.path/'robot.urdf';self.robot.write_text('robot-v1')
        self.calibration = self.path/'scene.yaml';self.calibration.write_text('scene-v1')
        self.compare_patch = patch.dict(sys.modules,compare=SimpleNamespace(SCENE=self.calibration))
        self.compare_patch.start();self.addCleanup(self.compare_patch.stop)

    def test_preallocated_slots_keep_observed_prefix_and_current_dimensions(self):
        profile=dict(task_mode='stacked14',packing=dict(nominal_arrivals_m=[[.54,.35,.23],[.54,.36,.23]]))
        first=runtime_catalog(profile,[],[.54,.35,.23])
        second=runtime_catalog(profile,[[.54,.35,.23]],[.54,.36,.23])
        self.assertEqual(first,second)
        self.assertEqual(runtime_catalog(profile,[],[.51,.34,.22])[0],[.51,.34,.22])

    def test_content_key_invalidates_model_options_and_calibration(self):
        catalog=[[.54,.35,.23]]
        key=lambda p,o=None:model_key(catalog,p,o or {},{'observation':{'q_rad':[0]*6}})
        clone=self.path/'next.urdf';clone.write_text(self.robot.read_text())
        before=key(self.robot)
        self.assertEqual(before,key(clone))
        clone.write_text('robot-v2');self.assertNotEqual(before,key(clone))
        self.assertNotEqual(before,key(self.robot,{'static_boxes':[{'id':'new'}]}))
        self.calibration.write_text('scene-v2');self.assertNotEqual(before,key(self.robot))

    def test_pick_reuses_model_restores_callbacks_and_resets_held_state(self):
        frame=Mock();execute=Mock()
        runtime=SimpleNamespace(frame=frame,execute=execute,w=SimpleNamespace(held=4),events=['old'])
        factory=Mock(return_value=runtime)
        collider=Mock(side_effect=lambda w:SimpleNamespace(filters={(0,1)},last_hits=[]))
        modules={'suitcase_capture':SimpleNamespace(make_runtime=factory),
                 'observed_collision':SimpleNamespace(Collision=collider)}
        pool=RuntimePool()
        with patch.dict(sys.modules,modules):
            r,a=pool.pick(self.path,[[.54,.35,.23]],self.robot,{}, {})
            r.frame=Mock();r.execute=Mock();r.w.held=7;r.events.append('stale')
            r.collision.filters.add((2,3))
            r,b=pool.pick(self.path,[[.54,.35,.23]],self.robot,{}, {})
            self.assertFalse(a['reused']);self.assertTrue(b['reused'])
            self.assertEqual(factory.call_count,1)
            self.assertIs(r.frame,frame);self.assertIs(r.execute,execute)
            self.assertIsNone(r.w.held);self.assertEqual(r.events,[])
            self.assertEqual(r.collision.filters,{(0,1)})


class VerifiedSeedTests(unittest.TestCase):
    def setUp(self):
        self.cache=VerifiedIKSeeds(capacity=2)
        self.position=np.array([1.,2.,3.]);self.rotation=np.array([0.,0.,0.,1.]);self.q=np.zeros(6)

    def test_only_committed_records_lookup_and_branch_guard(self):
        self.assertIsNone(self.cache.lookup('B1_INSERT',self.position,self.rotation,self.q))
        self.cache.remember('B1_INSERT',[(self.position,self.rotation,self.q)])
        self.assertTrue(self.cache.lookup('B2_INSERT',self.position,-self.rotation,self.q)[1])
        self.assertIsNone(self.cache.lookup('B2_LOWER',self.position,self.rotation,self.q))
        self.assertIsNone(self.cache.lookup('B2_INSERT',self.position,self.rotation,np.ones(6)))
        self.assertIsNone(self.cache.lookup('B2_INSERT',self.position+[.04,0,0],self.rotation,self.q))

    def test_no_candidate_uses_original_solver_and_seed(self):
        ik=SimpleNamespace(_solve_once=Mock(return_value=(True,self.q.copy())))
        self.cache.solve(ik,self.position,self.rotation,self.q,'B1_INSERT')
        self.assertEqual(ik._solve_once.call_count,1)
        self.assertEqual(self.cache.stats['full_solves'],1)

    def test_exact_candidate_requires_fresh_fk_acceptance(self):
        self.cache.remember('B1_INSERT',[(self.position,self.rotation,self.q)])
        ik=SimpleNamespace(_solve_once=Mock())
        with patch.object(self.cache,'accept',return_value=True) as accept:
            ok,q=self.cache.solve(ik,self.position,self.rotation,self.q,'B2_INSERT')
        self.assertTrue(ok);np.testing.assert_array_equal(q,self.q)
        accept.assert_called_once();ik._solve_once.assert_not_called()

    def test_failed_short_solve_falls_back_to_original_seed(self):
        self.cache.remember('B1_INSERT',[(self.position,self.rotation,self.q)])
        reference=self.q+.01
        ik=SimpleNamespace(_solve_once=Mock(return_value=(True,reference)))
        with patch.object(self.cache,'short_solve',return_value=self.q),patch.object(self.cache,'accept',return_value=False):
            self.cache.solve(ik,self.position+[.01,0,0],self.rotation,reference,'B2_INSERT')
        self.assertEqual(ik._solve_once.call_count,1)
        np.testing.assert_array_equal(ik._solve_once.call_args.args[2],reference)
        self.assertEqual(self.cache.stats['warm_solves'],0)

    def test_cache_capacity_is_bounded(self):
        self.cache.remember('B1_INSERT',[(self.position+[i*.01,0,0],self.rotation,self.q) for i in range(4)])
        self.assertEqual(len(self.cache.entries),2)


@unittest.skipUnless(os.name=='posix','Dedicated-FD session runs on the Linux planner host')
class PersistentProtocolTests(unittest.TestCase):
    def test_failed_request_replies_and_next_request_uses_same_process(self):
        from planning_session import PlanningSession
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)
            with (path/'session.log').open('w') as log:
                session=PlanningSession(dict(os.environ),log,EXPERIMENT.parents[1])
                pid=session.process.pid
                try:
                    for i in range(2):
                        argv=[]
                        for name in ['observation','grasp','snapshot','site-urdf']:
                            argv+=['--'+name,str(path/'missing')]
                        argv+=['--output',str(path/f'round_{i}')]
                        self.assertEqual(session.submit(argv).wait(),1)
                        self.assertIsNone(session.process.poll())
                        self.assertEqual(session.process.pid,pid)
                finally:
                    session.close()
                self.assertIsNotNone(session.process.poll())

    def test_interrupted_ticket_cleanup_does_not_wait_for_protocol_reply(self):
        from planning_session import PlanningSession
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)
            with (path/'session.log').open('w') as log:
                session=PlanningSession(dict(os.environ),log,EXPERIMENT.parents[1])
                try:
                    ticket=session.submit(['--output',str(path/'unused')])
                    ticket.terminate()
                    self.assertIsNotNone(ticket.wait())
                finally:
                    session.close()


if __name__=='__main__':unittest.main()
