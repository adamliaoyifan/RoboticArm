"""Exercise the actual pre-IK route builder without initializing a robot."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
import numpy as np


class EntrancePrefilterTests(unittest.TestCase):
    def build(self,ceiling=1.48,clear=True):
        tree=ast.parse(Path(__file__).with_name('optimized_cycle_place.py').read_text())
        node=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='entrance_routes')
        calls=[]
        def path_clear(*args):calls.append('sweep');return clear
        h=SimpleNamespace(height=ceiling,door_z0=.067,door_z1=1.479)
        context=dict(tool_for_candidate=lambda *a:None,occupied=[],np=np,
            p=SimpleNamespace(route_to=lambda *a,**k:None,path_clear=path_clear),
            h=h,flip=True,tilted_targets={},options=dict(fixture14=True))
        exec(compile(ast.Module(body=[node],type_ignores=[]),'actual_route_builder','exec'),context)
        return context['entrance_routes'],calls

    def test_roof_rejected_before_route_or_ik(self):
        function,calls=self.build(ceiling=1.3)
        box=SimpleNamespace(pos=[.165,.3,.99],dims=[.24,.54,.36])
        self.assertEqual(function(box,0.),[])
        self.assertEqual(calls,[])

    def test_entrance_sweep_failure_rejected(self):
        function,calls=self.build(clear=False)
        box=SimpleNamespace(pos=[.165,.3,.99],dims=[.24,.54,.36])
        self.assertEqual(function(box,0.),[])
        self.assertEqual(calls,['sweep'])

    def test_valid_entrance_route_kept(self):
        function,calls=self.build()
        box=SimpleNamespace(pos=[.165,.3,.99],dims=[.24,.54,.36])
        routes=function(box,0.)
        self.assertEqual(len(routes),1)
        self.assertLess(routes[0][0][0],0.)
        self.assertGreater(routes[0][1][0],0.)
        self.assertEqual(calls,['sweep'])


if __name__=='__main__':unittest.main()
