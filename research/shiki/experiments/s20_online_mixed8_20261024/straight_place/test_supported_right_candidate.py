import unittest
from types import SimpleNamespace
from straight_place.supported_right_candidate import propose,support_audit


class RightSupportTests(unittest.TestCase):
    def supports(self):
        return [dict(id='Base_11',dims=[.53,.33,.21],pos=[.155,.15,.78]),
                dict(id='Base_12',dims=[.53,.34,.21],pos=[.155,.565,.78])]

    def test_centered_depth_and_neighbor_clearance(self):
        dims=[.2412544,.54003349,.36704]
        previous=[SimpleNamespace(pos=[.429,.74051412,.973],dims=[.242,.559,.387])]
        supports=self.supports();pos=propose(dims,supports,previous)
        self.assertAlmostEqual(pos[0]+dims[0]/2,.42)
        self.assertGreaterEqual(previous[0].pos[1]-pos[1]-dims[1],.03-1e-10)
        self.assertGreater(pos[0]-.155,.14)
        self.assertGreater(support_audit(pos,dims,supports)['projected_support_fraction'],.84)

    def test_no_room_and_unequal_supports_rejected(self):
        dims=[.2412544,.54003349,.36704]
        with self.assertRaises(ValueError):propose(dims,self.supports(),[SimpleNamespace(pos=[.4,.60,.99])])
        supports=self.supports();supports[1]['pos'][2]+=.02
        with self.assertRaises(ValueError):propose(dims,supports,[SimpleNamespace(pos=[.4,.7405,.99])])


if __name__=='__main__':unittest.main()
