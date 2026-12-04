import unittest
from create_destinations import document


class DestinationConfigTests(unittest.TestCase):
    def test_explicit_map_metres_and_radians(self):
        value=document('a'*64,[1.,0.,.2],[2.,0.,-.3])
        self.assertEqual(value['frame_id'],'map');self.assertEqual(value['units'],'m')
        self.assertEqual(value['locations']['B'],[2.,0.,-.3])

    def test_invalid_or_duplicate_points_are_rejected(self):
        for a,b in (([0.,0.,0.],[0.,0.,1.]),([float('nan'),0.,0.],[1.,0.,0.])):
            with self.assertRaises(ValueError):document('a'*64,a,b)


if __name__=='__main__':unittest.main()
