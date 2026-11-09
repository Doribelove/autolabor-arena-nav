#!/usr/bin/env python3
"""Behavioral geometry tests: recovery, repeated-room ambiguity and no geometry."""
import math
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from global_pose_search import GlobalPoseSearch, rotation


def room():
    lines = [((0,0),(12,0)), ((12,0),(12,8)), ((12,8),(0,8)), ((0,8),(0,0)),
             ((3,1),(3,4)), ((3,4),(5,4)), ((8,3),(10,7)), ((8,1),(10,1))]
    walls = []
    for a, b in lines:
        a, b = np.asarray(a), np.asarray(b)
        n = int(np.linalg.norm(a-b)/.3)+1
        xy = np.linspace(a,b,n)
        for z in np.arange(-1,2.51,.3):
            walls.append(np.column_stack((xy, np.full(n,z))))
    # Height must be observable: vertical walls alone do not constrain vertical
    # sliding in point-to-plane registration.
    xx, yy = np.meshgrid(np.arange(0,12.01,.4), np.arange(0,8.01,.4))
    walls.append(np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size,-1.))))
    return np.concatenate(walls)+np.array([20.,-15.,0.])


class GlobalPoseSearchTest(unittest.TestCase):
    def test_global_pose_recovers_unknown_xy_yaw_and_height(self):
        prior = room(); expected = np.array([25.,-11.,.15]); yaw = .61
        source = (prior-expected)@rotation(yaw)
        source += np.random.default_rng(4).normal(0,.012,source.shape)
        r = GlobalPoseSearch(prior, angular_step_deg=10, candidates=12).search(source)
        b = r['best']; self.assertTrue(b['accepted'], str(b))
        self.assertLess(np.linalg.norm(b['transform'][:3,3]-expected), .12)
        self.assertLess(abs(math.atan2(b['transform'][1,0], b['transform'][0,0])-yaw), .02)

    def test_identical_distant_rooms_are_not_forced_into_one_pose(self):
        one = room(); prior = np.concatenate([one, one+[30.,0.,0.]])
        source = (one-[25.,-11.,0.])@rotation(.61)
        r = GlobalPoseSearch(prior, angular_step_deg=10, candidates=12).search(source)
        self.assertGreater(r['best']['overlap'], .85)
        self.assertFalse(r['best']['accepted'])
        self.assertLess(r['best']['margin'], .05)

    def test_empty_or_unstructured_input_does_not_produce_pose(self):
        search = GlobalPoseSearch(room(), candidates=4)
        for source in [np.zeros((0,3)), np.random.default_rng(21).uniform(-8,8,(500,3))]:
            with self.assertRaises(ValueError): search.search(source)


if __name__ == '__main__': unittest.main()
