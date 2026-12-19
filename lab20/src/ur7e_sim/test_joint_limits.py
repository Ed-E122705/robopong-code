import json
import unittest
import numpy as np
from joint_limits import validate_limits, reference_peaks, retime_plan
from sim import ROOT, Demo


class JointSpeedTests(unittest.TestCase):
    def test_invalid_caps(self):
        for limits in ([1]*5, [0]*6, [-1]*6, [np.nan]*6, [np.pi+.01]*6):
            with self.assertRaises(ValueError):
                validate_limits(limits)

    def test_retiming_preserves_path_and_gripper_latency(self):
        plan=json.loads((ROOT/'plans/default.json').read_text())
        original=json.dumps(plan,sort_keys=True)
        limits=np.full(6,np.pi/2)
        slow=retime_plan(plan,limits)
        self.assertEqual(json.dumps(plan,sort_keys=True),original)
        self.assertEqual(slow['home'],plan['home'])
        self.assertEqual(slow['end'],plan['end'])
        self.assertEqual(slow['release_delay'],plan['release_delay'])
        self.assertGreater(slow['duration'],plan['duration'])
        self.assertTrue(np.all(reference_peaks(slow['home'],slow['end'],slow['duration']) <= limits))
        self.assertNotIn('settled_in_bin',slow)

    def test_monitor_does_not_artificially_clip_physics(self):
        plan=json.loads((ROOT/'plans/default.json').read_text())
        kwargs={k:plan[k] for k in ('home','end','duration','release_time','release_delay','jaw_speed','bucket')}
        normal=Demo(True,record=False,**kwargs)
        limited=Demo(True,record=False,max_joint_speeds=np.full(6,.1),**kwargs)
        for _ in range(1500):
            normal.step();limited.step()
        self.assertTrue(limited.limit_exceeded)
        self.assertFalse(normal.limit_exceeded)
        np.testing.assert_array_equal(normal.data.qpos,limited.data.qpos)
        np.testing.assert_array_equal(normal.data.qvel,limited.data.qvel)


if __name__=='__main__':
    unittest.main()
