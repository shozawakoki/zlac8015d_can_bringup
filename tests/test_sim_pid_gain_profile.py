"""Offline check of the experimental simulation-derived PID URDF profile.

Run:
    python3 -m unittest discover -s tests -p 'test_sim_pid_gain_profile.py' -v

This verifies the SOURCE URDF only, not the installed ROS 2 plugin or hardware.
"""
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET


URDF = Path(__file__).resolve().parents[1] / 'urdf' / 'orange_go_2025.urdf'
GAIN = {'kp': 0.88, 'ki': 1.75, 'kd': 0.015}
N = 100.0


class SimPidGainProfileTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = ET.parse(URDF).getroot()
        hardware = root.find('.//ros2_control/hardware')
        if hardware is None:
            raise AssertionError('ros2_control/hardware missing from URDF')
        cls.params = {
            param.attrib['name']: param.text.strip()
            for param in hardware.findall('param')
        }

    def test_independent_wheel_pid(self):
        for name, expected in GAIN.items():
            with self.subTest(name=name):
                self.assertAlmostEqual(float(self.params['pid_' + name]), expected)

    def test_mimo_pid_on_v_and_omega(self):
        for axis in ('v', 'omega'):
            for name, expected in GAIN.items():
                with self.subTest(axis=axis, name=name):
                    self.assertAlmostEqual(
                        float(self.params['mimo_pid_' + name + '_' + axis]), expected)

    def test_filter_tau_corresponds_to_n_100(self):
        tau = float(self.params['pid_derivative_filter_tau_s'])
        self.assertAlmostEqual(tau, 1.0 / N)
        self.assertGreater(tau, 0)

    def test_robot_wheel_geometry_unchanged(self):
        self.assertAlmostEqual(float(self.params['mimo_wheel_radius']), 0.064)
        self.assertAlmostEqual(float(self.params['mimo_wheel_separation']), 0.354)

    def test_default_mode_did_not_change(self):
        self.assertEqual(self.params['control_mode'], 'mimo_ladrc_torque')


if __name__ == '__main__':
    unittest.main()
