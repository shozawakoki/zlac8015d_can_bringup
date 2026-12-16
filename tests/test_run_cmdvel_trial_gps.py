"""Offline checks; no ROS 2 or motor access is required.

python3 -m unittest discover -s tests -p 'test_run_cmdvel_trial_gps.py' -v
"""
import csv
import importlib.util
import sys
import tempfile
import types
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'run_cmdvel_trial_gps.py'


class FakeBaseTrial:
    def __init__(self, args, directory):
        self.args, self.directory = args, directory
        self.files = []
        self.started = False
        self.last_joint_time = __import__('time').monotonic()
        self.controller_runtime = None
        self.error_reason = None

    def _csv(self, filename, columns):
        file = (self.directory / filename).open('w', newline='')
        self.files.append(file)
        writer = csv.writer(file)
        writer.writerow(columns)
        return writer

    def clock(self):
        return 1.25, 1700000001.25

    def create_subscription(self, typ, name, cb, qos):
        return name, cb, qos

    def on_odom(self, msg):
        pass

    def preflight(self):
        pass

    def get_topic_names_and_types(self):
        return [('/odom/UM982', ['nav_msgs/msg/Odometry'])]

    def foreign_cmd_publishers(self):
        return []

    def get_logger(self):
        return NS(info=lambda *a: None, warn=lambda *a: None)

    def summary(self, status):
        return {'counts': {}, 'source_topics': ['/cmd_vel', '/joint_states', '/odom']}


class GpsTrialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fake_rclpy = types.ModuleType('rclpy')
        cls.fake_rclpy.ok = lambda: True
        cls.fake_rclpy.spin_once = lambda *args, **kwargs: None
        fake_qos = types.ModuleType('rclpy.qos')
        fake_qos.QoSProfile = lambda **kw: NS(**kw)
        fake_qos.ReliabilityPolicy = NS(BEST_EFFORT='best_effort')
        fake_qos.DurabilityPolicy = NS(VOLATILE='volatile')
        fake_nav = types.ModuleType('nav_msgs')
        fake_nav_msg = types.ModuleType('nav_msgs.msg')
        fake_nav_msg.Odometry = type('Odometry', (), {})
        fake_std = types.ModuleType('std_msgs')
        fake_std_msg = types.ModuleType('std_msgs.msg')
        fake_std_msg.String = type('String', (), {})
        base = types.ModuleType('run_cmdvel_trial')
        base.CmdVelTrial = FakeBaseTrial
        core = types.ModuleType('cmdvel_trial_core')
        core.controller_processes = lambda: []
        core.resolve_controller_runtime = lambda *args: {}
        core.same_controller_process = lambda *args: True
        cls.patches = patch.dict(sys.modules, {
            'rclpy': cls.fake_rclpy, 'rclpy.qos': fake_qos, 'nav_msgs': fake_nav,
            'nav_msgs.msg': fake_nav_msg, 'std_msgs': fake_std,
            'std_msgs.msg': fake_std_msg,
            'run_cmdvel_trial': base, 'cmdvel_trial_core': core,
        })
        cls.patches.start()
        spec = importlib.util.spec_from_file_location('gps_recorder_for_test', SCRIPT)
        cls.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.module)

    @classmethod
    def tearDownClass(cls):
        cls.patches.stop()

    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        config, remainder = self.module.parse_options([
            '--gps-topic', '/odom/UM982', '--gps-wait', '0.01',
            '--linear', '0.2', '--angular', '0', '--duration', '2', '--arm'])
        self.assertIn('--linear', remainder)
        self.module.GpsCmdVelTrial.gps_config = config
        self.trial = self.module.GpsCmdVelTrial(
            NS(feedback_timeout=0.5), Path(self.folder.name))

    def tearDown(self):
        for fh in self.trial.files:
            fh.close()
        self.folder.cleanup()

    @staticmethod
    def gps_message():
        return NS(
            header=NS(stamp=NS(sec=10, nanosec=500), frame_id='gps_map'),
            child_frame_id='gps_base',
            pose=NS(pose=NS(
                position=NS(x=12.0, y=13.0, z=2.0),
                orientation=NS(x=0., y=0., z=0., w=1.0)),
                covariance=[0.0]*36),
            twist=NS(twist=NS(
                linear=NS(x=1.0, y=0., z=0.),
                angular=NS(x=0., y=0., z=0.1)),
                covariance=[0.0]*36))

    def test_logs_gps_with_frame_and_clock_and_covariance(self):
        self.trial.started = True
        self.trial.on_gps(self.gps_message())
        for fh in self.trial.files:
            fh.flush()
        with (Path(self.folder.name)/'gps_odom.csv').open() as f:
            data = list(csv.DictReader(f))
        self.assertEqual(len(data), 1)
        self.assertEqual(data[0]['frame_id'], 'gps_map')
        self.assertEqual(data[0]['child_frame_id'], 'gps_base')
        self.assertEqual(data[0]['header_sec'], '10')
        self.assertEqual(float(data[0]['x_m']), 12.0)
        self.assertEqual(data[0]['finite_xy'], '1')
        self.assertEqual(len(__import__('json').loads(data[0]['pose_covariance_36_json'])), 36)
        self.assertEqual(self.trial.gps_count, 1)
        self.assertEqual(self.trial.gps_command_phase_count, 1)

    def test_optional_raw_gps_messages_logged(self):
        self.trial.on_gps_raw(NS(data='GGA:$GNGGA,000000.00,3600.00,N,...'))
        for fh in self.trial.files:
            fh.flush()
        with (Path(self.folder.name)/'gps_raw.csv').open() as f:
            data = list(csv.DictReader(f))
        self.assertEqual(len(data), 1)
        self.assertIn('GNGGA', data[0]['raw_message'])

    def test_gps_qos_accepts_best_effort_publishers(self):
        qos = self.trial.gps_sub[2]
        self.assertEqual(qos.reliability, 'best_effort')
        self.assertEqual(qos.durability, 'volatile')
        self.assertEqual(qos.depth, 50)

    def test_missing_gps_blocks_motion_before_start(self):
        with self.assertRaisesRegex(RuntimeError, 'No motion command was sent'):
            self.trial.preflight()

    def test_missing_gps_can_be_explicitly_waived(self):
        self.trial.gps_options.allow_missing_gps = True
        self.trial.preflight()
        self.assertEqual(self.trial.gps_count, 0)

    def test_gps_metadata_does_not_claim_common_frame(self):
        self.trial.on_gps(self.gps_message())
        summary = self.trial.summary('completed')
        self.assertEqual(summary['gps']['gps_frame_ids'], ['gps_map'])
        self.assertIn('before checking coordinate frames', summary['gps']['notes'])
        self.assertIn('/odom/UM982', summary['source_topics'])


if __name__ == '__main__':
    unittest.main()
