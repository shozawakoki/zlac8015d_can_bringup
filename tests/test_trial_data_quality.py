"""Offline CSV quality audit tests (no ROS 2 / motor needed).

Run: python3 -m unittest discover -s tests -p 'test_trial_data_quality.py' -v
"""
import csv
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from trial_data_quality import check_trial, save_report


class QualityTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)
        self.metadata = {
            'status': 'completed',
            'mode_expected': 'velocity',
            'command': {
                'moving_command_start_t_s': 1.0,
                'duration_s': 5.0,
                'linear_m_s': 0.5,
                'angular_rad_s': 0.0,
            },
            'gps': {'optional_raw_topic': None},
        }
        self.make_files()

    def tearDown(self):
        self.tmp.cleanup()

    def write_csv(self, name, header, rows):
        with (self.folder / name).open('w', encoding='utf8', newline='') as fh:
            writer = csv.writer(fh)
            writer.writerow(header)
            writer.writerows(rows)

    def make_files(self, frozen=False, spin=False, frozen_yaw=False,
                   gga_frozen=False):
        v, w = (0.0, 1.0) if spin else (0.5, 0.0)
        self.metadata['command']['linear_m_s'] = v
        self.metadata['command']['angular_rad_s'] = w
        times = [1.0 + i / 10 for i in range(51)]
        self.write_csv(
            'commands.csv',
            ['t_s', 'epoch_s', 'linear_x_m_s', 'angular_z_rad_s'],
            [(t, 1700000000+t, v, w) for t in times])
        self.write_csv(
            'joint_states.csv',
            ['t_s', 'epoch_s', 'left_rad_s', 'right_rad_s'],
            [(t, 1700000000+t,
              -2.7 if spin else 7.8, 2.7 if spin else 7.8) for t in times])
        self.write_csv(
            'odom.csv', ['t_s', 'epoch_s', 'x_m', 'y_m'],
            [(t, 1700000000+t, 0.0 if spin else 0.5*(t-1), 0)
             for t in times])
        self.write_csv(
            'gps_odom.csv',
            ['t_s', 'epoch_s', 'x_m', 'y_m', 'yaw_rad', 'finite_xy',
             'header_sec', 'header_nanosec'],
            [(t, 1700000000+t, 0.0 if (frozen or spin) else 0.49*(t-1),
              0.0, 0.0 if frozen_yaw else (t-1 if spin else 0.0),
              1, 1700000000+math.floor(t), round((t%1)*1e9))
             for t in times])
        self.metadata['gps']['optional_raw_topic'] = '/gps_raw'
        self.write_csv(
            'gps_raw.csv', ['t_s', 'epoch_s', 'raw_message'],
            [(t, 1700000000+t,
              'HDT:$GNHDT,178.0,T,GGA:$GNGGA,000000.00,'
              f'{3542.1111 if (gga_frozen or spin) else 3542.1111+(t-1)*0.0003:.7f},N,'
              '13931.123456,E,4,25,0.80,60.0,M')
             for t in times])

    def test_healthy_straight_passes_and_writes_reports(self):
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'PASS')
        save_report(self.folder, report)
        self.assertTrue((self.folder / 'quality_report.json').is_file())
        self.assertTrue((self.folder / 'quality_checks.csv').is_file())

    def test_frozen_gps_position_during_straight_is_fail(self):
        self.make_files(frozen=True, gga_frozen=True)
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'FAIL')
        self.assertTrue(any(
            x['code'] == 'gps_frozen_while_driving' and x['status'] == 'FAIL'
            for x in report['checks']))

    def test_frozen_raw_gga_detected_when_gps_odom_moves(self):
        self.make_files(gga_frozen=True)
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'FAIL')
        self.assertTrue(any(
            x['code'] == 'gga_frozen_while_driving'
            for x in report['checks']))

    def test_turn_does_not_require_gps_xy_change(self):
        self.make_files(spin=True)
        self.assertEqual(check_trial(self.folder, self.metadata)['status'], 'PASS')

    def test_stale_heading_on_turn_is_warn_not_fail(self):
        self.make_files(spin=True, frozen_yaw=True)
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'WARN')
        self.assertTrue(any(
            x['code'] == 'gps_heading_during_turn'
            for x in report['checks']))

    def test_missing_gps_csv_fails(self):
        (self.folder / 'gps_odom.csv').unlink()
        self.assertEqual(check_trial(self.folder, self.metadata)['status'], 'FAIL')

    def test_invalid_csv_timestamp_fails(self):
        with (self.folder / 'gps_odom.csv').open('a') as fh:
            fh.write('bad,1700000009,4,0,0,1,1,1\n')
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'FAIL')
        self.assertTrue(any(
            x['code'] == 'file:gps_odom.csv' and x['status'] == 'FAIL'
            for x in report['checks']))

    def test_missing_hardware_csv_warns_for_ladrc(self):
        self.metadata['mode_expected'] = 'mimo_ladrc_no_breakaway_actual_current'
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'WARN')
        self.assertTrue(any(
            x['code'] == 'hardware_csv'
            for x in report['checks']))

    def test_frozen_gps_header_stamps_warn(self):
        path = self.folder / 'gps_odom.csv'
        with path.open() as fh:
            rows = list(csv.DictReader(fh))
        for row in rows:
            row['header_sec'] = '1'
            row['header_nanosec'] = '0'
        keys = list(rows[0])
        self.write_csv('gps_odom.csv', keys,
                       [[row[k] for k in keys] for row in rows])
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'WARN')
        self.assertTrue(any(
            x['code'] == 'gps_source_timestamp'
            for x in report['checks']))

    def test_optional_raw_csv_header_only_is_warning(self):
        self.write_csv('gps_raw.csv',
                       ['t_s', 'epoch_s', 'raw_message'], [])
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'WARN')
        self.assertTrue(any(
            x['code'] == 'file:gps_raw.csv' and x['status'] == 'WARN'
            for x in report['checks']))

    def test_hardware_clock_backward_is_fail(self):
        self.metadata['mode_expected'] = 'mimo_pid_no_breakaway'
        self.metadata['hardware_csv'] = {'copied': True}
        columns = ['time_s', 'cmd_current_left_A', 'cmd_current_right_A',
                   'actual_current_left_A', 'actual_current_right_A']
        self.write_csv('hardware_trial_200hz.csv', columns, [
            (10.0, 0.2, 0.2, 0.1, 0.1),
            (9.0, 0.3, 0.3, 0.1, 0.1),
        ])
        report = check_trial(self.folder, self.metadata)
        self.assertEqual(report['status'], 'FAIL')
        self.assertTrue(any(
            x['code'] == 'file:hardware_trial_200hz.csv'
            for x in report['checks']))


if __name__ == '__main__':
    unittest.main()
