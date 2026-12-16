#!/usr/bin/env python3
"""Bounded cmd_vel trial with wheel odometry and UM982 GPS odometry.

Runs alongside an existing zlac_can_bringup.launch.py. Does not launch motors,
change gains, or replace the original run_cmdvel_trial.py.

Uses run_cmdvel_trial.CmdVelTrial for existing motion, safety, odom, hardware
CSV, and provenance logging. Adds /odom/UM982 (nav_msgs/Odometry) and optional
/gps_raw (std_msgs/String) logging for comparison after the trial.
"""
import argparse
import json
import math
import signal
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

import run_cmdvel_trial as base
from cmdvel_trial_core import (controller_processes, resolve_controller_runtime,
                               same_controller_process)


class GpsCmdVelTrial(base.CmdVelTrial):
    """Append GPS observations without changing the existing trial safety path."""
    gps_config = None

    def __init__(self, args, directory):
        super().__init__(args, directory)
        config = type(self).gps_config
        if config is None:
            raise RuntimeError('GPS options were not configured')
        self.gps_options = config
        self.gps_count = 0
        self.gps_valid_count = 0
        self.gps_invalid_count = 0
        self.gps_raw_count = 0
        self.gps_command_phase_count = 0
        self.gps_first_epoch = None
        self.gps_last_epoch = None
        self.gps_last_valid_arrival = None
        self.gps_last_arrival = None
        self.gps_max_arrival_gap_s = 0.0
        self.gps_frame_ids = set()
        self.gps_child_frame_ids = set()
        self.wheel_frame_ids = set()
        self.wheel_child_frame_ids = set()
        self.gps_file = self._csv('gps_odom.csv', [
            't_s', 'epoch_s', 'header_sec', 'header_nanosec',
            'frame_id', 'child_frame_id',
            'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw', 'yaw_rad',
            'linear_x_m_s', 'linear_y_m_s', 'linear_z_m_s',
            'angular_x_rad_s', 'angular_y_rad_s', 'angular_z_rad_s',
            'pose_cov_xx', 'pose_cov_yy', 'pose_cov_yawyaw',
            'twist_cov_vxvx', 'twist_cov_wzwz',
            'pose_covariance_36_json', 'twist_covariance_36_json',
            'finite_xy',
        ])
        # BEST_EFFORT requests match both reliable and best-effort GNSS
        # publishers. Preserve the fresh, finite-XY preflight requirement.
        gps_qos = QoSProfile(
            depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        self.gps_sub = self.create_subscription(
            Odometry, config.gps_topic, self.on_gps, gps_qos)
        self.raw_sub = None
        if config.gps_raw_topic:
            self.raw_file = self._csv(
                'gps_raw.csv', ['t_s', 'epoch_s', 'raw_message'])
            self.raw_sub = self.create_subscription(
                String, config.gps_raw_topic, self.on_gps_raw, gps_qos)

    def on_odom(self, msg):
        # The original on_odom() still writes odom.csv, unchanged.
        super().on_odom(msg)
        self.wheel_frame_ids.add(msg.header.frame_id)
        self.wheel_child_frame_ids.add(msg.child_frame_id)

    def on_gps_raw(self, msg):
        t, epoch = self.clock()
        self.raw_file.writerow([t, epoch, msg.data])
        self.gps_raw_count += 1

    def on_gps(self, msg):
        arrival = time.monotonic()
        t, epoch = self.clock()
        if self.gps_last_arrival is not None:
            self.gps_max_arrival_gap_s = max(
                self.gps_max_arrival_gap_s, arrival - self.gps_last_arrival)
        self.gps_last_arrival = arrival
        self.gps_first_epoch = epoch if self.gps_first_epoch is None else self.gps_first_epoch
        self.gps_last_epoch = epoch
        self.gps_frame_ids.add(msg.header.frame_id)
        self.gps_child_frame_ids.add(msg.child_frame_id)

        pose = msg.pose.pose
        twist = msg.twist.twist
        p = pose.position
        q = pose.orientation
        valid = math.isfinite(p.x) and math.isfinite(p.y)
        if valid:
            self.gps_valid_count += 1
            self.gps_last_valid_arrival = arrival
        else:
            self.gps_invalid_count += 1
        if self.started:
            self.gps_command_phase_count += 1
        # The yaw is the source odometry quaternion's yaw in its own frame.
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        pc = list(msg.pose.covariance)
        tc = list(msg.twist.covariance)
        self.gps_file.writerow([
            t, epoch, msg.header.stamp.sec, msg.header.stamp.nanosec,
            msg.header.frame_id, msg.child_frame_id,
            p.x, p.y, p.z, q.x, q.y, q.z, q.w, yaw,
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
            pc[0], pc[7], pc[35], tc[0], tc[35],
            json.dumps(pc, separators=(',', ':')),
            json.dumps(tc, separators=(',', ':')),
            int(valid),
        ])
        self.gps_count += 1

    def preflight(self):
        """Require current GPS odom before motion, unless explicitly waived."""
        super().preflight()
        topic_types = dict(self.get_topic_names_and_types())
        advertised = topic_types.get(self.gps_options.gps_topic, [])
        expected = 'nav_msgs/msg/Odometry'
        if advertised and expected not in advertised:
            raise RuntimeError(
                f'{self.gps_options.gps_topic} has types {advertised}, '
                f'expected {expected}; GPS log cannot subscribe')

        deadline = time.monotonic() + self.gps_options.gps_wait
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            if (self.gps_valid_count >= 2 and
                    self.gps_last_valid_arrival is not None and
                    now - self.gps_last_valid_arrival <= self.gps_options.gps_timeout):
                break
            rclpy.spin_once(self, timeout_sec=0.05)

        now = time.monotonic()
        fresh = (self.gps_valid_count >= 2 and
                 self.gps_last_valid_arrival is not None and
                 now - self.gps_last_valid_arrival <= self.gps_options.gps_timeout)
        if not fresh:
            message = (
                f'GPS odometry not fresh on {self.gps_options.gps_topic}: '
                f'{self.gps_valid_count} valid samples; '
                f'expected nav_msgs/msg/Odometry. Check topic type and GPS publisher.')
            if not self.gps_options.allow_missing_gps:
                raise RuntimeError(message + ' No motion command was sent.')
            self.get_logger().warn(message + ' Continuing because --allow-missing-gps.')

        # A GNSS preflight wait must not bypass the original /cmd_vel ownership
        # or wheel feedback guard immediately before sending a motion command.
        if self.foreign_cmd_publishers():
            raise RuntimeError('another /cmd_vel publisher appeared during GPS preflight')
        if (self.last_joint_time is None or
                now - self.last_joint_time > self.args.feedback_timeout):
            raise RuntimeError('/joint_states stale after GPS preflight')
        self.get_logger().info(
            f'GPS preflight: topic={self.gps_options.gps_topic}, '
            f'valid={self.gps_valid_count}, fresh={fresh}, '
            f'raw_topic={self.gps_options.gps_raw_topic or "OFF"}')

    def summary(self, status):
        data = super().summary(status)
        gps = {
            'topic': self.gps_options.gps_topic,
            'expected_ros_type': 'nav_msgs/msg/Odometry',
            'optional_raw_topic': self.gps_options.gps_raw_topic or None,
            'required_before_motion': not self.gps_options.allow_missing_gps,
            'gps_odom_file': 'gps_odom.csv',
            'gps_raw_file': 'gps_raw.csv' if self.gps_options.gps_raw_topic else None,
            'received_samples': self.gps_count,
            'finite_xy_samples': self.gps_valid_count,
            'invalid_xy_samples': self.gps_invalid_count,
            'samples_during_motion_command': self.gps_command_phase_count,
            'raw_samples': self.gps_raw_count,
            'first_receive_epoch_s': self.gps_first_epoch,
            'last_receive_epoch_s': self.gps_last_epoch,
            'largest_received_gap_s': self.gps_max_arrival_gap_s,
            'gps_frame_ids': sorted(self.gps_frame_ids),
            'gps_child_frame_ids': sorted(self.gps_child_frame_ids),
            'wheel_odom_frame_ids': sorted(self.wheel_frame_ids),
            'wheel_odom_child_frame_ids': sorted(self.wheel_child_frame_ids),
            'notes': (
                'GPS and wheel odometry are logged separately at message arrival. '
                'epoch_s is recorder wall-clock receive time; header stamp is the '
                'source ROS timestamp. Do not compare GPS and wheel x/y positions '
                'before checking coordinate frames and their origins. The odometry '
                'message alone cannot certify RTK FIX quality; optional /gps_raw '
                'is recorded as supplied by its publisher.'),
        }
        data['gps'] = gps
        data['source_topics'] = data['source_topics'] + [self.gps_options.gps_topic]
        if self.gps_options.gps_raw_topic:
            data['source_topics'].append(self.gps_options.gps_raw_topic)
        data['counts']['gps_odometry_samples'] = self.gps_count
        data['counts']['gps_raw_samples'] = self.gps_raw_count
        return data


def parse_options(argv=None):
    gps_parser = argparse.ArgumentParser(add_help=False)
    gps_parser.add_argument('--gps-topic', default='/odom/UM982',
                            help='GPS-derived nav_msgs/Odometry topic')
    gps_parser.add_argument('--gps-raw-topic', default='/gps_raw',
                            help='Optional std_msgs/String GPS raw topic; "" disables')
    gps_parser.add_argument('--gps-wait', type=float, default=12.0,
                            help='Maximum seconds to wait for initial GPS odometry')
    gps_parser.add_argument('--gps-timeout', type=float, default=2.0,
                            help='Fresh GPS callback age allowed at trial start [s]')
    gps_parser.add_argument('--allow-missing-gps', action='store_true',
                            help='Proceed even when initial GPS data are unavailable')
    options, remainder = gps_parser.parse_known_args(argv)
    if not options.gps_topic.startswith('/'):
        gps_parser.error('--gps-topic must be an absolute ROS topic path')
    for name in ('gps_wait', 'gps_timeout'):
        value = getattr(options, name)
        if not math.isfinite(value) or value <= 0:
            gps_parser.error('--' + name.replace('_', '-') + ' must be positive')
    return options, remainder


def main(argv=None):
    gps_options, rest = parse_options(argv)
    try:
        args = base.arguments(rest)
    except ValueError as exc:
        print(f'Invalid trial: {exc}', file=sys.stderr)
        return 2
    GpsCmdVelTrial.gps_config = gps_options
    directory = base.make_directory(args.output_root, args.linear, args.angular)
    recorder = None
    result = 'failed'
    trial_start_epoch = time.time()
    print(f'[GPS TRIAL] Output: {directory}', flush=True)

    try:
        rclpy.init()

        # Preserve the original trial's best-effort zero-command shutdown.
        def request_stop(signum, _frame):
            raise KeyboardInterrupt(f'signal {signum}')

        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
        recorder = GpsCmdVelTrial(args, directory)
        recorder.run_trial()
        result = 'completed'
    except (KeyboardInterrupt, SystemExit):
        result = 'interrupted'
        if recorder:
            recorder.error_reason = 'operator interruption'
        print('[GPS TRIAL] Interrupted: requesting zero velocity', flush=True)
    except Exception as exc:
        result = 'aborted'
        if recorder:
            recorder.error_reason = str(exc)
        print(f'[GPS TRIAL] ABORT: {exc}', file=sys.stderr, flush=True)
    finally:
        if recorder is not None:
            if rclpy.ok() and recorder.has_sent_motion:
                recorder.started = False
                recorder.send_zero_for(
                    0.3 if result == 'completed' else max(1.0, args.post_stop))
            recorder.close_files()
            if recorder.controller_runtime is not None:
                try:
                    recorder.controller_runtime_after = resolve_controller_runtime(
                        controller_processes(),
                        recorder.controller_runtime.get('installed_urdf'))
                    recorder.controller_process_unchanged = same_controller_process(
                        recorder.controller_runtime,
                        recorder.controller_runtime_after)
                except ValueError as exc:
                    recorder.controller_runtime_after = {'error': str(exc), 'mode': None}
                    recorder.controller_process_unchanged = False
            metadata = recorder.summary(result)
            recorder.destroy_node()
        else:
            metadata = {
                'status': result,
                'error': 'ROS node was not constructed',
                'gps': vars(gps_options),
                'command': vars(args),
            }
        if rclpy.ok():
            rclpy.shutdown()

        if recorder is not None:
            source = recorder.hardware_source
            snapshot = recorder.hardware_baseline
            mode = (recorder.controller_runtime or {}).get('mode')
            process_unchanged = recorder.controller_process_unchanged
            start_epoch = recorder.trial_start_epoch or trial_start_epoch
        else:
            source = None
            snapshot = None
            mode = None
            process_unchanged = None
            start_epoch = trial_start_epoch
        base.copy_hardware_csv(
            source, directory, start_epoch, metadata, snapshot, mode, process_unchanged)
        # Audit only after stopping the experiment and closing CSV writers.
        # The trial's execution status and its data-quality status are separate.
        try:
            from trial_data_quality import check_trial, save_report
            quality = check_trial(directory, metadata)
            save_report(directory, quality)
            metadata['quality_check'] = {
                'status': quality['status'],
                'report_json': 'quality_report.json',
                'checks_csv': 'quality_checks.csv',
                'summary': quality['summary'],
            }
            print(f'[GPS QUALITY] {quality["status"]}: '
                  f'{directory / "quality_report.json"}', flush=True)
            for item in quality['checks']:
                if item['status'] != 'PASS':
                    print(f'[GPS QUALITY] {item["status"]} '
                          f'{item["code"]}: {item["detail"]}', flush=True)
        except Exception as exc:
            metadata['quality_check'] = {'status': 'ERROR', 'reason': str(exc)}
            print(f'[GPS QUALITY] ERROR: {exc}', file=sys.stderr, flush=True)
        with (directory / 'metadata.json').open('w', encoding='utf-8') as fh:
            json.dump(metadata, fh, indent=2, ensure_ascii=False, allow_nan=False)
        print(f'[GPS TRIAL] {result}: {directory}', flush=True)
    return 0 if result == 'completed' else 1


if __name__ == '__main__':
    sys.exit(main())
