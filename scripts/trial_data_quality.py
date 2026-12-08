#!/usr/bin/env python3
"""Post-trial CSV integrity and GPS plausibility audit (ROS-independent).

Usage: python3 trial_data_quality.py /path/to/trial_directory

Checks data fitness, not motor safety, GNSS absolute accuracy or RTK truth.
"""
import argparse
import csv
import datetime as dt
import json
import math
import re
from pathlib import Path

SEVERITY = {'PASS': 0, 'WARN': 1, 'FAIL': 2}
REQUIRED = {
    'commands.csv': ('t_s', 'epoch_s', 'linear_x_m_s', 'angular_z_rad_s'),
    'joint_states.csv': ('t_s', 'epoch_s', 'left_rad_s', 'right_rad_s'),
    'odom.csv': ('t_s', 'epoch_s', 'x_m', 'y_m'),
    'gps_odom.csv': ('t_s', 'epoch_s', 'x_m', 'y_m', 'finite_xy',
                     'header_sec', 'header_nanosec'),
}
NUMERIC = {
    'commands.csv': ('t_s', 'epoch_s', 'linear_x_m_s', 'angular_z_rad_s'),
    'joint_states.csv': ('t_s', 'epoch_s', 'left_rad_s', 'right_rad_s'),
    'odom.csv': ('t_s', 'epoch_s', 'x_m', 'y_m'),
    'gps_odom.csv': ('t_s', 'epoch_s', 'header_sec', 'header_nanosec'),
}


def finite_number(value):
    try:
        number = float(value)
    except (ValueError, TypeError):
        return None
    return number if math.isfinite(number) else None


def segment(rows, start, end):
    return [row for row in rows if start <= float(row['t_s']) <= end]


def xy_distance(rows):
    if len(rows) < 2:
        return 0.0
    a, b = rows[0], rows[-1]
    return math.hypot(float(b['x_m']) - float(a['x_m']),
                      float(b['y_m']) - float(a['y_m']))


def xy_path_length(rows):
    return sum(math.hypot(float(b['x_m']) - float(a['x_m']),
                          float(b['y_m']) - float(a['y_m']))
               for a, b in zip(rows, rows[1:]))


def max_gap(rows, start=None, end=None):
    ts = [float(row['t_s']) for row in rows]
    if start is not None:
        ts = [start] + ts + [end]
    return max((b - a for a, b in zip(ts, ts[1:])), default=0.0)


class Report:
    def __init__(self):
        self.checks = []
        self.stats = {}

    def add(self, code, status, detail):
        self.checks.append({'code': code, 'status': status, 'detail': detail})

    def export(self):
        level = max((SEVERITY[c['status']] for c in self.checks), default=1)
        return {
            'version': 1,
            'generated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
            'status': next(k for k, v in SEVERITY.items() if v == level),
            'summary': {k: sum(c['status'] == k for c in self.checks)
                        for k in SEVERITY},
            'checks': self.checks,
            'stats': self.stats,
            'limitations': (
                'GPS and wheel odometry may have different coordinate origins; '
                'this audit does not certify RTK FIX, GPS accuracy or motor safety. '
                'Hardware CSV uses a separate time origin. GPS XY need not move '
                'during in-place rotation.'),
        }


def read_csv_checked(folder, filename, required, numeric, report, empty_is_warn=False):
    path = folder / filename
    if not path.is_file():
        report.add('file:' + filename, 'FAIL', '必須CSVが存在しません')
        return []
    try:
        with path.open('r', encoding='utf-8-sig', newline='') as fh:
            reader = csv.DictReader(fh)
            fields = reader.fieldnames or []
            missing = sorted(set(required) - set(fields))
            if missing:
                report.add('file:' + filename, 'FAIL',
                           '必須列がありません: ' + ', '.join(missing))
                return []
            rows = []
            errors = 0
            backwards = 0
            previous = None
            for row in reader:
                if None in row or any(row.get(x) is None for x in fields):
                    errors += 1
                    continue
                if any(finite_number(row.get(x)) is None for x in numeric):
                    errors += 1
                    continue
                time_col = 't_s' if 't_s' in fields else ('time_s' if 'time_s' in fields else None)
                if time_col:
                    now = float(row[time_col])
                    if previous is not None and now + 1e-7 < previous:
                        backwards += 1
                    previous = now
                rows.append(row)
    except (OSError, UnicodeError, csv.Error) as exc:
        report.add('file:' + filename, 'FAIL', f'CSV読込エラー: {exc}')
        return []
    report.stats[filename + '_rows'] = len(rows)
    if errors or backwards:
        report.add('file:' + filename, 'FAIL',
                   f'{len(rows)}行; 不正数値/欠損/列数異常={errors}, 時刻逆行={backwards}')
    elif not rows:
        report.add('file:' + filename, 'WARN' if empty_is_warn else 'FAIL',
                   'データ行がありません')
    else:
        report.add('file:' + filename, 'PASS',
                   f'{len(rows)}行、CSV構造と時刻順序は正常')
    return rows


def gga_values(rows):
    """Extract coordinate and quality fields from NMEA GGA raw strings."""
    result = []
    for row in rows:
        found = re.search(
            r'\$[A-Z]{2}GGA,([^\r\n]*?)(?:\*[0-9A-Fa-f]{2}|$|\s)',
            row.get('raw_message', ''))
        if not found:
            continue
        fields = found.group(1).split(',')
        if len(fields) < 7:
            continue
        coords = tuple(fields[i] for i in (1, 2, 3, 4))
        result.append((float(row['t_s']), coords, fields[5]))
    return result


def check_trial(folder, metadata=None):
    """Audit a trial without changing controller state or recorded source CSVs."""
    folder = Path(folder)
    if metadata is None:
        try:
            metadata = json.loads(
                (folder / 'metadata.json').read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError):
            metadata = {}
    report = Report()
    tables = {
        filename: read_csv_checked(
            folder, filename, required, NUMERIC[filename], report)
        for filename, required in REQUIRED.items()
    }
    commands = tables['commands.csv']
    wheels = tables['odom.csv']
    gps = tables['gps_odom.csv']
    joints = tables['joint_states.csv']

    command = metadata.get('command') or {}
    start = finite_number(command.get('moving_command_start_t_s'))
    duration = finite_number(command.get('duration_s'))
    target_v = finite_number(command.get('linear_m_s'))
    target_w = finite_number(command.get('angular_rad_s'))
    if (start is None or duration is None or duration <= 0 or
            target_v is None or target_w is None):
        report.add('trial_window', 'FAIL',
                   'metadata.jsonの走行開始時刻・時間・目標速度が不明')
    else:
        end = start + duration
        report.stats.update({
            'motion_start_t_s': start, 'motion_end_t_s': end,
            'command_linear_m_s': target_v,
            'command_angular_rad_s': target_w,
        })
        motion_cmd = segment(commands, start - .05, end + .05)
        report.add('command_during_motion',
                   'PASS' if len(motion_cmd) >= 3 else 'FAIL',
                   f'走行区間の指令記録 {len(motion_cmd)}件')

        gps_m = [
            row for row in segment(gps, start, end)
            if finite_number(row.get('x_m')) is not None and
               finite_number(row.get('y_m')) is not None and
               finite_number(row.get('finite_xy')) == 1
        ]
        wheel_m = segment(wheels, start, end)
        joint_m = segment(joints, start, end)
        report.stats['gps_during_motion'] = len(gps_m)
        report.stats['wheel_odom_during_motion'] = len(wheel_m)
        if len(gps_m) < 2:
            report.add('gps_motion_coverage', 'FAIL',
                       f'走行中の有効GPS位置が{len(gps_m)}件しかありません')
        elif len(gps_m) < 5:
            report.add('gps_motion_coverage', 'WARN',
                       f'走行中の有効GPS位置が{len(gps_m)}件のみです')
        else:
            gap = max_gap(gps_m, start, end)
            report.stats['gps_max_motion_gap_s'] = round(gap, 4)
            report.add('gps_motion_coverage',
                       'WARN' if gap > 2.0 else 'PASS',
                       f'有効GPS {len(gps_m)}件、最大空白 {gap:.2f}秒')

        if len(joint_m) < 5 or len(wheel_m) < 5:
            report.add('wheel_motion_coverage', 'FAIL',
                       f'走行中のjoint_states={len(joint_m)}、odom={len(wheel_m)}件')
        else:
            report.add('wheel_motion_coverage', 'PASS',
                       f'走行中のjoint_states={len(joint_m)}、odom={len(wheel_m)}件')
        if len(wheel_m) >= 2:
            wheel_path = xy_path_length(wheel_m)
            report.stats['wheel_motion_path_m'] = round(wheel_path, 4)
            if abs(target_v) >= 0.15 and wheel_path < 0.10:
                report.add('wheel_no_motion', 'WARN',
                           f'並進指令{target_v:.2f} m/sに対してホイール軌跡長'
                           f'{wheel_path:.3f} m。停車または位置更新停止を要確認')
        else:
            wheel_path = 0.0
        if len(gps_m) >= 2:
            gps_path = xy_path_length(gps_m)
            gps_disp = xy_distance(gps_m)
            report.stats['gps_motion_path_m'] = round(gps_path, 4)
            report.stats['gps_motion_displacement_m'] = round(gps_disp, 4)
            straight = abs(target_v) >= 0.15 and abs(target_w) <= 0.2
            if straight and wheel_path >= 0.50:
                if gps_path < 0.05:
                    report.add('gps_frozen_while_driving', 'FAIL',
                               f'直進中ホイール軌跡長{wheel_path:.2f} mに対し、'
                               f'GPS位置変化総量{gps_path:.3f} m。GPS更新停止の疑い')
                elif gps_path < wheel_path * 0.30:
                    report.add('gps_frozen_while_driving', 'WARN',
                               f'直進中ホイール{wheel_path:.2f} m、'
                               f'GPS変化{gps_path:.2f} m。要確認')
                else:
                    report.add('gps_frozen_while_driving', 'PASS',
                               f'直進中のGPS位置更新あり（{gps_path:.2f} m）')
            else:
                report.add('gps_frozen_while_driving', 'PASS',
                           '旋回または並進移動不足につきGPS XYの移動必須判定なし')

    if gps:
        invalid = [
            row for row in gps
            if finite_number(row.get('x_m')) is None or
               finite_number(row.get('y_m')) is None or
               finite_number(row.get('finite_xy')) != 1
        ]
        report.add('gps_finite_xy', 'WARN' if invalid else 'PASS',
                   f'GPS位置値が無効な行数={len(invalid)}/{len(gps)}')
        stamps = [
            float(row['header_sec']) + float(row['header_nanosec']) * 1e-9
            for row in gps
        ]
        backwards = sum(
            b < a - 1e-6 for a, b in zip(stamps, stamps[1:]))
        unique_stamps = len(set(stamps))
        if len(gps) >= 3 and (unique_stamps <= 1 or backwards):
            report.add('gps_source_timestamp', 'WARN',
                       f'GPSヘッダ時刻の異常：固有数={unique_stamps}、逆行={backwards}')
        else:
            report.add('gps_source_timestamp', 'PASS',
                       f'GPSヘッダ時刻の固有数={unique_stamps}、逆行={backwards}')
        if (start is not None and duration is not None and duration > 0 and
                target_w is not None and target_v is not None and
                abs(target_w) >= 0.3 and abs(target_v) <= 0.1):
            yaw = [
                finite_number(row.get('yaw_rad'))
                for row in segment(gps, start, start + duration)
            ]
            yaw = [x for x in yaw if x is not None]
            if len(yaw) >= 5:
                spread = max(yaw) - min(yaw)
                report.stats['gps_yaw_span_rad'] = round(spread, 4)
                if spread < 0.02:
                    report.add('gps_heading_during_turn', 'WARN',
                               '超信地旋回中のGPS姿勢角がほぼ一定です。'
                               'GPS方位が更新される仕様か確認してください')

    raw_declared = bool(
        (metadata.get('gps') or {}).get('optional_raw_topic'))
    raw_path = folder / 'gps_raw.csv'
    if raw_path.is_file():
        raw = read_csv_checked(
            folder, 'gps_raw.csv',
            ('t_s', 'epoch_s', 'raw_message'),
            ('t_s', 'epoch_s'), report, empty_is_warn=True)
        if raw:
            gga = gga_values(raw)
            report.stats['gga_messages'] = len(gga)
            if gga:
                fixes = [x[2] for x in gga]
                report.stats['gga_fix4_count'] = fixes.count('4')
                report.stats['gga_fix5_count'] = fixes.count('5')
                if fixes.count('0') > len(fixes) // 2:
                    report.add('gga_fix_quality', 'WARN',
                               f'GGA品質0（無効）が{fixes.count("0")}/{len(fixes)}件')
                else:
                    report.add('gga_fix_quality', 'PASS',
                               f'GGA: FIX=4が{fixes.count("4")}件、'
                               f'FLOAT=5が{fixes.count("5")}件。'
                               'FIXは座標更新の証明ではありません')
                if ('wheel_motion_path_m' in report.stats and
                        abs(target_v or 0) >= 0.15 and
                        abs(target_w or 0) <= .2 and
                        report.stats['wheel_motion_path_m'] >= .50):
                    gga_m = [x for x in gga if start <= x[0] <= end]
                    if len(gga_m) >= 5 and len(set(x[1] for x in gga_m)) <= 1:
                        report.add('gga_frozen_while_driving', 'FAIL',
                                   f'直進中のGGA緯度経度が{len(gga_m)}件すべて同一です')
            else:
                report.add('gga_parsing', 'WARN',
                           'GPS生データに解析可能なGGA文がありません')
    elif raw_declared:
        report.add('file:gps_raw.csv', 'WARN',
                   '設定されたGPS生データCSVがありません')

    mode = metadata.get('mode_expected')
    if mode and mode != 'velocity':
        info = metadata.get('hardware_csv') or {}
        if not info.get('copied') or not (folder / 'hardware_trial_200hz.csv').is_file():
            report.add('hardware_csv', 'WARN',
                       '制御内部CSVがありません: ' +
                       str(info.get('reason', '不明')))
        else:
            hard = read_csv_checked(
                folder, 'hardware_trial_200hz.csv',
                ('time_s', 'cmd_current_left_A', 'cmd_current_right_A',
                 'actual_current_left_A', 'actual_current_right_A'),
                ('time_s', 'cmd_current_left_A', 'cmd_current_right_A',
                 'actual_current_left_A', 'actual_current_right_A'),
                report)
            report.stats['hardware_trial_rows'] = len(hard)

    if metadata.get('controller_process_unchanged') is False:
        report.add('controller_process', 'WARN',
                   '計測中に制御プロセスが変更されました')
    if metadata.get('status') != 'completed':
        report.add('trial_status', 'WARN',
                   f'試験プログラムの状態={metadata.get("status", "不明")}')
    return report.export()


def save_report(folder, result):
    folder = Path(folder)
    (folder / 'quality_report.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
        encoding='utf-8')
    with (folder / 'quality_checks.csv').open(
            'w', encoding='utf-8', newline='') as fh:
        writer = csv.DictWriter(
            fh, fieldnames=('code', 'status', 'detail'))
        writer.writeheader()
        writer.writerows(result['checks'])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'directory', help='Trial directory containing metadata.json')
    args = parser.parse_args(argv)
    folder = Path(args.directory).expanduser()
    if not folder.is_dir():
        parser.error('trial directory does not exist: ' + str(folder))
    result = check_trial(folder)
    save_report(folder, result)
    print(f'[QUALITY] {result["status"]}: {folder}')
    for check in result['checks']:
        if check['status'] != 'PASS':
            print(f'  {check["status"]} {check["code"]}: {check["detail"]}')
    return 0 if result['status'] == 'PASS' else (
        1 if result['status'] == 'WARN' else 2)


if __name__ == '__main__':
    raise SystemExit(main())
