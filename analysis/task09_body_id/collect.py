"""Capture body_id_v2 trials using the balance_car_new voltage controller."""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import serial

PROTOCOL = 'body_id_v2'
COLUMNS = ('sample,t_us,phase,vref_m_s,du_requested_v,v_m_s,theta_deg,q_rad_s,'
           'q_control_rad_s,w_l_rad_s,w_r_rad_s,w_mean_rad_s,u_controller_v,'
           'du_applied_v,uq_v,speed_lean_deg,limited').split(',')


def connection(port):
    link = serial.Serial(port=None, baudrate=460800, timeout=.04, write_timeout=.3)
    link.dtr = False
    link.rts = False
    link.port = port
    link.open()
    return link


def send(link, command):
    link.write((command + '\n').encode('ascii'))


def read_trial_end(line, meta):
    marker = line.find('#END,')
    if marker < 0:
        return False
    _, status, reason, samples, dropped = line[marker:].split(',', 4)
    meta.update(status=status, reason=reason, firmware_samples=int(samples),
                dropped_by_firmware=int(dropped))
    return True


def check_device_error(line):
    lowered = line.lower()
    if ('i2c' in lowered and
            ('returned error' in lowered or 'i2c_error' in lowered
             or 'i2c_short_read' in lowered or 'i2c_write_failed' in lowered)):
        raise RuntimeError('检测到传感器I2C读取失败，' + line)


def read_sample(line):
    check_device_error(line)
    if line.startswith(('#READY,', '#ERR,', 'FAULT:')):
        raise RuntimeError('固件中断实验，' + line)
    fields = line.split(',')
    if not fields or not fields[0].isdigit():
        return None
    try:
        valid = len(fields) == len(COLUMNS) and all(math.isfinite(float(value)) for value in fields)
    except ValueError:
        valid = False
    if not valid:
        raise RuntimeError('采样行损坏，' + line)
    return fields


class Lines:
    """Retain partial UART lines across read timeouts."""
    def __init__(self, link):
        self.link = link
        self.pending = bytearray()
        self.bytes_received = 0

    def read(self):
        if b'\n' not in self.pending:
            raw = self.link.read(min(self.link.in_waiting or 1, 4096))
            self.pending.extend(raw)
            self.bytes_received += len(raw)
        if len(self.pending) > 16384:
            raise RuntimeError('UART line overflow. Check firmware and baud rate.')
        if b'\n' not in self.pending:
            return ''
        raw, _, self.pending = self.pending.partition(b'\n')
        return raw.decode('ascii', errors='replace').strip()


def wait_for(lines, prefix, seconds, probe=None):
    started = time.monotonic()
    deadline = started + seconds
    next_probe = 0.
    next_report = started + 5.
    initial_bytes = lines.bytes_received
    while time.monotonic() < deadline:
        if probe and time.monotonic() >= next_probe:
            send(lines.link, probe)
            next_probe = time.monotonic() + .8
        line = lines.read()
        if line.startswith(prefix):
            return line
        check_device_error(line)
        if line.startswith(('#ERR,', 'FAULT:', '#END,')):
            raise RuntimeError(line)
        if line:
            print(line, flush=True)
        if probe and time.monotonic() >= next_report:
            elapsed = int(time.monotonic() - started)
            received = lines.bytes_received - initial_bytes
            print(f'等待固件就绪，已等待 {elapsed} 秒，收到 {received} 字节。', flush=True)
            next_report = time.monotonic() + 5.
    received = lines.bytes_received - initial_bytes
    if received == 0:
        raise RuntimeError(f'等待 {prefix} 超时，期间没有收到串口数据。'
                           '请确认串口、主电源与初始化状态，并在新版 body_id 下重试。')
    raise RuntimeError(f'等待 {prefix} 超时，期间收到 {received} 字节。请检查上面的启动日志。')


def device_settings(line):
    fields = dict(part.split('=', 1) for part in line.split(',')[1:])
    required = ('imu_sign', 'left_sign', 'right_sign', 'angle_kp', 'angle_ki',
                'angle_kd', 'speed_kp', 'speed_ki', 'period_us', 'uq_limit_v',
                'rate_filter_s', 'wheel_filter_s', 'speed_filter_s',
                'pitch_filter_s', 'lean_limit_deg')
    result = {key: float(fields[key]) for key in required}
    if not all(math.isfinite(value) for value in result.values()):
        raise RuntimeError('Non-finite firmware settings')
    result['imu_axis'] = fields['axis']
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='ESP32 port, e.g. COM7')
    parser.add_argument('mode', choices=['zero', 'sine', 'pulse'])
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('settings.json'))
    parser.add_argument('--hz', type=float)
    parser.add_argument('--amp', type=float, help='sine in m/s; pulse in V')
    parser.add_argument('--recalibrate', action='store_true')
    args = parser.parse_args()
    if args.mode == 'sine':
        if args.hz is None or not .20 <= args.hz <= 3 or args.amp is None or not .001 <= args.amp <= .08:
            parser.error('sine requires --hz 0.20..3 and --amp 0.001..0.08 m/s')
        command, duration, units = f'@SIN {args.hz:.6f} {args.amp:.6f}', 4 / args.hz, 'm/s'
    elif args.mode == 'pulse':
        if args.amp is None or not .05 <= abs(args.amp) <= .50:
            parser.error('pulse requires 0.05 <= abs(--amp) <= 0.50 V')
        command, duration, units = f'@PUL {args.amp:.6f}', .5, 'V'
    else:
        command, duration, units = '@ZERO', 3., 'none'
    cfg = json.loads(args.config.read_text(encoding='utf-8-sig'))
    radius, trim = float(cfg['radius_m']), float(cfg['trim_deg'])
    if not .015 <= radius <= .12 or not -3 <= trim <= 3:
        parser.error('radius_m must be 0.015..0.12 m and trim_deg must be -3..3 deg')
    out, meta_path = args.out, args.out.with_suffix('.json')
    log_path = out.with_suffix('.serial.log')
    if out.suffix.lower() != '.csv':
        parser.error('--out 必须为 .csv 文件路径')
    if any(path.exists() for path in (out, meta_path, log_path)):
        parser.error(f'输出文件已存在，请使用新文件名，例如 {out.stem}_02.csv')
    out.parent.mkdir(parents=True, exist_ok=True)
    meta = dict(protocol=PROTOCOL, architecture='voltage_balance', mode=args.mode,
                requested_hz=args.hz, requested_amplitude=args.amp, amplitude_units=units,
                prepare_s=2., recovery_s=2., status='incomplete', port=args.port,
                injection_port='speed_reference' if args.mode == 'sine' else 'uq_after_upright')
    print(f'正在连接 {args.port}，波特率 460800……', flush=True)
    link = connection(args.port)
    count = 0
    capture_started = False
    serial_lines = []
    try:
        lines = Lines(link)
        print('串口已打开，等待小车初始化完成，最长35秒。', flush=True)
        try:
            wait_for(lines, '#READY,' + PROTOCOL, 35, '?')
        except RuntimeError as error:
            if not str(error).startswith('#ERR,IMU calibration incomplete'):
                raise
            print('固件报告姿态标定未完成，需要扶正后重新标定。', flush=True)
            args.recalibrate = True
        if args.recalibrate:
            input('扶正车身并保持静止，按 Enter 重新标定。')
            send(link, 'C')
            wait_for(lines, '#READY,' + PROTOCOL, 10)
        print('固件已就绪，正在读取实际参数。', flush=True)
        send(link, '@INFO')
        info = wait_for(lines, '#INFO,', 3)
        settings = device_settings(info)
        settings.update(radius_m=radius, trim_deg=trim)
        meta.update(settings=settings, firmware_info=info)
        print(f"实际固件参数 angle={settings['angle_kp']:g}/{settings['angle_ki']:g}/{settings['angle_kd']:g}, "
              f"axis={settings['imu_axis']}, signs={settings['left_sign']:g}/{settings['right_sign']:g}", flush=True)
        send(link, f'@CFG {radius:.8g} {trim:.8g}')
        wait_for(lines, '#CFG,accepted', 3)
        input('小车接地、扶正静止，准备接住结束后的小车，按 Enter 启动。Ctrl+C 停止。')
        send(link, 'H')
        send(link, command)
        begin = wait_for(lines, '#BEGIN,', 3).split(',')
        if begin[1] != args.mode or not math.isclose(float(begin[5]), radius, abs_tol=1e-6):
            raise RuntimeError('Firmware trial mode or radius mismatch')
        meta.update(hz=float(begin[2]), amplitude=float(begin[3]), active_s=float(begin[4]))
        capture_started = True
        serial_lines.append(','.join(begin))
        print(f'实验已启动，预计 {4 + duration:g} 秒后关闭电机，请准备接住车身。', flush=True)
        deadline, next_heartbeat = time.monotonic() + 4 + duration + 5, 0.
        with out.open('x', newline='', encoding='utf-8') as file:
            writer = csv.writer(file)
            writer.writerow(COLUMNS)
            while time.monotonic() < deadline:
                if time.monotonic() >= next_heartbeat:
                    send(link, 'H')
                    next_heartbeat = time.monotonic() + .12
                line = lines.read()
                if not line:
                    continue
                serial_lines.append(line)
                check_device_error(line)
                if read_trial_end(line, meta):
                    break
                fields = read_sample(line)
                if fields is not None:
                    writer.writerow(fields)
                    count += 1
        if meta['status'] != 'ok':
            raise RuntimeError(f'实验中止，{meta.get("reason", "serial timeout")}')
        if count < 100:
            raise RuntimeError('Insufficient serial samples')
        print(f'已保存 {out}，共 {count} 条样本。')
    except BaseException as error:
        meta.update(status='incomplete' if meta['status'] == 'ok' else meta['status'],
                    capture_error=f'{type(error).__name__} {error}')
        raise
    finally:
        meta['captured_samples'] = count
        try:
            send(link, 'X')
        except (serial.SerialException, OSError):
            pass
        try:
            if capture_started and meta.get('capture_error'):
                deadline = time.monotonic() + .6
                while time.monotonic() < deadline:
                    line = lines.read()
                    if not line:
                        continue
                    serial_lines.append(line)
                    try:
                        read_trial_end(line, meta)
                    except (ValueError, TypeError):
                        pass
                    if any(marker in line for marker in ('#END,', 'FAULT:', 'MT6701 ', 'IMU DETAIL:')):
                        print(line, flush=True)
        except (KeyboardInterrupt, serial.SerialException, OSError):
            pass
        finally:
            link.close()
            if meta.get('capture_error') and meta['status'] == 'ok':
                meta['status'] = 'incomplete'
            if out.exists():
                meta['serial_log'] = log_path.name
                log_path.write_text('\n'.join(serial_lines) + '\n', encoding='utf-8')
                meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False, allow_nan=False), encoding='utf-8')
                if meta.get('capture_error'):
                    print(f'已保留原始数据和串口日志 {log_path}', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n采集已中止。', flush=True)
        raise SystemExit(130)
    except (RuntimeError, OSError, ValueError, KeyError, serial.SerialException) as error:
        print(f'采集失败，{error}', flush=True)
        raise SystemExit(1)
