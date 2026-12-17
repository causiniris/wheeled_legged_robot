"""Record task 9 sine and double-pulse trials on the balance viewer connection."""
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time

COLUMNS = ('sample,t_us,phase,vref_m_s,du_requested_v,v_m_s,theta_deg,q_rad_s,'
           'q_control_rad_s,w_l_rad_s,w_r_rad_s,w_mean_rad_s,u_controller_v,'
           'du_applied_v,uq_v,speed_lean_deg,limited').split(',')
ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = 'body_id_v2'


class BodyIdCapture:
    def __init__(self, send, port, folder=None, radius_m=None):
        self.send = send
        self.port = port
        self.folder = Path(folder) if folder else ROOT/'analysis/task09_body_id/data'
        if radius_m is None:
            config = json.loads((ROOT/'analysis/task09_body_id/settings.json').read_text(encoding='utf-8-sig'))
            radius_m = float(config['radius_m'])
        if not .015 <= radius_m <= .12:
            raise ValueError('Wheel radius must be 0.015..0.12 m')
        self.radius_m = radius_m
        self.info = None
        self.configured = False
        self.active = False
        self.started = False
        self.last_config_request = -float('inf')
        self.last_heartbeat = 0.
        self.last_data = 0.
        self.deadline = 0.
        self.file = self.log = self.writer = None
        self.meta = None
        self.path = None
        self.count = 0
        self.last_sequence = self.last_t_us = -1
        self.message = '先 START A 站稳，再开始测量'

    def configure(self, sample, now):
        if self.active or sample['A'] or sample['T'] or sample['F'] or sample.get('guard'):
            return
        if (self.info is not None and self.configured) or now-self.last_config_request < 2:
            return
        self.send('@INFO\n')
        self.send(f'@IDCFG {self.radius_m:.8g}\n')
        self.last_config_request = now

    def begin(self, hz, amplitude, sample, now):
        hz, amplitude = round(hz, 6), round(amplitude, 6)
        if not .20 <= hz <= 3 or not .001 <= amplitude <= .08:
            raise ValueError('频率范围 0.20–3 Hz，幅值范围 0.001–0.08 m/s')
        self._begin('sine', hz, amplitude, 4/hz, 'm/s', 'speed_reference',
                    f'@SIN {hz:.6f} {amplitude:.6f}\n', sample, now)

    def begin_pulse(self, amplitude, sample, now):
        amplitude = round(amplitude, 6)
        if not .05 <= abs(amplitude) <= .50:
            raise ValueError('双脉冲幅值绝对值范围 0.05–0.50 V')
        self._begin('pulse', 0., amplitude, .5, 'V', 'uq_after_upright',
                    f'@PUL {amplitude:.6f}\n', sample, now)

    def _begin(self, mode, hz, amplitude, duration, units, injection_port, command, sample, now):
        if self.active:
            raise ValueError('作业 9 测量正在进行')
        if (not sample or not sample['A'] or sample['T'] or sample['F'] or sample.get('guard')):
            raise ValueError('先用 START A 站稳，再开始测量')
        if self.info is None or not self.configured:
            raise ValueError('作业9配置未就绪，请停机后等待参数回读，确认已更新 balance_car_new')
        settings = dict(self.info, radius_m=self.radius_m, trim_deg=sample['set'],
                        angle_kp=sample['kp'], angle_ki=sample['ki'], angle_kd=sample['kd'])
        folder = self.folder/mode
        folder.mkdir(parents=True, exist_ok=True)
        label = f'{hz:g}Hz' if mode == 'sine' else f'{amplitude:+g}V'
        name = f'{mode}_{label}_{datetime.now():%Y%m%d_%H%M%S_%f}.csv'
        self.path = folder/name
        self.meta = dict(protocol=PROTOCOL, architecture='voltage_balance', firmware='balance_car_new',
                         mode=mode, status='incomplete', port=self.port, prepare_s=2., recovery_s=2.,
                         requested_hz=hz, requested_amplitude=amplitude, amplitude_units=units,
                         requested_active_s=duration, injection_port=injection_port, settings=settings,
                         captured_samples=0, phase_samples=[0, 0, 0], limited_samples=0,
                         serial_log=self.path.with_suffix('.serial.log').name)
        if mode == 'pulse':
            self.meta['pulse_width_s'] = duration / 2
        self.count = 0
        self.last_sequence = self.last_t_us = -1
        try:
            self.file = self.path.open('x', newline='', encoding='utf-8')
            self.log = self.path.with_suffix('.serial.log').open('x', encoding='utf-8', buffering=1)
            self.writer = csv.writer(self.file)
            self.writer.writerow(COLUMNS)
            self._metadata()
            self.active = True
            self.started = False
            self.last_heartbeat = self.last_data = now
            self.deadline = now+duration+9
            self.send(command)
            self.message = '等待固件开始测量'
        except Exception:
            self.abort('采集启动或文件创建失败')
            raise

    def _metadata(self):
        self.meta['captured_samples'] = self.count
        self.path.with_suffix('.json').write_text(json.dumps(self.meta, ensure_ascii=False,
                                                           indent=2, allow_nan=False), encoding='utf-8')

    def _finish(self, reason):
        self.active = False
        self.started = False
        self.meta['reason'] = reason
        try:
            if self.file:
                self.file.close()
            if self.log:
                self.log.close()
        finally:
            self.file = self.log = self.writer = None
            self._metadata()
        self.message = f'{"完成" if self.meta["status"] == "ok" else "中止"} {self.count}条，{self.path.name}'
        print(f'{self.message}\n{self.path}', flush=True)

    def abort(self, reason):
        was_active = self.active
        self.active = False
        try:
            if was_active:
                self.send('D')
        except OSError:
            pass
        finally:
            if self.meta is not None and (self.file is not None or self.log is not None):
                self.meta['status'] = 'incomplete'
                self._finish(reason)
            else:
                self.message = reason

    def stop(self):
        self.abort('operator ended measurement')

    def tick(self, now):
        if not self.active:
            return
        if now > self.deadline or now-self.last_data > 2:
            self.abort('采集数据超时，已请求结束测量')
            return
        if now-self.last_heartbeat >= .12:
            self.send('H')
            self.last_heartbeat = now

    def on_line(self, line, now):
        if self.log and line:
            self.log.write(line+'\n')
        if 'Ready but disarmed' in line:
            self.info = None
            self.configured = False
        if line.startswith('V1_06_TwoWheel_Balance_Car_new'):
            if self.active:
                self.abort('固件在采集期间复位')
            self.info = None
            self.configured = False
        if line.startswith('#INFO,'):
            fields = dict(item.split('=', 1) for item in line.split(',')[1:])
            keys = ('imu_sign', 'left_sign', 'right_sign', 'angle_kp', 'angle_ki', 'angle_kd',
                    'speed_kp', 'speed_ki', 'period_us', 'uq_limit_v', 'rate_filter_s',
                    'wheel_filter_s', 'speed_filter_s', 'pitch_filter_s', 'lean_limit_deg', 'data_period_us')
            info = {key: float(fields[key]) for key in keys}
            if not all(math.isfinite(value) for value in info.values()):
                raise ValueError('固件参数包含无效数值')
            info['imu_axis'] = fields['axis']
            self.info = info
            return True
        if line.startswith('#CFG,accepted,radius_m='):
            radius = float(line.split('=', 1)[1])
            self.configured = math.isclose(radius, self.radius_m, abs_tol=1e-6)
            return True
        if not self.active:
            return line.startswith(('#DATA,', '#BEGIN,', '#END,'))
        lowered = line.lower()
        if ('fault:' in lowered or line.startswith('#ERR,')
                or ('i2c' in lowered and any(word in lowered for word in ('error', 'failed', 'short_read')))):
            self.abort(line)
            return True
        if line.startswith('#BEGIN,'):
            _, mode, *fields = line.split(',')
            hz, amplitude, duration, radius = map(float, fields)
            if (self.started or mode != self.meta['mode']
                    or not math.isclose(hz, self.meta['requested_hz'], abs_tol=1e-6)
                    or not math.isclose(amplitude, self.meta['requested_amplitude'], abs_tol=1e-6)
                    or not math.isclose(duration, self.meta['requested_active_s'], abs_tol=2e-5)
                    or not math.isclose(radius, self.radius_m, abs_tol=1e-6)):
                raise ValueError('固件返回的测量参数不匹配')
            self.meta.update(hz=hz, amplitude=amplitude, active_s=duration)
            self.started = True
            self.last_data = now
            self._metadata()
            if mode == 'sine':
                self.message = f'正弦测量中 {hz:g} Hz，峰值 {amplitude:g} m/s'
            else:
                self.message = f'双脉冲测量中，首脉冲 {amplitude:+g} V'
            return True
        if line.startswith('#DATA,'):
            if not self.started:
                raise ValueError('收到数据但缺少实验起始标记')
            fields = line.split(',')[1:]
            if len(fields) != len(COLUMNS):
                raise ValueError('采样列数异常')
            values = [float(item) for item in fields]
            if not all(math.isfinite(value) for value in values):
                raise ValueError('采样包含无效数值')
            seq, stamp, phase = values[:3]
            if (seq != int(seq) or stamp != int(stamp) or seq <= self.last_sequence
                    or stamp <= self.last_t_us or phase not in (0, 1, 2) or values[-1] not in (0, 1)):
                raise ValueError('采样序号或时间戳异常')
            self.last_sequence, self.last_t_us = seq, stamp
            self.writer.writerow(fields)
            self.count += 1
            self.meta['phase_samples'][int(phase)] += 1
            self.meta['limited_samples'] += int(values[-1])
            if self.count % 25 == 0:
                self.file.flush()
            self.last_data = now
            names = ('准备', '正弦' if self.meta['mode'] == 'sine' else '双脉冲', '恢复')
            self.message = f'{names[int(phase)]} {stamp/1e6:.1f}s，已采 {self.count}条'
            return True
        if '#END,' in line:
            _, status, reason, total, dropped = line[line.index('#END,'):].split(',')
            total, dropped = int(total), int(dropped)
            complete = (self.started and status == 'ok' and self.count >= 100
                        and 0 <= dropped <= .02*total and self.count == total-dropped
                        and self.last_sequence < total
                        and all(self.meta['phase_samples'])
                        and self.last_t_us >= (3.9+self.meta['active_s'])*1e6)
            self.meta.update(status='ok' if complete else 'incomplete',
                             firmware_samples=total, dropped_by_firmware=dropped)
            self._finish(reason if complete else f'{reason}; received={self.count}, total={total}, dropped={dropped}')
            return True
        return False
