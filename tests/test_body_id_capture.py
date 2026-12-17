import csv
import json
from pathlib import Path
import tempfile
import unittest

from tools.body_id_capture import BodyIdCapture, COLUMNS

INFO = ('#INFO,axis=X,imu_sign=1,left_sign=-1,right_sign=1,angle_kp=60,angle_ki=0,'
        'angle_kd=2.26,speed_kp=.31,speed_ki=.2,period_us=5000,uq_limit_v=3,'
        'rate_filter_s=.01,wheel_filter_s=.02,speed_filter_s=.1,'
        'pitch_filter_s=1.75,lean_limit_deg=1,data_period_us=20000')
IDLE = dict(A=0,T=0,F=0,guard=0,set=0,kp=60,ki=0,kd=2.26)


class BodyIdCaptureTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.sent = []
        self.capture = BodyIdCapture(self.sent.append, 'FAKE', self.directory.name, .0425)
        self.capture.configure(IDLE, 10)
        self.capture.on_line(INFO, 10)
        self.capture.on_line('#CFG,accepted,radius_m=0.0425000', 10)

    def start(self):
        self.capture.begin(1,.01,dict(IDLE,A=1,set=.2,kp=60.5),11)
        self.capture.on_line('#BEGIN,sine,1,0.01,4,0.0425',11)

    def test_requires_running_balance_and_preserves_parameters(self):
        with self.assertRaises(ValueError):
            self.capture.begin(1,.01,IDLE,11)
        self.start()
        self.assertEqual(self.sent[-1],'@SIN 1.000000 0.010000\n')
        self.assertNotIn('A',self.sent)
        self.assertNotIn('X',self.sent)
        self.assertEqual(self.capture.meta['settings']['angle_kp'],60.5)
        self.assertEqual(self.capture.meta['settings']['trim_deg'],.2)
        self.capture.stop()
        self.assertEqual(self.sent[-1],'D')

    def test_complete_trial_and_unique_files(self):
        self.start()
        path = self.capture.path
        for i in range(400):
            stamp=(i+1)*20000
            phase=0 if stamp<2000000 else 1 if stamp<6000000 else 2
            fields=[i,stamp,phase]+[0]*14
            self.capture.on_line('#DATA,'+','.join(map(str,fields)),11+stamp/1e6)
        self.capture.on_line('#END,ok,trial complete,400,0',19)
        self.assertFalse(self.capture.active)
        meta=json.loads(path.with_suffix('.json').read_text(encoding='utf-8'))
        self.assertEqual(meta['status'],'ok')
        self.assertEqual(meta['captured_samples'],400)
        self.assertEqual(path.parent.name, 'sine')
        with path.open(encoding='utf-8') as file:
            rows=list(csv.reader(file))
        self.assertEqual(len(rows),401)
        self.assertEqual(len(rows[0]),17)
        self.assertIn('#END,ok',path.with_suffix('.serial.log').read_text(encoding='utf-8'))
        self.capture.begin(1,.01,dict(IDLE,A=1),20)
        self.assertNotEqual(path,self.capture.path)
        self.capture.stop()

    def test_pulse_validates_parameters_and_records_both_voltage_lobes(self):
        with self.assertRaises(ValueError):
            self.capture.begin_pulse(.10, IDLE, 11)
        with self.assertRaises(ValueError):
            self.capture.begin_pulse(.51, dict(IDLE, A=1), 11)
        self.capture.begin_pulse(-.10, dict(IDLE, A=1), 11)
        self.assertEqual(self.sent[-1], '@PUL -0.100000\n')
        with self.assertRaises(ValueError):
            self.capture.on_line('#BEGIN,pulse,0,0.1,0.5,0.0425', 11)
        self.capture.on_line('#BEGIN,pulse,0,-0.1,0.5,0.0425', 11)
        count = 224
        for i in range(count):
            stamp = (i + 1) * 20_000
            phase = 0 if stamp < 2_000_000 else 1 if stamp < 2_500_000 else 2
            pulse = (-.1 if stamp < 2_250_000 else .1) if phase == 1 else 0.
            row = dict.fromkeys(COLUMNS, 0.)
            row.update(sample=i, t_us=stamp, phase=phase, du_requested_v=pulse,
                       du_applied_v=pulse, uq_v=pulse)
            self.capture.on_line('#DATA,' + ','.join(map(str, row.values())), 11 + stamp/1e6)
        self.capture.on_line(f'#END,ok,trial complete,{count},0', 15.5)
        path = self.capture.path
        self.assertEqual(path.parent.name, 'pulse')
        meta = json.loads(path.with_suffix('.json').read_text(encoding='utf-8'))
        self.assertEqual(meta['status'], 'ok')
        self.assertEqual(meta['amplitude_units'], 'V')
        self.assertEqual(meta['injection_port'], 'uq_after_upright')
        self.assertEqual(meta['pulse_width_s'], .25)
        self.assertEqual(meta['phase_samples'], [99, 25, 100])
        with path.open(encoding='utf-8') as file:
            rows = list(csv.DictReader(file))
        self.assertEqual({float(row['du_applied_v']) for row in rows}, {-.1, 0., .1})
        self.assertTrue(all(float(row['vref_m_s']) == 0 for row in rows))

    def test_corruption_fault_timeout_and_disconnect_preserve_partial_data(self):
        for cause in ('fault','timeout','disconnect'):
            self.start()
            path=self.capture.path
            self.capture.on_line('#DATA,0,20000,0,'+','.join(['0']*14),11.02)
            if cause=='fault':
                self.capture.on_line('24,99[E][Wire.cpp] i2cWriteReadNonStop returned Error -1',11.03)
            elif cause=='timeout':
                self.capture.tick(14)
            else:
                def failed(_):
                    raise OSError('disconnected')
                self.capture.send=failed
                self.capture.abort('disconnected')
                self.capture.send=self.sent.append
            self.assertFalse(self.capture.active)
            meta=json.loads(path.with_suffix('.json').read_text(encoding='utf-8'))
            self.assertEqual(meta['status'],'incomplete')
            self.assertEqual(meta['captured_samples'],1)

    def test_heartbeat_and_invalid_samples(self):
        self.start()
        self.capture.tick(11.15)
        self.assertEqual(self.sent[-1],'H')
        with self.assertRaises(ValueError):
            self.capture.on_line('#DATA,0,20000,0,NaN',11.2)
        self.capture.abort('bad row')
        self.assertEqual(self.sent[-1],'D')

    def test_early_footer_does_not_claim_complete(self):
        self.start()
        for i in range(100):
            self.capture.on_line('#DATA,'+','.join(map(str,[i,(i+1)*20000,0]+[0]*14)),11.1)
        self.capture.on_line('#END,ok,trial complete,100,0',11.2)
        self.assertEqual(self.capture.meta['status'],'incomplete')


if __name__ == '__main__':
    unittest.main()
