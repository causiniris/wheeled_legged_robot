import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location(
    "balance_viewer", Path(__file__).resolve().parents[1] / "tools" / "balance_viewer.py"
)
viewer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(viewer)

ROW = "ms=1000 pitch=2 set=0 rate=3 wl=1 wr=2 u=0.5 lean=0 A=1 T=0 F=0 kp=8.8 ki=0 kd=0.29"
MOTOR_CFG = (
    "MOTOR_CFG mode=voltage current_sense=0 bus_v=12.00 uq_max_v=3.00 "
    "driver_max_v=6.00 poles=7 align_v=2.00 filter_ms=20.0 "
    "motor_kp=0.031 motor_ki=0.043 test_max_v=0.50 test_ref=10.0 "
    "speed_kp=0.31 speed_ki=0.20 lean_deg=1.00"
)
SPLIT_MOTOR_CFG = MOTOR_CFG + " right_motor_kp=0.023 right_motor_ki=0.043"
EDITABLE_MOTOR_CFG = SPLIT_MOTOR_CFG + " motor_pi_edit=1"



class BalanceViewerTest(unittest.TestCase):
    def test_measurement_buttons_record_data_on_the_existing_connection(self):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from tools.body_id_capture import BodyIdCapture
        from tests.test_body_id_capture import INFO

        class FakeSerial:
            def __init__(self):
                self.data = ((EDITABLE_MOTOR_CFG + " body_id=1\n") + ROW.replace("A=1", "A=0") + "\n").encode()
                self.sent = []
            @property
            def in_waiting(self):
                return len(self.data)
            def read(self, size):
                result, self.data = self.data[:size], self.data[size:]
                return result
            def write(self, payload):
                self.sent.append(payload)
                if payload == b"@INFO\n":
                    self.data += (INFO+"\n").encode()
                elif payload.startswith(b"@IDCFG"):
                    self.data += b"#CFG,accepted,radius_m=0.0425000\n"
                elif payload.startswith((b"@SIN", b"@PUL")):
                    sine = payload.startswith(b"@SIN")
                    self.data += (b"#BEGIN,sine,1,0.01,4,0.0425\n" if sine else
                                  b"#BEGIN,pulse,0,-0.1,0.5,0.0425\n")
                    total, active_end = (400, 6000000) if sine else (224, 2500000)
                    for i in range(total):
                        stamp = (i+1)*20000
                        phase = 0 if stamp < 2000000 else 1 if stamp < active_end else 2
                        self.data += ("#DATA,"+",".join(map(str,[i,stamp,phase]+[0]*14))+"\n").encode()
                    self.data += f"#END,ok,trial complete,{total},0\n".encode()
                return len(payload)
            def close(self):
                pass

        connection = FakeSerial()
        with tempfile.TemporaryDirectory() as directory:
            def make_capture(send, port):
                return BodyIdCapture(send, port, directory, .0425)

            def show():
                fig = plt.gcf()
                fig._balance_animation._func(0)
                connection.data += (ROW.replace("A=1", "A=0")+"\n").encode()
                fig._balance_animation._func(0)
                fig._balance_animation._func(0)
                capture = fig._body_id_capture
                self.assertTrue(capture.configured, (connection.sent, capture.info))
                connection.data = (ROW+"\n").encode()
                fig._balance_animation._func(0)
                fig._sine_button._observers.process("clicked", None)
                self.assertEqual(connection.sent[-1],b"@SIN 1.000000 0.010000\n")
                self.assertNotIn(b"A",connection.sent)
                for _ in range(12):
                    fig._balance_animation._func(0)
                self.assertFalse(capture.active)
                meta = json.loads(capture.path.with_suffix('.json').read_text(encoding='utf-8'))
                self.assertEqual(meta['status'],'ok')
                self.assertEqual(meta['captured_samples'],400)
                self.assertEqual(fig._sine_button.label.get_text(),"开始正弦测量")
                fig._pulse_field.set_val("-0.10")
                fig._pulse_button._observers.process("clicked", None)
                self.assertEqual(connection.sent[-1], b"@PUL -0.100000\n")
                self.assertEqual(fig._pulse_button.label.get_text(), "结束双脉冲测量")
                fig._sine_button._observers.process("clicked", None)
                self.assertEqual(connection.sent[-1], b"@PUL -0.100000\n")
                for _ in range(12):
                    fig._balance_animation._func(0)
                self.assertFalse(capture.active)
                pulse = json.loads(capture.path.with_suffix('.json').read_text(encoding='utf-8'))
                self.assertEqual(pulse['status'], 'ok')
                self.assertEqual(pulse['mode'], 'pulse')
                self.assertEqual(pulse['captured_samples'], 224)
                self.assertEqual(fig._pulse_button.label.get_text(), "开始双脉冲测量")
                preview = Path(tempfile.gettempdir())/'codex_balance_measurement_ui.png'
                fig.savefig(preview, dpi=120)
                fig._balance_animation._draw_was_started = True

            with patch("sys.argv",["balance_viewer.py","--port","FAKE"]), \
                 patch("serial.Serial",return_value=connection), \
                 patch.object(viewer,"BodyIdCapture",side_effect=make_capture), \
                 patch("time.monotonic",return_value=100.), \
                 patch("matplotlib.pyplot.show",side_effect=show):
                self.assertEqual(viewer.main(),0)
            self.assertEqual(connection.sent[-1],b"X")
        plt.close("all")

    def test_parse_telemetry(self):
        sample = viewer.parse_sample(ROW)
        self.assertEqual(sample["pitch"], 2)
        self.assertEqual(sample["ki"], 0)
        self.assertIsNone(viewer.parse_sample("FAULT: invalid"))
        self.assertIsNone(viewer.parse_sample(ROW.replace("pitch=2", "pitch=nan")))
        self.assertIsNone(viewer.parse_sample(ROW.replace("A=1", "A=2")))
        self.assertNotIn("guard", sample)
        self.assertEqual(viewer.parse_sample(ROW + " guard=1")["guard"], 1)
        self.assertIsNone(viewer.parse_sample(ROW + " guard=2"))

    def test_motor_protocol(self):
        config = viewer.parse_motor_config(MOTOR_CFG)
        self.assertEqual(config["uq_max_v"], 3.0)
        self.assertEqual(config["poles"], 7)
        self.assertEqual(config["current_sense"], 0)
        self.assertEqual(config["right_motor_kp"], config["motor_kp"])
        self.assertEqual(config["right_motor_ki"], config["motor_ki"])
        split = viewer.parse_motor_config(SPLIT_MOTOR_CFG)
        self.assertEqual((split["motor_kp"], split["motor_ki"]), (0.031, 0.043))
        self.assertEqual((split["right_motor_kp"], split["right_motor_ki"]), (0.023, 0.043))
        self.assertFalse(split["motor_pi_edit"])
        self.assertTrue(viewer.parse_motor_config(EDITABLE_MOTOR_CFG)["motor_pi_edit"])
        self.assertIsNone(viewer.parse_motor_config(MOTOR_CFG + " right_motor_kp=0.023"))
        self.assertIsNone(viewer.parse_motor_config(SPLIT_MOTOR_CFG.replace("right_motor_ki=0.043", "right_motor_ki=nan")))
        self.assertIsNone(viewer.parse_motor_config(MOTOR_CFG.replace("bus_v=12.00", "bus_v=nan")))
        self.assertIsNone(viewer.parse_motor_config("MOTOR_CFG mode=voltage"))
        self.assertIsNone(viewer.parse_motor_config(ROW))
        self.assertEqual(viewer.parse_sample(ROW + " speed_ref=-10 test_u=-0.34")["test_u"], -0.34)
        self.assertNotIn("speed_ref", viewer.parse_sample(ROW))
        self.assertNotIn("test_u", viewer.parse_sample(ROW + " test_u=nan"))

    def test_window_plots_and_sends_stop_on_close(self):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        class FakeSerial:
            def __init__(self):
                self.data = (ROW + "\n").encode()
                self.sent = []
                self.closed = False

            @property
            def in_waiting(self):
                return len(self.data)

            def read(self, size):
                result, self.data = self.data[:size], self.data[size:]
                return result

            def write(self, data):
                self.sent.append(data)
                return len(data)

            def close(self):
                self.closed = True

        connection = FakeSerial()

        def show():
            fig = plt.gcf()
            with patch("time.monotonic", return_value=100.0):
                fig._balance_animation._func(0)
            self.assertEqual(list(fig.axes[0].lines[0].get_ydata()), [2.0])
            self.assertEqual(list(fig.axes[2].lines[0].get_ydata()), [0.5])
            self.assertIn("Kp=8.80 Ki=0.00 Kd=0.29", fig.texts[0].get_text())
            connection.data = (b"FAULT: motor alignment; check phases, magnets, supply and pole pairs.\n"
                               b"MT6701 RIGHT SDA17/SCL16 addr=0x06: I2C_SHORT_READ reg=0x03 received=0\n"
                               b"Cannot start: initialization/sensor fault; check and reset.\n")
            with patch("time.monotonic", return_value=102.0):
                fig._balance_animation._func(0)
            self.assertIn("RIGHT SDA17/SCL16 addr=0x06: I2C_SHORT_READ", fig.texts[0].get_text())
            connection.data = (ROW + "\n").encode()
            with patch("time.monotonic", return_value=103.0):
                fig._balance_animation._func(0)
            self.assertIn("Kp=8.80", fig.texts[0].get_text())
            fig._balance_buttons[4]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"R")
            idle = ROW.replace("A=1", "A=0")
            reply = "Cannot start: hold upright, stop wheels, and wait for fresh IMU readings."
            connection.data = (reply + "\n" + idle + "\n").encode()
            fig._balance_animation._func(0)
            self.assertEqual(fig.texts[1].get_text(), reply)
            connection.data = ("Wheel test: RIGHT 0.5 V for 200 ms.\n" + idle.replace("T=0", "T=2") + "\n").encode()
            fig._balance_animation._func(0)
            self.assertIn("T=2", fig.texts[0].get_text())
            self.assertIn("RIGHT 0.5 V", fig.texts[1].get_text())
            overspeed = "OVERSPEED: A=1 T=0 on_ms=5 wl=31.00 wr=7.00 ul_cmd=1.25 ur_cmd=1.25"
            connection.data = ("STOP: wheel overspeed\n" + overspeed + "\n" + idle + "\n").encode()
            fig._balance_animation._func(0)
            self.assertIn("A=0 T=0 F=0", fig.texts[0].get_text())
            self.assertEqual(fig.texts[1].get_text(), overspeed)
            waiting = "IMU WAIT: accelerometer saturated while disarmed. Hold upright and still."
            connection.data = (waiting + "\n").encode()
            fig._balance_animation._func(0)
            self.assertEqual(fig.texts[1].get_text(), waiting)
            recovered = "IMU RECOVERED: sample ready. Motors disarmed."
            connection.data = (recovered + "\n" + idle + "\n").encode()
            fig._balance_animation._func(0)
            self.assertEqual(fig.texts[1].get_text(), recovered)
            warning = "WARNING: MPU6050 DATA_RANGE: pitch-plane acceleration too low"
            connection.data = (warning + "\n" + ROW + "\n").encode()
            fig._balance_animation._func(0)
            self.assertEqual(fig.texts[1].get_text(), warning)
            self.assertIn("A=1 T=0 F=0", fig.texts[0].get_text())
            connection.data = (SPLIT_MOTOR_CFG + "\n" + idle + "\n").encode()
            fig._balance_animation._func(0)
            self.assertTrue(any("12.00 V configured" in text.get_text() for text in fig.texts))
            self.assertTrue(any("L 0.031/0.043" in text.get_text() and
                                "R 0.023/0.043" in text.get_text() for text in fig.texts))
            buttons = {button.label.get_text(): button for button in fig._balance_buttons}
            buttons["Apply R"]._observers.process("clicked", None)
            self.assertIn("Update firmware", fig.texts[1].get_text())
            connection.data = (EDITABLE_MOTOR_CFG + "\n" + idle + "\n").encode()
            fig._balance_animation._func(0)
            right_kp, right_ki = fig._wheel_pi_fields["R"]
            self.assertEqual((right_kp.text, right_ki.text), ("0.023", "0.043"))
            right_kp.set_val("nan")
            sent = list(connection.sent)
            buttons["Apply R"]._observers.process("clicked", None)
            self.assertEqual(connection.sent, sent)
            right_kp.set_val("0.029")
            right_ki.set_val("0.039")
            buttons["Apply R"]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"@> 0.029 0.039\n")
            updated = EDITABLE_MOTOR_CFG.replace("right_motor_kp=0.023 right_motor_ki=0.043",
                                                 "right_motor_kp=0.029 right_motor_ki=0.039")
            connection.data = (updated + "\n" + idle + "\n").encode()
            fig._balance_animation._func(0)
            self.assertTrue(any("R 0.029/0.039" in text.get_text() for text in fig.texts))
            buttons["TRIM +"]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"+")
            buttons["TRIM -"]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"-")
            buttons["MOTOR M"]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"M")
            buttons["R SPEED -"]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"n")
            frame = idle.replace("T=0", "T=2").replace("set=0", "set=0.10") + " speed_ref=-10 test_u=-0.50"
            connection.data = (frame + "\n").encode()
            fig._balance_animation._func(0)
            self.assertIn(-0.5, fig.axes[2].lines[-1].get_ydata())
            self.assertIn(-10.0, fig.axes[3].lines[-1].get_ydata())
            self.assertTrue(any("at limit" in text.get_text() for text in fig.texts))
            self.assertIn("Trim +0.10 deg", fig.texts[0].get_text())
            buttons["TRIM +"]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"n")
            buttons["Apply R"]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"n")
            fig._balance_animation._draw_was_started = True

        with patch("sys.argv", ["balance_viewer.py", "--port", "COM10"]), \
             patch("serial.Serial", return_value=connection), patch("matplotlib.pyplot.show", side_effect=show):
            self.assertEqual(viewer.main(), 0)
        self.assertEqual(connection.sent[-1], b"X")
        self.assertTrue(connection.closed)
        plt.close("all")

    def test_auto_button_requires_guard_and_stop_cancels(self):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        class FakeSerial:
            def __init__(self):
                self.data = b""
                self.sent = []
            @property
            def in_waiting(self):
                return len(self.data)
            def read(self, size):
                result, self.data = self.data[:size], self.data[size:]
                return result
            def write(self, data):
                self.sent.append(data)
                return len(data)
            def close(self):
                pass
            def frame(self, ms, guard):
                self.data = (ROW.replace("ms=1000", f"ms={ms}").replace("pitch=2", "pitch=0")
                             .replace("set=0", "set=0").replace("rate=3", "rate=0")
                             .replace("wl=1", "wl=0").replace("wr=2", "wr=0")
                             .replace("A=1", "A=0") + f" guard={guard}\n").encode()

        connection = FakeSerial()
        def show():
            fig = plt.gcf()
            connection.frame(1000, 0)
            fig._balance_animation._func(0)
            next(button for button in fig._balance_buttons if button.label.get_text() == "AUTO PID")._observers.process("clicked", None)
            self.assertEqual(connection.sent, [b"H"])
            connection.frame(1050, 1)
            fig._balance_animation._func(0)
            connection.frame(1100, 1)
            fig._balance_animation._func(0)
            self.assertIn(b"A", connection.sent)
            fig._balance_buttons[1]._observers.process("clicked", None)
            self.assertEqual(connection.sent[-1], b"X")
            fig._balance_animation._draw_was_started = True

        with patch("sys.argv", ["balance_viewer.py", "--port", "COM7"]), \
             patch("serial.Serial", return_value=connection), patch("matplotlib.pyplot.show", side_effect=show):
            self.assertEqual(viewer.main(), 0)
        plt.close("all")


if __name__ == "__main__":
    unittest.main()
