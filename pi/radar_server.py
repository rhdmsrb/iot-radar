"""
IoT Radar - Raspberry Pi base station.

Subscribes to the ESP32-S3 sensor head over MQTT, runs the processing pipeline
(processing.py), publishes tracks and alerts for the web dashboard, and drives
the local hardware: buzzer, LEDs, 16x2 LCD, buttons, DHT11, relay and camera.

Every hardware part is optional: if a library or device is missing, that part
is skipped with a warning, so the server also runs on a laptop for testing.

Run:  python3 radar_server.py            (broker on localhost)
      python3 radar_server.py --broker 192.168.1.50 --no-hw

AI-use note: starter code drafted with an AI assistant (Claude); reviewed and
modified by the team.
"""

import argparse
import json
import os
import threading
import time

import paho.mqtt.client as mqtt

from processing import RadarProcessor


def make_client(client_id):
    """Works with paho-mqtt 2.x (pip) and 1.6 (Debian/Raspberry Pi OS apt package)."""
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    except AttributeError:
        return mqtt.Client(client_id=client_id)

# ---------------- Pi pin map (BCM numbering) ----------------
PIN_BUZZER = 12      # via 200 ohm resistor; PWM so passive and active buzzers both work
PIN_LED_RED = 16     # via 200 ohm
PIN_LED_GREEN = 20   # via 200 ohm
PIN_BTN_ARM = 5      # button to GND (internal pull-up)
PIN_BTN_MODE = 6     # button to GND (internal pull-up)
PIN_DHT11 = 4
PIN_RELAY = 21
# 16x2 LCD with PCF8574 I2C backpack: SDA = GPIO2 (pin 3), SCL = GPIO3 (pin 5),
# VCC = 5V, GND = GND. Contrast = blue trimmer on the backpack. Enable I2C first.
LCD_I2C_ADDRS = (0x27, 0x3F)   # common backpack addresses; check with `i2cdetect -y 1`

SNAPSHOT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web", "snapshots")

T_RAW, T_PRESENCE, T_CMD = "radar/raw", "radar/presence", "radar/cmd"
T_TRACKS, T_ALERT, T_STATUS, T_ENV, T_LOCK = (
    "radar/tracks", "radar/alert", "radar/status", "radar/env", "radar/lock")
T_HEAD_STATUS = "radar/head/status"


# ---------------- hardware (all optional) ----------------
class Hardware:
    def __init__(self, enabled=True):
        self.buzzer = self.led_red = self.led_green = self.relay = None
        self.lcd = self.camera = self.dht = None
        self.btn_arm = self.btn_mode = None
        if not enabled:
            print("[hw] hardware disabled (--no-hw)")
            return
        try:
            from gpiozero import PWMOutputDevice, LED, Button, OutputDevice
            self.buzzer = PWMOutputDevice(PIN_BUZZER, frequency=2000, initial_value=0)
            self.led_red = LED(PIN_LED_RED)
            self.led_green = LED(PIN_LED_GREEN)
            self.relay = OutputDevice(PIN_RELAY, active_high=False, initial_value=False)  # most relay boards are active-low
            self.btn_arm = Button(PIN_BTN_ARM, pull_up=True, bounce_time=0.05)
            self.btn_mode = Button(PIN_BTN_MODE, pull_up=True, bounce_time=0.05)
            print("[hw] GPIO ready")
        except Exception as e:
            print(f"[hw] GPIO unavailable: {e}")
        self.lcd = self._open_lcd()
        try:
            from picamera2 import Picamera2
            self.camera = Picamera2()
            self.camera.configure(self.camera.create_still_configuration(main={"size": (1280, 720)}))
            self.camera.start()
            print("[hw] camera ready")
        except Exception as e:
            print(f"[hw] camera unavailable: {e}")
        try:
            import adafruit_dht, board
            self.dht = adafruit_dht.DHT11(getattr(board, f"D{PIN_DHT11}"))
            print("[hw] DHT11 ready")
        except Exception as e:
            print(f"[hw] DHT11 unavailable: {e}")

    @staticmethod
    def _open_lcd():
        """Open the I2C LCD backpack (needs I2C enabled in raspi-config). None if not found."""
        try:
            from RPLCD.i2c import CharLCD
        except Exception as e:
            print(f"[hw] LCD unavailable: {e}")
            return None
        err = None
        for addr in LCD_I2C_ADDRS:
            try:
                lcd = CharLCD(i2c_expander="PCF8574", address=addr, port=1,
                              cols=16, rows=2, auto_linebreaks=False)
                lcd.clear()
                print(f"[hw] LCD ready (I2C 0x{addr:02X})")
                return lcd
            except Exception as e:
                err = e
        print(f"[hw] LCD unavailable: none at 0x27/0x3F ({err})")
        return None

    def lcd_write(self, line1, line2):
        if not self.lcd:
            return
        try:
            self.lcd.cursor_pos = (0, 0)
            self.lcd.write_string(line1[:16].ljust(16))
            self.lcd.cursor_pos = (1, 0)
            self.lcd.write_string(line2[:16].ljust(16))
        except Exception as e:
            print(f"[hw] LCD write failed: {e}")

    def set_armed_leds(self, armed):
        if self.led_green:
            self.led_green.value = armed

    def alarm(self, seconds=2.0):
        """Beep + red LED + relay for a few seconds, in a background thread."""
        def run():
            if self.led_red: self.led_red.on()
            if self.relay: self.relay.on()
            end = time.time() + seconds
            while time.time() < end:
                if self.buzzer: self.buzzer.value = 0.5
                time.sleep(0.15)
                if self.buzzer: self.buzzer.value = 0
                time.sleep(0.1)
            if self.led_red: self.led_red.off()
            if self.relay: self.relay.off()
        threading.Thread(target=run, daemon=True).start()

    def snapshot(self):
        """Save a JPEG and return its file name, or None."""
        if not self.camera:
            return None
        os.makedirs(SNAPSHOT_DIR, exist_ok=True)
        name = time.strftime("alert_%Y%m%d_%H%M%S.jpg")
        try:
            self.camera.capture_file(os.path.join(SNAPSHOT_DIR, name))
            return name
        except Exception as e:
            print(f"[hw] snapshot failed: {e}")
            return None

    def read_temp(self):
        if not self.dht:
            return None
        try:
            return self.dht.temperature, self.dht.humidity
        except Exception:
            return None   # DHT11 reads fail often; just retry next time


# ---------------- server ----------------
class RadarServer:
    def __init__(self, broker, port, hw_enabled):
        self.proc = RadarProcessor()
        self.hw = Hardware(hw_enabled)
        self.lcd_mode = 0            # 0 = targets, 1 = system, 2 = environment
        self.last_result = None
        self.head_online = False
        self.temp = None
        self.lock_reading = None

        self.client = make_client("radar-server")
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.client.will_set(T_STATUS, json.dumps({"server": False}), retain=True)
        self.client.connect(broker, port, keepalive=30)

        if self.hw.btn_arm:
            self.hw.btn_arm.when_pressed = lambda: self.set_armed(not self.proc.armed)
        if self.hw.btn_mode:
            self.hw.btn_mode.when_pressed = self.cycle_lcd
            self.hw.btn_mode.hold_time = 2
            self.hw.btn_mode.when_held = self.relearn
        self.hw.set_armed_leds(self.proc.armed)

    # ---- MQTT ----
    def on_connect(self, client, userdata, flags, rc, props=None):
        print(f"[mqtt] connected rc={rc}")
        for t in (T_RAW, T_PRESENCE, T_CMD, T_HEAD_STATUS):
            client.subscribe(t)
        self.publish_status()

    def on_message(self, client, userdata, msg):
        try:
            data = json.loads(msg.payload.decode())
        except Exception:
            return  # ignore malformed messages
        if msg.topic == T_RAW:
            self.on_raw(data)
        elif msg.topic == T_PRESENCE:
            self.proc.add_presence(data)
        elif msg.topic == T_CMD:
            self.on_cmd(data)
        elif msg.topic == T_HEAD_STATUS:
            self.head_online = bool(data.get("online"))
            self.publish_status()

    def on_raw(self, data):
        a, d = data.get("a"), data.get("d")
        if a is None or d is None:
            return
        if data.get("lock"):
            # locked on one angle: just pass the live range through
            self.lock_reading = {"a": a, "d": d, "t": time.time()}
            self.client.publish(T_LOCK, json.dumps(self.lock_reading))
            return
        res = self.proc.add_reading(a, d, data.get("sweep", 0))
        if res is None:
            return
        self.last_result = res
        self.client.publish(T_TRACKS, json.dumps({
            "sweep": res.sweep, "learning": res.learning, "scan": res.scan,
            "detections": res.detections, "tracks": res.tracks,
            "armed": self.proc.armed, "t": time.time(),
        }))
        if res.alert:
            self.on_alert(res.alert)
        self.update_lcd()

    def on_alert(self, alert):
        print(f"[alert] {alert}")
        self.hw.alarm()
        snap = self.hw.snapshot()
        alert["snapshot"] = f"/snapshots/{snap}" if snap else None
        self.client.publish(T_ALERT, json.dumps(alert))

    def on_cmd(self, data):
        cmd = data.get("cmd")
        if cmd == "arm":
            self.set_armed(True)
        elif cmd == "disarm":
            self.set_armed(False)
        elif cmd == "relearn":
            self.relearn()
        elif cmd == "fusion":
            self.proc.require_mmwave = bool(data.get("on", True))
            self.publish_status()
        # pause/resume/lock/speed/range are handled by the ESP32 head

    def set_armed(self, armed):
        self.proc.armed = armed
        self.hw.set_armed_leds(armed)
        self.publish_status()
        self.update_lcd()

    def relearn(self):
        self.proc.relearn()
        self.publish_status()
        self.hw.lcd_write("Learning room...", "keep area clear")

    def cycle_lcd(self):
        self.lcd_mode = (self.lcd_mode + 1) % 3
        self.update_lcd()

    def publish_status(self):
        self.client.publish(T_STATUS, json.dumps({
            "server": True, "head_online": self.head_online, "armed": self.proc.armed,
            "learning": self.proc.learning, "fusion": self.proc.require_mmwave,
            "mmwave_seen": self.proc.mmwave_seen, "temp_c": self.temp,
        }), retain=True)

    # ---- LCD ----
    def update_lcd(self):
        res = self.last_result
        if self.lcd_mode == 0:
            if res is None or res.learning:
                self.hw.lcd_write("Learning room...", "keep area clear")
                return
            if res.tracks:
                t = min(res.tracks, key=lambda tr: tr["r"])
                self.hw.lcd_write(f"{len(res.tracks)} TGT {t['r']:.0f}cm",
                                  f"{t['a']:.0f}deg {'ARMED' if self.proc.armed else 'SAFE'}")
            else:
                self.hw.lcd_write("No targets", "ARMED" if self.proc.armed else "SAFE")
        elif self.lcd_mode == 1:
            self.hw.lcd_write(f"Head {'online' if self.head_online else 'OFFLINE'}",
                              f"Fusion {'on' if self.proc.require_mmwave else 'off'}")
        else:
            temp = f"{self.temp[0]:.0f}C {self.temp[1]:.0f}%" if self.temp else "no DHT11"
            self.hw.lcd_write("Environment", temp)

    # ---- background loop: DHT11 every 10 s ----
    def env_loop(self):
        while True:
            reading = self.hw.read_temp()
            if reading and reading[0] is not None:
                self.temp = reading
                self.client.publish(T_ENV, json.dumps({"temp_c": reading[0], "humidity": reading[1]}), retain=True)
            time.sleep(10)

    def run(self):
        threading.Thread(target=self.env_loop, daemon=True).start()
        self.update_lcd()
        self.client.loop_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--no-hw", action="store_true", help="skip GPIO/LCD/camera (laptop testing)")
    args = ap.parse_args()
    RadarServer(args.broker, args.port, not args.no_hw).run()
