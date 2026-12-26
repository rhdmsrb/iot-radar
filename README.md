# IoT Radar

A small radar that sweeps a room, learns what the empty room looks like, and raises an alert when something new shows up in front of it. Final project for EE 250 at USC, Fall 2026, by Danny Ko and Nathan Ngo.

![The sensor sweeping, the radar view, and the alarm LED turning on](docs/demo.gif)

*Clips from our demo: the sensor sweeping, the radar view, and the alarm going off.*

## How it works

An ESP32-S3 turns an HC-SR04 ultrasonic sensor on a servo and reads an LD2410C mmWave presence sensor. It publishes both over MQTT. A Raspberry Pi 4 runs the broker, finds and tracks targets, and drives the alarm hardware. The dashboard is one web page that talks to the broker directly over WebSockets.

```
ESP32-S3 head --MQTT--> Raspberry Pi 4 --MQTT over WebSockets--> browser
 servo + HC-SR04,        broker, tracking, buzzer,                radar view,
 LD2410C                 LEDs, LCD, camera                        controls
```

At the end of each sweep, `pi/processing.py`:

1. runs a median filter across neighboring angles to remove spikes
2. compares each angle with a background learned from the first 4 sweeps, and keeps readings more than 3 standard deviations and at least 20 cm closer
3. groups neighboring angles into one target and drops single-angle blips
4. follows each target between sweeps with a constant-velocity Kalman filter

A target seen in 2 sweeps is confirmed. The dashboard can also require the mmWave sensor to have seen someone in the last 3 seconds, which filters out clutter that only the ultrasonic sensor picks up. If the system is armed and the target passes, that sounds the buzzer, lights the red LED and takes a photo, at most once every 10 seconds.

### Dashboard

![Radar dashboard showing one tracked target](docs/dashboard_mock.png)

*The full dashboard, here running on simulated sensor data.*

## Try it without hardware

`mock_head.py` stands in for the ESP32 and simulates a person walking around a room. You need Python 3 and [Mosquitto](https://mosquitto.org/download/).

```sh
pip install paho-mqtt numpy flask
mosquitto -c pi/mosquitto.conf
```

Then run each of these in its own terminal and open http://localhost:5000:

```sh
python3 pi/radar_server.py --no-hw
python3 pi/web_server.py
python3 pi/mock_head.py
```

The first 4 sweeps are used to learn the room, so targets take a little while to appear.

## Run it on the hardware

### Wiring

| Board | Part | Connection |
| --- | --- | --- |
| ESP32-S3 | SG90 servo | signal GPIO4, 5 V supply |
| ESP32-S3 | HC-SR04 | Trig GPIO5, Echo GPIO6 through a 1k/2k divider, 5 V supply |
| ESP32-S3 | LD2410C mmWave | sensor TX to GPIO17, sensor RX to GPIO18, OUT to GPIO7, 5 V supply |
| Pi 4 | 16x2 LCD with PCF8574 backpack | SDA GPIO2, SCL GPIO3, 5 V |
| Pi 4 | Buzzer, red LED, green LED | GPIO12, 16, 20, each through 200 ohm |
| Pi 4 | Arm and mode buttons | GPIO5, 6 to GND |
| Pi 4 | DHT11 | GPIO4, 3.3 V |
| Pi 4 | Relay (optional) | GPIO21 |
| Pi 4 | Camera | CSI port |

The servo and sensor supply must share a ground with the ESP32. The echo pin needs the divider because the HC-SR04 outputs 5 V.

### Raspberry Pi

```sh
sudo apt install -y mosquitto python3-picamera2 python3-gpiozero python3-numpy python3-flask python3-paho-mqtt
sudo cp pi/mosquitto.conf /etc/mosquitto/conf.d/radar.conf
sudo systemctl restart mosquitto
sudo raspi-config nonint do_i2c 0
python3 -m venv --system-site-packages ~/radar-venv
~/radar-venv/bin/pip install RPLCD smbus2 adafruit-circuitpython-dht
```

Run `pi/radar_server.py` and `pi/web_server.py` with `~/radar-venv/bin/python`, then open `http://<pi-ip>:5000`.

The broker accepts anonymous connections. That is fine on a private network, but don't expose it to the internet.

### ESP32-S3

1. In the Arduino IDE, install the "esp32" boards package and the PubSubClient and ESP32Servo libraries.
2. Open `esp32/radar_head/radar_head.ino` and set `WIFI_SSID`, `WIFI_PASS` and `MQTT_HOST`.
3. To test without the sensors, set `USE_MOCK_ULTRASONIC` and `USE_MOCK_MMWAVE` to `true`. If you don't have an LD2410C, set `HAS_MMWAVE` to `false`.
4. Upload to an ESP32S3 Dev Module and look for `MQTT: connected` at 115200 baud.

## Limitations

- A full sweep takes a few seconds, so someone walking fast can be missed between sweeps.
- The camera is fixed while the sensor turns, so an alert photo may not show the target.

## AI use

We drafted the starter code with an AI assistant (Claude), then reviewed, wired, tested and debugged the system ourselves. Each source file says so in its header.
