"""
Software stand-in for the ESP32-S3 sensor head (same MQTT messages).

Use it to develop the Pi server and dashboard on any laptop before the
ESP32 or the sensors are ready:
    python3 mock_head.py --broker localhost

It simulates the same room as the firmware's mock mode: walls, a person walking
a figure-eight for 25 s then leaving for 15 s, sensor noise and spikes.

AI-use note: starter code drafted with an AI assistant (Claude).
"""

import argparse
import json
import math
import random
import time


def person_present(t):
    return int(t) % 40 < 25


def person_pos(t):
    return 120 * math.sin(t * 0.35), 170 + 60 * math.sin(t * 0.7)


def ray_walls(dx, dy):
    best = 1e9
    if dx < -1e-6: best = min(best, -200 / dx)
    if dx > 1e-6: best = min(best, 220 / dx)
    if dy > 1e-6: best = min(best, 320 / dy)
    return best


def ray_circle(dx, dy, cx, cy, r):
    b = dx * cx + dy * cy
    c = cx * cx + cy * cy - r * r
    disc = b * b - c
    if disc < 0 or b < 0:
        return 1e9
    return b - math.sqrt(disc)


def mock_distance(angle, t):
    a = math.radians(angle)
    dx, dy = math.cos(a), math.sin(a)
    d = ray_walls(dx, dy)
    if person_present(t):
        px, py = person_pos(t)
        d = min(d, ray_circle(dx, dy, px, py, 20))
    if d > 400:
        return -1
    d += random.uniform(-2, 2)
    if random.random() < 0.04:
        return random.choice([2.0, 399.0])
    return round(d, 1)


def mock_presence(t):
    if person_present(t):
        px, py = person_pos(t)
        dist = int(math.hypot(px, py))
        return {"state": 1, "mov_d": dist, "mov_e": random.randint(60, 90),
                "still_d": dist, "still_e": random.randint(20, 40), "out": 1}
    return {"state": 0, "mov_d": 0, "mov_e": random.randint(0, 4),
            "still_d": 0, "still_e": random.randint(0, 4), "out": 0}


def main():
    import paho.mqtt.client as mqtt
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--settle", type=float, default=0.04)
    args = ap.parse_args()

    state = {"min": 10, "max": 170, "step": 2, "settle": args.settle,
             "paused": False, "locked": False, "lock_angle": 90}

    def on_msg(c, u, msg):
        try:
            d = json.loads(msg.payload)
        except Exception:
            return
        cmd = d.get("cmd")
        if cmd == "pause": state["paused"] = True
        elif cmd == "resume": state["paused"] = False
        elif cmd == "lock": state.update(locked=True, lock_angle=int(d.get("angle", 90)))
        elif cmd == "unlock": state["locked"] = False
        elif cmd == "speed": state["settle"] = max(0.015, d.get("settle_ms", 40) / 1000)
        elif cmd == "step": state["step"] = max(1, int(d.get("deg", 2)))
        elif cmd == "range": state.update(min=int(d["min"]), max=int(d["max"]))

    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="mock-head")
    except AttributeError:  # paho-mqtt 1.x
        c = mqtt.Client(client_id="mock-head")
    c.will_set("radar/head/status", json.dumps({"online": False}), retain=True)
    c.on_message = on_msg
    c.connect(args.broker, args.port)
    c.subscribe("radar/cmd")
    c.publish("radar/head/status", json.dumps({"online": True}), retain=True)
    c.loop_start()
    print("mock head running, Ctrl+C to stop")

    angle, direction, sweep, last_p = 10, 1, 0, 0
    t0 = time.time()
    while True:
        t = time.time() - t0
        if t - last_p > 0.2:
            last_p = t
            c.publish("radar/presence", json.dumps(mock_presence(t)))
        if state["paused"]:
            time.sleep(0.05)
            continue
        target = state["lock_angle"] if state["locked"] else angle
        time.sleep(state["settle"])
        c.publish("radar/raw", json.dumps({"a": target, "d": mock_distance(target, t),
                                           "sweep": sweep, "lock": int(state["locked"]),
                                           "t": int(t * 1000)}))
        if not state["locked"]:
            angle += direction * state["step"]
            if angle >= state["max"]:
                angle, direction, sweep = state["max"], -1, sweep + 1
            if angle <= state["min"]:
                angle, direction, sweep = state["min"], 1, sweep + 1


if __name__ == "__main__":
    main()
