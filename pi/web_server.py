"""
Serves the radar dashboard and alert snapshots. Live data does not pass
through Flask: the page talks to the Mosquitto broker directly over
MQTT-over-WebSockets (port 9001).

Run: python3 web_server.py   then open http://<pi-ip>:5000

AI-use note: starter code drafted with an AI assistant (Claude).
"""

import os
from flask import Flask, send_from_directory

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")

app = Flask(__name__, static_folder=None)


@app.route("/")
def index():
    return send_from_directory(WEB, "index.html")


@app.route("/mqtt.min.js")
def mqtt_js():
    return send_from_directory(WEB, "mqtt.min.js")


@app.route("/snapshots/<path:name>")
def snapshot(name):
    return send_from_directory(os.path.join(WEB, "snapshots"), name)


if __name__ == "__main__":
    os.makedirs(os.path.join(WEB, "snapshots"), exist_ok=True)
    app.run(host="0.0.0.0", port=5000, threaded=True)
