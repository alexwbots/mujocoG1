import json
import socket

rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("127.0.0.1", 5006))

while True:
    raw, _ = rx.recvfrom(65535)
    packet = json.loads(raw.decode("utf-8"))

    gyro = packet["imu-torso-angular-velocity"]
    print(f"imu-torso-angular-velocity: {gyro}")
