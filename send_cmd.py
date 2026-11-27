import json
import socket
import time
import numpy as np

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
TARGET = ("127.0.0.1", 5005)

def set_joints(joint_dict):
    payload = json.dumps(joint_dict).encode("utf-8")
    sock.sendto(payload, TARGET)

# 1. Raise left arm and bend elbow
set_joints({
    "left_shoulder_pitch_joint": -0.7,
    "left_shoulder_roll_joint": 0.4,
    "left_elbow_joint": 0.8,
})
time.sleep(1.5)

# 2. Smoothly wave the elbow from Terminal 2
for i in range(100):
    angle = 0.6 + 0.4 * np.sin(i * 0.15)
    set_joints({"left_elbow_joint": angle})
    time.sleep(0.03)

# 3. Return to neutral pose
set_joints({
    "left_shoulder_pitch_joint": 0.0,
    "left_shoulder_roll_joint": 0.0,
    "left_elbow_joint": 0.0,
})
