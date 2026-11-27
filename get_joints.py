import json, socket

rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("127.0.0.1", 5006))

raw, _ = rx.recvfrom(65535)
links = json.loads(raw.decode("utf-8"))
print("Left hand/wrist link position:", links.get("left_wrist_yaw_link"))
