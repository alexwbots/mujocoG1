import json
import socket

rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("127.0.0.1", 5006))

raw, _ = rx.recvfrom(65535)
rx.close()

packet = json.loads(raw.decode("utf-8"))

print(f"Total sensors: {len(packet)}\n")
print(f"{'ID':<4} | {'SENSOR NAME':<35} | {'VALUE'}")
print("-" * 75)

for idx, (name, value) in enumerate(packet.items()):
    print(f"{idx:<4} | {name:<35} | {value}")
