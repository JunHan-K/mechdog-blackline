"""MechDog Wi-Fi remote (UDP 9100) - run on the Raspberry Pi or any PC on the cafe Wi-Fi.

    python3 tools/udp_remote.py P      # status only (motors untouched)
    python3 tools/udp_remote.py G      # start line following
    python3 tools/udp_remote.py S      # stop
    python3 tools/udp_remote.py T      # toggle start/stop
    python3 tools/udp_remote.py K      # feedback: positive (green + beep-beep)  X negative  I idle
"""
import socket
import sys

HOST = "mechdog.local"
PORT = 9100

cmd = (sys.argv[1] if len(sys.argv) > 1 else "P").upper()[:1]
if cmd not in "PGSTKXI":
    sys.exit("command must be P, G, S, T or K, X, I (feedback)")
try:
    addr = (socket.gethostbyname(HOST), PORT)
except OSError:
    addr = ("192.168.0.18", PORT)        # last known IP
u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
u.settimeout(1.5)
for _ in range(3):
    u.sendto(cmd.encode(), addr)
    if cmd in "GST":
        u.sendto(b"P", addr)
    try:
        print(addr[0], u.recvfrom(256)[0].decode("utf-8", "replace"))
        break
    except socket.timeout:
        pass
else:
    sys.exit("no reply from MechDog at %s" % addr[0])
