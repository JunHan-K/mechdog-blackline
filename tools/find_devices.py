"""Find the MechDog robot and the two cameras on the LAN (their DHCP addresses change day to day).

    python3 tools/find_devices.py            -> prints  BOTTOM=http://..:81/stream SIDE=... ROBOT=ip  (shell-sourceable)

bottom camera = answers /line (our line firmware), side camera = answers /status,
robot = answers UDP 'P' on port 9100 with 'STATE ...'.
"""
import concurrent.futures as cf
import socket
import sys
import urllib.request


def local_net():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('192.168.0.1', 9))
        ip = s.getsockname()[0]
    finally:
        s.close()
    return ip.rsplit('.', 1)[0]


def http_ok(ip, path, key):
    try:
        with urllib.request.urlopen('http://%s%s' % (ip, path), timeout=1.2) as r:
            return key in r.read(300).decode('utf-8', 'replace')
    except Exception:
        return False


def port_open(ip, port):
    try:
        socket.create_connection((ip, port), timeout=0.6).close()
        return True
    except OSError:
        return False


def find_robot(net):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.settimeout(0.3)
    for i in range(1, 255):
        try:
            s.sendto(b'P', ('%s.%d' % (net, i), 9100))
        except OSError:
            pass
    end = __import__('time').time() + 2.5
    while __import__('time').time() < end:
        try:
            d, a = s.recvfrom(256)
            if d.startswith(b'STATE'):
                return a[0]
        except (socket.timeout, ConnectionResetError):
            pass
    return None


def main():
    net = local_net()
    ips = ['%s.%d' % (net, i) for i in range(1, 255)]
    with cf.ThreadPoolExecutor(64) as ex:
        cams = [ip for ip, ok in zip(ips, ex.map(lambda ip: port_open(ip, 81), ips)) if ok]
    bottom = side = None
    for ip in cams:
        if bottom is None and http_ok(ip, '/line', '"seq"'):
            bottom = ip
        elif side is None and http_ok(ip, '/status', '"detect"'):
            side = ip
    robot = find_robot(net)
    out = {'BOTTOM': 'http://%s:81/stream' % bottom if bottom else '',
           'SIDE': 'http://%s:81/stream' % side if side else '',
           'ROBOT': robot or ''}
    print(' '.join('%s=%s' % kv for kv in out.items()))
    return 0 if all(out.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
