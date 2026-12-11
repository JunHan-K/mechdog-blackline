"""Upload a file to the MechDog flash from the Raspberry Pi (USB serial).

    python3 tools/robot_deploy.py --status                      # list robot files, nothing changed
    python3 tools/robot_deploy.py --fetch /main.py              # copy a robot file to robot_backup/<stamp>/
    python3 tools/robot_deploy.py robot/main_cafe.py            # -> /main.py, then soft reset
    python3 tools/robot_deploy.py my_module.py --dest /my_module.py --no-reset

Port: socket://127.0.0.1:7000 (tools/serial_bridge.py, no reset on connect) if the bridge runs,
otherwise /dev/ttyUSB0 (opening it resets the robot once - harmless).

Safety: the current destination is kept on the robot as /<name>_bak_<YYYYmmdd_HHMMSS>.py (renamed,
never deleted), and fetched to robot_backup/ on the Pi first. The new file is written to *.tmp and
only renamed into place when size + SHA-256 match. Any failed step aborts before touching the file.
"""
import argparse
import binascii
import hashlib
import os
import socket
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mdlink import Board, BoardError, new_log_path  # noqa: E402

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def pick_port():
    try:
        socket.create_connection(("127.0.0.1", 7000), timeout=0.5).close()
        return "socket://127.0.0.1:7000"
    except OSError:
        return "/dev/ttyUSB0"


def run(b, code, timeout=10):
    out, err = b.exec_raw(code, timeout=timeout)
    if err:
        raise BoardError("robot error: %s\ncode: %s" % (err.strip(), code[:200]))
    return out


def get_ready(b):
    time.sleep(1.0)                    # if opening the port reset the robot, let it boot a moment
    for _ in range(15):                # the robot main.py ignores a single Ctrl-C
        b.write(b"\x03")
        time.sleep(0.15)
    b.write(b"\x02")                   # leave raw REPL if a previous session left it there
    b.read_for(0.5)
    b.enter_raw()
    for _ in range(3):
        out, err = b.exec_raw("print(12345)", timeout=5)
        if out.strip() == "12345" and not err:
            return
        time.sleep(0.5)
    raise BoardError("raw REPL not ready: %r %r" % (out, err))


def fetch(b, path, stamp):
    # small chunks: the robot may have little free RAM (a 14 KB read failed on 2026-12-05)
    run(b, "import gc\ngc.collect()\ng = open(%r, 'rb')" % path)
    data = b""
    while True:
        part = run(b, "import ubinascii\nc = g.read(512)\nprint(ubinascii.b2a_base64(c).decode() if c else 'EOF')", 10).strip()
        if part == "EOF":
            break
        data += binascii.a2b_base64(part)
    run(b, "g.close()")
    size = int(run(b, "import os\nprint(os.stat(%r)[6])" % path).strip())
    if size != len(data):
        raise BoardError("fetch size mismatch %s: robot %d, got %d" % (path, size, len(data)))
    d = os.path.join(HERE, "robot_backup", stamp)
    os.makedirs(d, exist_ok=True)
    local = os.path.join(d, path.strip("/").replace("/", "_"))
    with open(local, "wb") as f:
        f.write(data)
    print("fetched %s -> %s (%d bytes)" % (path, local, len(data)))
    return data


def status(b):
    print(run(b, "import os, gc\ngc.collect()\nprint('free RAM', gc.mem_free())\n"
                 "for n in os.listdir('/'):\n    print('%7d  /%s' % (os.stat('/' + n)[6], n))"))


def deploy(b, src, dest, stamp):
    data = open(src, "rb").read()
    sha = hashlib.sha256(data).hexdigest()
    exists = "YES" in run(b, "import os\ntry:\n    os.stat(%r)\n    print('YES')\nexcept OSError:\n    print('NO')" % dest)
    bak = None
    if exists:
        fetch(b, dest, stamp)                                   # copy on the Pi first
        bak = (dest[:-3] if dest.endswith(".py") else dest) + "_bak_" + stamp + (".py" if dest.endswith(".py") else "")
        run(b, "import os\nos.rename(%r, %r)" % (dest, bak))
        print("robot backup: %s" % bak)
    tmp = dest + ".tmp"
    try:
        run(b, "f = open(%r, 'wb')" % tmp)
        for i in range(0, len(data), 768):
            chunk = binascii.b2a_base64(data[i:i + 768]).decode().strip()
            run(b, "import ubinascii\nf.write(ubinascii.a2b_base64(%r))" % chunk, 5)
        out = run(b, "f.close()\nimport os, uhashlib, ubinascii\nh = uhashlib.sha256()\ng = open(%r, 'rb')\n"
                     "while True:\n    c = g.read(512)\n    if not c:\n        break\n    h.update(c)\ng.close()\n"
                     "print(os.stat(%r)[6], ubinascii.hexlify(h.digest()).decode())" % (tmp, tmp))
        if out.split() != [str(len(data)), sha]:
            raise BoardError("verify failed: robot %r, local %d %s" % (out.strip(), len(data), sha))
        run(b, "import os\nos.rename(%r, %r)" % (tmp, dest))
    except Exception:
        if bak:                                                 # put the original back
            b.exec_raw("import os\ntry:\n    os.stat(%r)\nexcept OSError:\n    os.rename(%r, %r)" % (dest, bak, dest), timeout=5)
            print("FAILED - original %s restored" % dest)
        raise
    print("OK %s -> %s (%d bytes, sha256 %s...)" % (src, dest, len(data), sha[:12]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src", nargs="?")
    ap.add_argument("--dest", default="/main.py")
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--status", action="store_true")
    ap.add_argument("--fetch", metavar="ROBOT_PATH")
    ap.add_argument("--port", default=None)
    args = ap.parse_args()
    if not (args.src or args.status or args.fetch):
        ap.error("nothing to do")
    port = args.port or pick_port()
    print("port", port)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    b = Board(port, log_path=new_log_path("deploy"))
    try:
        get_ready(b)
        if args.status:
            status(b)
        if args.fetch:
            fetch(b, args.fetch, stamp)
        if args.src:
            deploy(b, args.src, args.dest, stamp)
        b.exit_raw()
        if args.src and not args.no_reset:
            b.write(b"\x04")                                    # soft reset -> /main.py runs
            print("soft reset; robot output:")
            print(b.read_for(10).decode("utf-8", "replace")[-1500:])
        elif args.status or args.fetch:
            b.write(b"\x04")                                    # restart the robot program
    finally:
        b.close()


if __name__ == "__main__":
    main()
