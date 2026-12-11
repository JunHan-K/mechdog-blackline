"""Install / remove the standalone touch line follower on the robot (writes the robot flash).

    py tools\\install_lf_touch.py --status
    py tools\\install_lf_touch.py --install [--reset]   # /lf_touch.py + launcher /main.py
    py tools\\install_lf_touch.py --remove  [--reset]   # previous /main.py back

What --install does (nothing is deleted):
  - writes /lf_touch.py (overwrites only an older copy of itself)
  - if /main.py is not our launcher: renames it to /main_before_lf_<date>.py (never overwrites)
  - writes a small launcher /main.py that runs lf_touch at power on
--remove deletes only our launcher and renames the saved main.py back.
Safe mode: hold the touch sensor while switching the robot on -> lf_touch does not start.
"""
import argparse
import os
import sys
import time

from mdlink import Board, new_log_path

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(HERE, 'robot', 'lf_touch.py')
MARK = 'MECHDOG_LF_TOUCH_LAUNCHER'
LAUNCHER = (
    "# %s - runs the standalone line follower at power on.\n"
    "# Remove: py tools\\install_lf_touch.py --remove   (hold touch at power on = safe mode)\n"
    "try:\n"
    "    import lf_touch\n"
    "except KeyboardInterrupt:\n"
    "    print('LF stopped')\n"
    "except Exception as e:\n"
    "    import sys\n"
    "    sys.print_exception(e)\n" % MARK
)

COMMON = r'''
import os
MARK = %r
def has(p):
    return p.lstrip('/') in os.listdir('/')
def ours(p):
    with open(p) as f:
        return MARK in f.read(200)
'''


def write_file(b, path, data):
    """Write bytes to the robot in hex chunks (raw REPL)."""
    b.exec_raw("_f=open(%r,'wb')" % (path + '.tmp'))
    for i in range(0, len(data), 512):
        out, err = b.exec_raw("import binascii;_f.write(binascii.unhexlify(%r))" % data[i:i + 512].hex())
        if err:
            raise RuntimeError(err)
    out, err = b.exec_raw(
        "_f.close()\nimport os\ntry:\n os.remove(%r)\nexcept OSError:\n pass\n"
        "os.rename(%r,%r)\nprint(os.stat(%r)[6])" % (path, path + '.tmp', path, path))
    if err or int(out.strip()) != len(data):
        raise RuntimeError('write check failed %r %r' % (out, err))


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--install', action='store_true')
    g.add_argument('--remove', action='store_true')
    g.add_argument('--status', action='store_true')
    ap.add_argument('--reset', action='store_true', help='machine.reset() once afterwards')
    ap.add_argument('--port', default='COM9')
    a = ap.parse_args()
    b = Board(a.port, log_path=new_log_path('install_lf'))
    try:
        b.enter_raw()
        b.exec_raw(COMMON % MARK)
        print(b.exec_raw("print(sorted(os.listdir('/')))")[0].strip())
        if a.install:
            data = open(SRC, 'rb').read()
            write_file(b, '/lf_touch.py', data)
            print('wrote /lf_touch.py', len(data))
            out, err = b.exec_raw(
                "if has('/main.py') and not ours('/main.py'):\n"
                "    dst = '/main_before_lf_%s.py'\n"
                "    if has(dst):\n"
                "        print('TARGET_EXISTS', dst)\n"
                "    else:\n"
                "        os.rename('/main.py', dst)\n"
                "        print('SAVED', dst)\n"
                "print('MAIN_FREE', not has('/main.py') or ours('/main.py'))" % time.strftime('%Y%m%d'))
            print(out.strip(), err)
            if 'MAIN_FREE True' not in out:
                print('main.py not replaced (see above)')
                return 1
            write_file(b, '/main.py', LAUNCHER.encode())
            print('wrote launcher /main.py')
        elif a.remove:
            out, err = b.exec_raw(
                "saved = sorted(f for f in os.listdir('/') if f.startswith('main_before_lf_'))\n"
                "if has('/main.py') and not ours('/main.py'):\n"
                "    print('MAIN_NOT_OURS (not touched)')\n"
                "else:\n"
                "    if has('/main.py'):\n"
                "        os.remove('/main.py')\n"
                "    if saved:\n"
                "        os.rename('/' + saved[-1], '/main.py')\n"
                "        print('RESTORED', saved[-1])\n"
                "    else:\n"
                "        print('NO_SAVED_MAIN (firmware will regenerate its default app)')\n")
            print(out.strip(), err)
        print(b.exec_raw("print(sorted(os.listdir('/')))\n"
                         "print('LAUNCHER', has('/main.py') and ours('/main.py'))")[0].strip())
        if a.reset:
            print('Resetting board once...')
            b.send_code(b"import machine\nmachine.reset()\n")
            print(b.read_for(8).decode('utf-8', 'replace')[-800:])
        else:
            b.exit_raw()
    finally:
        b.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
