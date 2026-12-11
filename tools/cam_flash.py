"""Back up / flash / restore the ESP32-S3 camera module (its own USB Type-C port, NOT the robot COM9).

    py tools\\cam_flash.py --find                    # which COM port is the camera
    py tools\\cam_flash.py --backup  --port COMx     # whole flash -> firmware\\backup\\cam_<mac>_<time>.bin
    py tools\\cam_flash.py --build                   # compile firmware\\mechdog_cam with arduino-cli
    py tools\\cam_flash.py --flash   --port COMx     # needs a backup first (refuses otherwise)
    py tools\\cam_flash.py --restore firmware\\backup\\cam_....bin --port COMx   # original firmware back

Download mode (needed for every command except --find/--build): hold the camera's BOOT button,
press and release RST (or replug the USB) while holding it, then release BOOT.
The robot and the camera both show up as a CH340 port (often the same COM9) - esptool --chip esp32s3
refuses the robot's ESP32, so a wrong cable cannot flash the robot.

The backup is the complete flash image, so --restore puts the module back exactly as it was.
Backups are local only (gitignored: they contain Hiwonder's firmware).
"""
import argparse
import glob
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SKETCH = os.path.join(HERE, 'firmware', 'mechdog_cam')
BUILD = os.path.join(SKETCH, 'build')
BACKUP_DIR = os.path.join(HERE, 'firmware', 'backup')
CLI = os.path.join(os.path.expanduser('~'), 'arduino-cli', 'arduino-cli.exe')
FQBN = 'esp32:esp32:esp32s3:PSRAM=opi,FlashSize={fs},PartitionScheme=default_8MB,CDCOnBoot=default'


def esptool(*args, check=True, after='hard-reset'):
    # --chip esp32s3 makes esptool refuse the robot's ESP32 board even if it is on the same COM port.
    # The camera has no auto-reset wiring: hold BOOT, tap RST (or replug) -> download mode, then no-reset.
    cmd = [sys.executable, '-m', 'esptool', '--chip', 'esp32s3', '--before', 'default-reset', '--after', after, *args]
    print('>', ' '.join(cmd))
    r = subprocess.run(cmd, capture_output=True, text=True)
    print(r.stdout[-3000:], r.stderr[-2000:])
    if check and r.returncode:
        sys.exit('esptool failed (%d)' % r.returncode)
    return r.stdout


def flash_info(port):
    out = esptool('-p', port, 'flash-id', after='no-reset')   # stay in download mode
    mac = re.search(r'MAC:\s*([0-9a-f:]+)', out, re.I)
    size = re.search(r'Detected flash size:\s*(\d+MB)', out)
    return (mac.group(1).replace(':', '') if mac else 'unknown'), (size.group(1) if size else None)


def backups(mac=None):
    pat = 'cam_%s_*.bin' % (mac or '*')
    return sorted(glob.glob(os.path.join(BACKUP_DIR, pat)))


def find():
    from serial.tools import list_ports
    for p in list_ports.comports():
        if 'BTHENUM' in p.hwid:
            continue
        kind = 'robot (CH340)' if '1A86:7523' in p.hwid else ('ESP32-S3 native USB' if '303A' in p.hwid else '')
        print(p.device, p.description, p.hwid, kind)


def backup(port):
    """Whole flash -> file. One esptool session (the stub keeps its baud between chunks);
    the camera's CH340 link drops bytes on long reads, so each 256 KB chunk is checked
    against the chip's own MD5 and re-read if it differs."""
    import hashlib
    from esptool.cmds import detect_chip
    esp = None
    for baud in (115200, 230400):        # a stub left running by an earlier attempt talks at 230400
        try:
            esp = detect_chip(port, baud, 'no-reset', connect_attempts=2).run_stub()
            break
        except Exception as e:
            print('connect at', baud, 'failed:', e)
    if esp is None:
        sys.exit('camera not in download mode (hold BOOT and reset it)')
    mac = ''.join('%02x' % b for b in esp.read_mac())
    total = 1 << ((esp.flash_id() >> 16) & 0xFF)
    size = '%dMB' % (total >> 20)
    print('camera', mac, 'flash', size)
    esp.change_baud(230400)
    os.makedirs(BACKUP_DIR, exist_ok=True)
    path = os.path.join(BACKUP_DIR, 'cam_%s_%s_%s.bin' % (mac, size, time.strftime('%Y%m%d_%H%M%S')))
    chunk = 256 * 1024
    with open(path + '.tmp', 'wb') as out:
        for off in range(0, total, chunk):
            for attempt in range(6):
                try:
                    data = esp.read_flash(off, chunk)
                    if hashlib.md5(data).hexdigest() == esp.flash_md5sum(off, chunk):
                        break
                    print('  0x%06x md5 mismatch, retry' % off)
                except Exception as e:
                    print('  0x%06x attempt %d: %s' % (off, attempt + 1, e))
                    time.sleep(0.5)
                    esp._port.reset_input_buffer()
            else:
                sys.exit('backup failed at 0x%x' % off)
            out.write(data)
            print('  0x%06x ok (%d%%)' % (off, (off + chunk) * 100 // total), flush=True)
    os.replace(path + '.tmp', path)
    esp.hard_reset()
    print('backup:', path, os.path.getsize(path), 'bytes')
    return 0


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--find', action='store_true')
    g.add_argument('--backup', action='store_true')
    g.add_argument('--build', action='store_true')
    g.add_argument('--flash', action='store_true')
    g.add_argument('--restore', metavar='BIN')
    ap.add_argument('--port')
    ap.add_argument('--flash-size', default='16M', help='for --build: 8M or 16M (see --backup output)')
    a = ap.parse_args()

    if a.find:
        return find()
    if a.build:
        cmd = [CLI, 'compile', '--fqbn', FQBN.format(fs=a.flash_size), '--output-dir', BUILD, SKETCH]
        print('>', ' '.join(cmd))
        return subprocess.run(cmd).returncode
    if not a.port:
        sys.exit('--port COMx needed (py tools\\cam_flash.py --find)')

    if a.backup:
        return backup(a.port)

    if a.flash:
        mac, size = flash_info(a.port)
        if not backups(mac):
            sys.exit('No backup for camera %s yet. Run --backup first.' % mac)
        app = os.path.join(BUILD, 'mechdog_cam.ino.bin')
        boot = os.path.join(BUILD, 'mechdog_cam.ino.bootloader.bin')
        part = os.path.join(BUILD, 'mechdog_cam.ino.partitions.bin')
        b0 = glob.glob(os.path.join(os.path.expanduser('~'), 'AppData', 'Local', 'Arduino15', 'packages',
                                    'esp32', 'hardware', 'esp32', '2.0.17', 'tools', 'partitions', 'boot_app0.bin'))
        for f in (app, boot, part):
            if not os.path.exists(f):
                sys.exit('missing %s (run --build)' % f)
        if not b0:
            sys.exit('boot_app0.bin not found (esp32 core 2.0.17 installed?)')
        esptool('-p', a.port, '-b', '230400', 'write-flash', '-z', '--flash-size', 'keep',
                '0x0', boot, '0x8000', part, '0xe000', b0[0], '0x10000', app)
        print('flashed. Press the camera reset button or replug its power.')
        return 0

    if a.restore:
        if not os.path.exists(a.restore):
            sys.exit('no such file ' + a.restore)
        esptool('-p', a.port, '-b', '230400', 'write-flash', '--flash-size', 'keep', '0x0', a.restore)
        print('restored', a.restore)
        return 0


if __name__ == '__main__':
    sys.exit(main())
