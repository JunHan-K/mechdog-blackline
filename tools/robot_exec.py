"""Run a short MicroPython snippet on the MechDog (read-only diagnostics), then restart /main.py.

    python3 tools/robot_exec.py "print(1+1)"
    python3 tools/robot_exec.py --file snippet.py [--no-restart]
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mdlink import Board, new_log_path      # noqa: E402
from robot_deploy import get_ready, pick_port  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("code", nargs="?")
    ap.add_argument("--file")
    ap.add_argument("--timeout", type=float, default=20)
    ap.add_argument("--no-restart", action="store_true")
    a = ap.parse_args()
    code = open(a.file).read() if a.file else a.code
    if not code:
        ap.error("no code")
    b = Board(pick_port(), log_path=new_log_path("exec"))
    try:
        get_ready(b)
        out, err = b.exec_raw(code, timeout=a.timeout)
        print(out, end="")
        if err:
            print("ROBOT ERROR:", err)
        b.exit_raw()
        if not a.no_restart:
            b.write(b"\x04")          # soft reset -> /main.py
    finally:
        b.close()


if __name__ == "__main__":
    main()
