#!/usr/bin/env python3
"""Move the Waveshare pan-tilt gimbal from the keyboard, WITHOUT ROS.

Sends the same JSON command Waveshare's ugv_driver sends to the ESP32:
    {"T": 134, "X": <pan deg>, "Y": <tilt deg>, "SX": <speed>, "SY": <speed>}
over the serial port (/dev/ttyAMA0, 115200 baud on the Pi).

Don't run it while ugv_driver / Waveshare's app is running: only one program
can use the serial port.

Run on the Pi (keep the live stream open in another tab to see the view):
    python3 tools/gimbal_test.py

Keys:
    a / d     X - / X +      (pan)
    w / s     Y + / Y -      (tilt)
    [ / ]     smaller / bigger step
    c         center (X=0, Y=0)
    q         center and quit

Goal: find out which way +X and +Y move the camera, and how far it can go.
Write the answers in docs/TESTING.md -> Results.
"""
import argparse
import json
import select
import sys
import termios
import time
import tty

try:
    import serial
except ImportError:
    sys.exit('pyserial missing: ~/doggy_venv/bin/pip install --no-index --find-links ~/pi_wheels pyserial')

STEPS = [1, 5, 10, 20, 45]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--port', default='/dev/ttyAMA0')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--speed', type=int, default=600, help='SX/SY value (ugv_driver uses 600)')
    p.add_argument('--x-limit', type=float, default=90.0, help='refuse |X| beyond this (deg)')
    p.add_argument('--y-min', type=float, default=-30.0)
    p.add_argument('--y-max', type=float, default=60.0)
    p.add_argument('--echo', action='store_true', help='print what the ESP32 sends back')
    args = p.parse_args()

    try:
        port = serial.Serial(args.port, args.baud, timeout=0)
    except serial.SerialException as e:
        sys.exit(f'cannot open {args.port}: {e}\n'
                 f'Is something else using it? check: sudo fuser -v {args.port}')

    x, y, step_i = 0.0, 0.0, 2

    def send():
        cmd = {'T': 134, 'X': x, 'Y': y, 'SX': args.speed, 'SY': args.speed}
        port.write((json.dumps(cmd) + '\n').encode())
        print(f'X = {x:+6.1f}   Y = {y:+6.1f}   (step {STEPS[step_i]})   sent {json.dumps(cmd)}\r')

    print(__doc__.split('Keys:')[1].split('Goal:')[0])
    print(f'Limits: |X| <= {args.x_limit}, {args.y_min} <= Y <= {args.y_max}  '
          f'(change with --x-limit / --y-min / --y-max, carefully)\n')
    send()  # center

    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        buf = b''
        while True:
            if select.select([sys.stdin], [], [], 0.05)[0]:
                k = sys.stdin.read(1)
                nx, ny = x, y
                if k == 'a':
                    nx -= STEPS[step_i]
                elif k == 'd':
                    nx += STEPS[step_i]
                elif k == 'w':
                    ny += STEPS[step_i]
                elif k == 's':
                    ny -= STEPS[step_i]
                elif k == '[':
                    step_i = max(0, step_i - 1)
                    print(f'step {STEPS[step_i]}\r')
                elif k == ']':
                    step_i = min(len(STEPS) - 1, step_i + 1)
                    print(f'step {STEPS[step_i]}\r')
                elif k == 'c':
                    nx, ny = 0.0, 0.0
                elif k == 'q':
                    break
                if (nx, ny) != (x, y):
                    if abs(nx) > args.x_limit or not args.y_min <= ny <= args.y_max:
                        print(f'refused: X={nx:+.0f} Y={ny:+.0f} is outside the limits\r')
                    else:
                        x, y = nx, ny
                        send()
            if args.echo:
                buf += port.read(4096)
                *lines, buf = buf.split(b'\n')
                for line in lines:
                    print(f'  ESP32: {line.decode(errors="replace").strip()}\r')
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        x, y = 0.0, 0.0
        send()
        time.sleep(0.2)
        port.close()
        print('centered, bye')


if __name__ == '__main__':
    main()
