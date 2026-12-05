#!/usr/bin/env python3
"""Look at the LD19 lidar live, WITHOUT ROS.

Reads the LD19 straight from its USB serial port (230400 baud), draws a
top-down view in the browser, and shows what pace_control would do with it
(go / slow / stop) using the same front-cone logic.

Run on the Pi (ROS must not be running: only one program can use the port):
    python3 tools/lidar_test.py                    # then open http://<pi-ip>:8001

Find the robot's front:
    hold a box ~0.5 m in front of the robot (nothing else that close) and read
    "lidar angle" in the terminal: that angle is the front. Restart with
    --front <that angle> and check your hand now appears at the TOP of the picture.

Angles here are the LD19's own: degrees, CLOCKWISE seen from above.
(The ROS driver may convert them; we re-check the offset in ROS later.)
"""
import argparse
import glob
import math
import os
import struct
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from webview import MjpegServer  # noqa: E402

# same user-following code as the pace_control ROS node
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'pace_control'))
from pace_control.follow import FollowConfig, PaceFollower, UserTracker, scan_to_xy  # noqa: E402

PACKET_LEN = 47
HEADER = b'\x54\x2c'


def _crc_table():
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return table


CRC_TABLE = _crc_table()


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


def parse_packet(pkt: bytes):
    """-> (speed deg/s, [(angle_deg, dist_m, intensity) x 12]) or None if bad CRC."""
    if crc8(pkt[:46]) != pkt[46]:
        return None
    speed, start = struct.unpack_from('<HH', pkt, 2)
    end, = struct.unpack_from('<H', pkt, 42)
    start, end = start / 100.0, end / 100.0
    step = ((end - start) % 360.0) / 11.0
    points = []
    for i in range(12):
        dist_mm, intensity = struct.unpack_from('<HB', pkt, 6 + 3 * i)
        points.append(((start + step * i) % 360.0, dist_mm / 1000.0, intensity))
    return speed, points


class LD19Reader:
    """Turns the serial byte stream into full 360° scans."""

    def __init__(self, port):
        self.port = port
        self.buf = bytearray()
        self.current, self.last_angle = [], None
        self.bad = self.good = 0
        self.speed = 0
        self.t0 = time.time()

    def scans(self):
        while True:
            self.buf += self.port.read(1024)
            if self.good == 0 and time.time() - self.t0 > 3:
                raise RuntimeError('no valid lidar data in 3 s: wrong port or baud rate? '
                                   f'({self.bad} packets failed the checksum)')
            while True:
                i = self.buf.find(HEADER)
                if i < 0:
                    del self.buf[:-1]
                    break
                if len(self.buf) - i < PACKET_LEN:
                    del self.buf[:i]
                    break
                pkt = bytes(self.buf[i:i + PACKET_LEN])
                del self.buf[:i + PACKET_LEN]
                parsed = parse_packet(pkt)
                if parsed is None:
                    self.bad += 1
                    continue
                self.good += 1
                self.speed, points = parsed
                for p in points:
                    if self.last_angle is not None and p[0] < self.last_angle - 180:
                        yield self.current          # angle wrapped: one rotation done
                        self.current = []
                    self.current.append(p)
                    self.last_angle = p[0]


def front_check(points, front, half_angle, stop_d, slow_d, min_d=0.02):
    """Same idea as pace_control: closest point in the front cone -> action."""
    best = (math.inf, None)
    for angle, d, _ in points:
        rel = (angle - front + 180) % 360 - 180   # -180..180, 0 = front, + = right (clockwise)
        if abs(rel) <= half_angle and d > min_d and d < best[0]:
            best = (d, rel)
    d = best[0]
    if d <= stop_d:
        action = 'STOP'
    elif d < slow_d:
        action = f'SLOW {100 * (d - stop_d) / (slow_d - stop_d):.0f}%'
    else:
        action = 'GO'
    return d, best[1], action


def direction(rel_deg):
    """rel: 0 = front, clockwise positive (LD19 convention)."""
    rel = (rel_deg + 180) % 360 - 180
    if abs(rel) <= 30:
        return 'FRONT'
    if abs(rel) >= 150:
        return 'BEHIND'
    return 'RIGHT' if rel > 0 else 'LEFT'


def robot_xy(points, front):
    """LD19 points -> robot frame (x forward, y left). LD19 angles are clockwise."""
    a = np.array([-math.radians(angle - front) for angle, _, _ in points])
    r = np.array([d for _, d, _ in points])
    return a, r


def render(points, args, front_d, front_rel, action, size=640, follow=None):
    img = np.full((size, size, 3), 25, np.uint8)
    c = size // 2
    scale = (size / 2 - 20) / args.range       # pixels per metre

    def xy(rel_deg, d):  # rel: 0 = front (up), clockwise positive (right)
        a = math.radians(rel_deg)
        return int(c + d * scale * math.sin(a)), int(c - d * scale * math.cos(a))

    for r in range(1, int(args.range) + 1):     # 1 m rings
        cv2.circle(img, (c, c), int(r * scale), (60, 60, 60), 1)
        cv2.putText(img, f'{r} m', (c + 4, c - int(r * scale) + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (110, 110, 110), 1)
    for d, col in ((args.stop, (0, 0, 200)), (args.slow, (0, 160, 220))):
        cv2.ellipse(img, (c, c), (int(d * scale),) * 2, -90, -args.half_angle,
                    args.half_angle, col, 2)
    for s in (-1, 1):                          # cone edges
        cv2.line(img, (c, c), xy(s * args.half_angle, args.range), (90, 90, 0), 1)

    for angle, d, _ in points:
        if 0.02 < d <= args.range:
            rel = (angle - args.front + 180) % 360 - 180
            col = (80, 255, 80) if d > args.min_range else (120, 120, 120)  # grey = ignored (robot itself)
            cv2.circle(img, xy(rel, d), 2, col, -1)
    cv2.circle(img, (c, c), max(1, int(args.min_range * scale)), (120, 120, 120), 1)

    cv2.rectangle(img, (c - 8, c - 10), (c + 8, c + 10), (255, 255, 255), 1)  # robot
    cv2.line(img, (c, c), (c, c - 18), (255, 255, 255), 2)                    # facing up
    if front_rel is not None:
        cv2.circle(img, xy(front_rel, front_d), 6, (0, 0, 255), 2)

    if follow is not None:                     # user zone, legs, user
        tr, text = follow
        cfg = tr.cfg
        to_px = lambda x, y: (int(c - y * scale), int(c - x * scale))  # noqa: E731
        cv2.rectangle(img, to_px(-cfg.zone_min, cfg.zone_half_width),
                      to_px(-cfg.zone_max, -cfg.zone_half_width), (200, 120, 0), 1)
        for centre, _ in tr.legs:
            cv2.circle(img, to_px(*centre), 7, (255, 200, 0), 1)
        if tr.locked:
            cv2.circle(img, to_px(*tr.pos), 10, (255, 0, 255), 2)
            cv2.line(img, to_px(-tr.natural, -0.25), to_px(-tr.natural, 0.25), (255, 0, 255), 1)
        cv2.putText(img, text, (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)

    color = {'STOP': (0, 0, 255), 'GO': (0, 200, 0)}.get(action.split()[0], (0, 200, 255))
    front_txt = f'{front_d:.2f} m' if front_d < math.inf else 'clear'
    cv2.putText(img, f'{action}   (front cone: {front_txt})', (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
    cv2.putText(img, f'front = lidar {args.front:.0f} deg   (top of picture)', (10, size - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    return img


def find_port():
    ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
    return ports[0] if ports else None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--port', help='serial port (default: first /dev/ttyUSB* or /dev/ttyACM*)')
    p.add_argument('--baud', type=int, default=230400)
    p.add_argument('--front', type=float, default=88.0,
                   help='lidar angle that is the robot front (88 = measured 2026-12-05)')
    p.add_argument('--half-angle', type=float, default=30.0, help='front cone (pace_control)')
    p.add_argument('--stop', type=float, default=0.5, help='stop distance m (pace_control)')
    p.add_argument('--slow', type=float, default=1.5, help='slow-down distance m (pace_control)')
    p.add_argument('--min-range', type=float, default=0.10,
                   help='ignore points closer than this, m (parts of the robot itself)')
    p.add_argument('--range', type=float, default=4.0, help='metres shown in the picture')
    p.add_argument('--stream', type=int, default=8001, help='web port (0 = terminal only)')
    p.add_argument('--follow', action='store_true',
                   help='track the user behind the robot (pace_control user following)')
    p.add_argument('--pace', type=float, default=0.5, help='pace level for --follow, m/s')
    args = p.parse_args()

    import serial
    port_name = args.port or find_port()
    if not port_name:
        sys.exit('no /dev/ttyUSB* or /dev/ttyACM* found: is the lidar plugged in? (ls /dev/tty*)')
    try:
        port = serial.Serial(port_name, args.baud, timeout=0.1)
    except serial.SerialException as e:
        sys.exit(f'cannot open {port_name}: {e}\ncheck: sudo fuser -v {port_name}')
    print(f'[lidar_test v2] reading {port_name} at {args.baud} baud, front = {args.front:.0f} deg, '
          f'ignoring points closer than {args.min_range:.2f} m')

    web = None
    if args.stream:
        try:
            web = MjpegServer(args.stream, 'LD19 lidar (top = robot front)')
        except OSError as e:
            sys.exit(f'cannot start the web page on port {args.stream}: {e}\n'
                     f'an old lidar_test is probably still running: pkill -f lidar_test')
        print(f'[lidar_test] open http://192.168.50.5:{args.stream}  in the Mac browser')

    reader = LD19Reader(port)
    tracker = UserTracker(FollowConfig()) if args.follow else None
    follower = PaceFollower(tracker.cfg) if args.follow else None
    follow_txt = ''
    t_print = 0.0
    try:
        for scan in reader.scans():
            if not scan:
                continue
            front_d, front_rel, action = front_check(scan, args.front, args.half_angle,
                                                     args.stop, args.slow, args.min_range)
            if tracker:
                now = time.time()
                a, r = robot_xy(scan, args.front)
                state = tracker.update(scan_to_xy(a, r, args.min_range), now)
                speed, why = follower.update(tracker.lag, args.pace, now)
                if state in ('found', 'lost'):
                    print(f'*** user {state.upper()} ***')
                follow_txt = (f'user {tracker.distance:.2f} m (natural {tracker.natural:.2f}, '
                              f'lag {tracker.lag:+.2f}) -> {speed:.2f} m/s {why}'
                              if tracker.locked else f'user: none ({len(tracker.legs)} legs in zone)')
            if web:
                ok, jpg = cv2.imencode('.jpg', render(scan, args, front_d, front_rel, action,
                                                      follow=(tracker, follow_txt) if tracker else None))
                web.publish(jpg.tobytes())
            now = time.time()
            if now - t_print >= 1.0:
                t_print = now
                valid = [pt for pt in scan if pt[1] > args.min_range]
                closest = min(valid, key=lambda pt: pt[1]) if valid else None
                closest_txt = (f'{closest[1]:.2f} m {direction(closest[0] - args.front):6s} '
                               f'(lidar angle {closest[0]:3.0f})') if closest else '-'
                front_txt = f'{front_d:.2f} m' if front_d < math.inf else 'clear'
                print(f'closest: {closest_txt} | pace_control: {action:8s} (front cone {front_txt}) | '
                      f'{reader.speed / 360:.1f} rot/s, {len(scan)} pts, '
                      f'bad packets {reader.bad}/{reader.good + reader.bad}')
                if tracker:
                    print(f'   follow: {follow_txt}')
    except RuntimeError as e:
        sys.exit(str(e))
    except KeyboardInterrupt:
        pass
    finally:
        port.close()
        if web:
            web.close()


if __name__ == '__main__':
    main()
