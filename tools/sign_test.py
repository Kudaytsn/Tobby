#!/usr/bin/env python3
"""Test sign_reader's vision code WITHOUT ROS: on your Mac or on the Pi.

Install (Mac: inside a venv; Pi: see docs/TESTING.md):
    pip install opencv-python numpy onnxruntime rapidocr_onnxruntime

Examples:
    # photos (a stop sign, a traffic light, a shop sign...)
    python3 tools/sign_test.py --yolo models/yolo11n.onnx --ocr photos/*.jpg

    # live webcam with a window (Mac). Keys: r = read text, s = save frame, q = quit
    python3 tools/sign_test.py --yolo models/yolo11n.onnx --ocr --camera 0 --show

    # speed test (run on the Pi): 20 runs per model on one photo
    python3 tools/sign_test.py --yolo models/yolo11n.onnx --ocr --bench 20 photos/sign.jpg

    # Pi: LIVE VIEW in the Mac's browser at http://<robot-ip>:8000
    python3 tools/sign_test.py --yolo ~/models/yolo11n_640.onnx --ocr --camera 0 --width 1280 --height 720 --stream 8000

    # Pi camera directly (stop usb_cam first, it holds /dev/video0), no window
    python3 tools/sign_test.py --camera 0 --width 1280 --height 720 --save out/
"""
import argparse
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'sign_reader'))
from sign_reader.vision import (YoloDetector, ocr_lines, sharpness,  # noqa: E402
                                traffic_light_color)

COCO_NAMES = {9: 'traffic light', 11: 'stop sign'}


def step(msg):
    print(f'[sign_test] {msg}', flush=True)


def load(args):
    yolo = ocr = None
    if args.yolo:
        step(f'loading YOLO {args.yolo} ...')
        yolo = YoloDetector(args.yolo, args.size, args.threads)
    if args.ocr:
        step('loading OCR ...')
        from rapidocr_onnxruntime import RapidOCR
        ocr = RapidOCR()
    return yolo, ocr


def timed(fn, *a):
    t0 = time.perf_counter()
    out = fn(*a)
    return out, (time.perf_counter() - t0) * 1000


def detect(yolo, frame, args):
    dets, ms = timed(yolo, frame, args.classes, args.conf)
    results = []
    for cid, conf, (x1, y1, x2, y2) in dets:
        name = COCO_NAMES.get(cid, str(cid))
        color = traffic_light_color(frame[y1:y2, x1:x2]) if name == 'traffic light' else None
        results.append((name, conf, (x1, y1, x2, y2), color))
    return results, ms


def draw(frame, dets):
    for name, conf, (x1, y1, x2, y2), color in dets:
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 255), 2)
        label = f'{name} {conf:.2f}' + (f' ({color})' if color else '')
        cv2.putText(frame, label, (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 255), 2)
    return frame


def report(frame, yolo, ocr, args, tag):
    h, w = frame.shape[:2]
    print(f'\n== {tag}  {w}x{h}  sharpness={sharpness(frame):.0f}'
          f' (sign_reader skips < {args.min_sharp:.0f})')
    dets = []
    if yolo:
        dets, ms = detect(yolo, frame, args)
        print(f'  YOLO {ms:.0f} ms:', ', '.join(
            f'{n} {c:.2f}' + (f' looks {col}' if col else '') for n, c, _, col in dets) or 'nothing')
    if ocr:
        lines, ms = timed(ocr_lines, ocr, frame, args.ocr_conf, args.min_len)
        print(f'  OCR  {ms:.0f} ms:', ' | '.join(f'{t} ({s:.2f})' for t, s in lines) or 'nothing')
    return draw(frame.copy(), dets)


def bench(frame, yolo, ocr, args):
    print(f'\nBenchmark, {args.bench} runs on {frame.shape[1]}x{frame.shape[0]}:')
    for name, fn, a in (('YOLO', yolo, (frame, args.classes, args.conf)),
                        ('OCR ', ocr, (frame,))):
        if fn is None:
            continue
        fn(*a)  # warm-up
        times = sorted(timed(fn, *a)[1] for _ in range(args.bench))
        print(f'  {name}: median {times[len(times) // 2]:.0f} ms, worst {times[-1]:.0f} ms'
              f'  -> max ~{1000 / times[len(times) // 2]:.1f} per second')


def save(path_dir, frame, tag):
    os.makedirs(path_dir, exist_ok=True)
    path = os.path.join(path_dir, f'{tag}.jpg')
    cv2.imwrite(path, frame)
    print(f'  saved {path}')


def run_images(args, yolo, ocr):
    for path in args.images:
        frame = cv2.imread(path)
        if frame is None:
            print(f'could not read {path}')
            continue
        if args.bench:
            bench(frame, yolo, ocr, args)
            continue
        out = report(frame, yolo, ocr, args, os.path.basename(path))
        if args.save:
            save(args.save, out, 'annotated_' + os.path.splitext(os.path.basename(path))[0])
        if args.show:
            cv2.imshow('sign_test', out)
            cv2.waitKey(0)


def read_frame(cap, retries=30):
    """Cameras often fail the first reads while starting up: retry ~3 s."""
    for _ in range(retries):
        ok, frame = cap.read()
        if ok:
            return frame
        time.sleep(0.1)
    sys.exit('camera gives no frames (Mac: camera permission? Pi: is usb_cam using it?)')


def run_camera(args, yolo, ocr):
    source = int(args.camera) if args.camera.isdigit() else args.camera  # index or video file
    step(f'opening camera {source} ... (fails/stuck = another program is using it: sudo fuser -v /dev/video0)')
    # On Linux use V4L2 directly: the GStreamer backend may ignore MJPG/size settings
    if isinstance(source, int) and sys.platform.startswith('linux'):
        cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
    else:
        cap = cv2.VideoCapture(source)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    if args.width:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    if not cap.isOpened():
        sys.exit(f'cannot open camera {args.camera}: another program has it? check: sudo fuser -v /dev/video0')
    step('waiting for the first frame ...')
    frame = read_frame(cap)
    step(f'camera OK: {frame.shape[1]}x{frame.shape[0]}')

    if args.stream:
        run_stream(cap, args, yolo, ocr)
        cap.release()
        return

    n = 0
    while True:
        frame = read_frame(cap)
        n += 1
        if not args.show:  # headless (SSH): report a few frames, then stop
            out = report(frame, yolo, None, args, f'frame {n}')
            if ocr and n == args.frames:
                report(frame, None, ocr, args, f'frame {n} OCR')
            if args.save:
                save(args.save, out, f'frame_{n:03d}')
            if n >= args.frames:
                break
            continue

        dets = detect(yolo, frame, args)[0] if yolo else []
        cv2.imshow('sign_test  (r = read text, s = save, q = quit)', draw(frame.copy(), dets))
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('r') and ocr:
            report(frame, None, ocr, args, f'frame {n}')
        if key == ord('s'):
            save(args.save or 'captures', frame, f'capture_{n:05d}')
    cap.release()


STREAM_PAGE = b"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>doggy camera</title>
<style>
 body{margin:0;background:#111;color:#eee;font:16px system-ui,sans-serif;text-align:center}
 img{max-width:100%;max-height:80vh;margin-top:8px}
 button{font-size:18px;padding:8px 20px;margin:8px;cursor:pointer}
 #msg{min-height:1.5em;padding:4px 12px}
</style></head><body>
<img src="/stream" alt="camera stream">
<div><button onclick="act('read')">Read text</button>
<button onclick="act('save')">Save frame</button></div>
<div id="msg"></div>
<script>
async function act(what){
  document.getElementById('msg').textContent = what === 'read' ? 'Reading...' : 'Saving...';
  const r = await fetch('/' + what);
  document.getElementById('msg').textContent = await r.text();
}
</script></body></html>"""


def run_stream(cap, args, yolo, ocr):
    """Serve the annotated camera feed at http://<pi-ip>:<port> (no installs needed)."""
    import socket
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    state = {'jpeg': None, 'id': 0, 'frame': None, 'ocr_text': '', 'ocr_until': 0.0}
    new_frame = threading.Condition()
    requests = {'read': threading.Event(), 'save': threading.Event()}
    replies = {'read': '', 'save': ''}
    done = {'read': threading.Event(), 'save': threading.Event()}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # keep the terminal for results
            pass

        def send_text(self, code, body, ctype='text/plain; charset=utf-8'):
            body = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                self.send_text(200, STREAM_PAGE, 'text/html; charset=utf-8')
            elif self.path in ('/read', '/save'):
                what = self.path[1:]
                if what == 'read' and ocr is None:
                    return self.send_text(200, 'OCR is off: restart with --ocr')
                done[what].clear()
                requests[what].set()
                ok = done[what].wait(timeout=30)
                self.send_text(200, replies[what] if ok else 'timed out')
            elif self.path == '/stream':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                last = -1
                try:
                    while True:
                        with new_frame:
                            new_frame.wait_for(lambda: state['id'] != last, timeout=5)
                            jpeg, last = state['jpeg'], state['id']
                        if jpeg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                         b'Content-Length: ' + str(len(jpeg)).encode() +
                                         b'\r\n\r\n' + jpeg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass  # browser tab closed
            else:
                self.send_text(404, 'not found')

    server = ThreadingHTTPServer(('0.0.0.0', args.stream), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()

    host = socket.gethostname().removesuffix('.local')
    print(f'\nLive stream: open  http://<robot-ip>:{args.stream}  in the Mac browser'
          f'  (or http://{host}.local:{args.stream})\nCtrl-C to stop.\n')

    n, fps, t_last = 0, 0.0, time.perf_counter()
    try:
        while True:
            frame = read_frame(cap)
            n += 1
            now = time.perf_counter()
            fps = 0.9 * fps + 0.1 / max(now - t_last, 1e-6)
            t_last = now

            dets, yolo_ms = detect(yolo, frame, args) if yolo else ([], 0.0)
            view = draw(frame.copy(), dets)

            if requests['read'].is_set():
                requests['read'].clear()
                lines, ms = timed(ocr_lines, ocr, frame, args.ocr_conf, args.min_len)
                text = ' | '.join(f'{t} ({s:.2f})' for t, s in lines) or 'nothing readable'
                print(f'OCR {ms:.0f} ms, sharpness {sharpness(frame):.0f}: {text}')
                state['ocr_text'], state['ocr_until'] = text, now + 5.0
                replies['read'] = f'OCR ({ms:.0f} ms): {text}'
                done['read'].set()
            if requests['save'].is_set():
                requests['save'].clear()
                folder = args.save or 'captures'
                save(folder, frame, f'capture_{n:05d}')
                replies['save'] = f'saved {folder}/capture_{n:05d}.jpg on the Pi'
                done['save'].set()

            # status bar + recent OCR result on the picture
            h, w = view.shape[:2]
            status = f'{w}x{h}  {fps:.1f} fps  sharp {sharpness(frame):.0f}'
            if yolo:
                status += f'  yolo {yolo_ms:.0f} ms'
            cv2.rectangle(view, (0, 0), (w, 28), (0, 0, 0), -1)
            cv2.putText(view, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            if now < state['ocr_until']:
                cv2.rectangle(view, (0, h - 34), (w, h), (0, 0, 0), -1)
                cv2.putText(view, state['ocr_text'][:90], (8, h - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            if w > 960:  # smaller picture for Wi-Fi; detection used the full frame
                view = cv2.resize(view, (960, round(h * 960 / w)))
            ok, jpeg = cv2.imencode('.jpg', view, [cv2.IMWRITE_JPEG_QUALITY, 70])
            with new_frame:
                state['jpeg'], state['id'] = jpeg.tobytes(), n
                new_frame.notify_all()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('images', nargs='*', help='image files to test')
    p.add_argument('--yolo', help='YOLO .onnx model')
    p.add_argument('--size', type=int, default=640, help='YOLO input size (= export imgsz)')
    p.add_argument('--classes', type=int, nargs='+', default=[9, 11], help='class ids to keep')
    p.add_argument('--conf', type=float, default=0.5, help='YOLO confidence threshold')
    p.add_argument('--threads', type=int, default=0, help='CPU cores for YOLO (0 = all; robot uses 2)')
    p.add_argument('--ocr', action='store_true', help='run text reading')
    p.add_argument('--ocr-conf', type=float, default=0.7)
    p.add_argument('--min-len', type=int, default=3)
    p.add_argument('--min-sharp', type=float, default=60.0)
    p.add_argument('--camera', help='camera index (Mac webcam / Pi: 0) or a video file')
    p.add_argument('--width', type=int)
    p.add_argument('--height', type=int)
    p.add_argument('--frames', type=int, default=5, help='headless camera: frames to test')
    p.add_argument('--bench', type=int, default=0, help='speed test: runs per model')
    p.add_argument('--show', action='store_true', help='open a window (not over SSH)')
    p.add_argument('--stream', type=int, metavar='PORT',
                   help='live view in a browser at http://<this-machine>:PORT (use over SSH)')
    p.add_argument('--save', help='folder to save annotated images')
    args = p.parse_args()

    if not (args.images or args.camera is not None):
        p.error('give image files or --camera')
    yolo, ocr = load(args)
    if args.camera is not None:
        run_camera(args, yolo, ocr)
    else:
        run_images(args, yolo, ocr)
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
