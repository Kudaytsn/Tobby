"""Tiny live-image web server for the test tools (standard library only).

    server = MjpegServer(8001, 'lidar')
    server.publish(jpeg_bytes)          # call for every new picture
    -> open http://<pi-ip>:8001 in a browser
"""
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>{title}</title>
<style>body{{margin:0;background:#111;color:#eee;font:16px system-ui,sans-serif;text-align:center}}
img{{max-width:100%;max-height:92vh;margin-top:8px}}</style></head>
<body><img src="/stream" alt="{title}"><div>{title}</div></body></html>"""


class MjpegServer:

    def __init__(self, port: int, title: str):
        self._jpeg, self._id = None, 0
        self._cond = threading.Condition()
        page = PAGE.format(title=title).encode()
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == '/':
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(page)))
                    self.end_headers()
                    self.wfile.write(page)
                elif self.path == '/stream':
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-cache')
                    self.end_headers()
                    last = -1
                    try:
                        while True:
                            with outer._cond:
                                outer._cond.wait_for(lambda: outer._id != last, timeout=5)
                                jpeg, last = outer._jpeg, outer._id
                            if jpeg is None:
                                continue
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                else:
                    self.send_response(404)
                    self.end_headers()

        self.server = ThreadingHTTPServer(('0.0.0.0', port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def publish(self, jpeg: bytes):
        with self._cond:
            self._jpeg, self._id = jpeg, self._id + 1
            self._cond.notify_all()

    def close(self):
        self.server.shutdown()
