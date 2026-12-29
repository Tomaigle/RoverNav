# browser preview (MJPEG on localhost) and a separate clip of the seconds before every failure
import subprocess, threading, time, collections
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2

PAGE = b"""<!doctype html><meta charset=utf-8><title>Podglad auta</title>
<body style="margin:0;background:#111;color:#eee;font:14px sans-serif;text-align:center">
<p><a style="color:#8cf" href="/">kamera</a> | <a style="color:#8cf" href="/all">cztery widoki</a></p>
<img style="max-width:100%%" src="/%s">"""


class Preview:
    def __init__(self, port):
        self.jpg = {}
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if not self.path.endswith(".mjpg"):
                    body = PAGE % (b"all.mjpg" if self.path == "/all" else b"cam.mjpg")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(body)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                try:
                    while True:
                        data = owner.jpg.get(self.path[1:-5])
                        if data:
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n")
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        try:
            server = ThreadingHTTPServer(("", port), Handler)
        except OSError as e:
            print("Podglad w przegladarce niedostepny:", e)
            return
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print("Podglad w przegladarce: http://localhost:%d" % port, flush=True)

    def update(self, frame):
        for name, img in (("cam", cv2.resize(frame[:400, :640], (960, 600))), ("all", frame)):
            self.jpg[name] = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


class Crossings:
    # keeps the last 8 s; on a failure writes them out in real time and holds the last frame with a red banner
    def __init__(self, path, enabled):
        self.path, self.enabled, self.video, self.last = path, enabled, None, collections.deque(maxlen=40)

    def add(self, frame, failure):
        if not self.enabled:
            return
        if failure is None:
            self.last.append(frame)
            return
        if not self.last:
            return
        if self.video is None:
            self.video = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                                           "-s", "%dx%d" % (frame.shape[1], frame.shape[0]), "-r", "5", "-i", "-", "-c:v", "libx264",
                                           "-preset", "veryfast", "-crf", "28", "-pix_fmt", "yuv420p", self.path], stdin=subprocess.PIPE)
        for img in self.last:
            img = img.copy()
            cv2.putText(img, "za chwile: " + failure, (12, 385), 0, 0.6, (0, 200, 255), 2, cv2.LINE_AA)
            self.video.stdin.write(img.tobytes())
        stop = self.last[-1].copy()
        cv2.rectangle(stop, (0, 340), (640, 400), (0, 0, 200), -1)
        cv2.putText(stop, failure, (12, 378), 0, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        for _ in range(15):
            self.video.stdin.write(stop.tobytes())
        self.last.clear()

    def close(self):
        if self.video:
            self.video.stdin.close()
            self.video.wait()


def follow_car():
    # asks the Gazebo window to keep its camera on the car (model "auto")
    def ask():
        for _ in range(20):
            time.sleep(3)
            r = subprocess.run(["gz", "service", "-s", "/gui/follow", "--reqtype", "gz.msgs.StringMsg", "--reptype", "gz.msgs.Boolean",
                                "--timeout", "2000", "--req", 'data: "auto"'], capture_output=True, text=True)
            if "true" in r.stdout:
                subprocess.run(["gz", "service", "-s", "/gui/follow/offset", "--reqtype", "gz.msgs.Vector3d", "--reptype", "gz.msgs.Boolean",
                                "--timeout", "2000", "--req", "x: -7, y: 0, z: 3.5"], capture_output=True)
                return
    threading.Thread(target=ask, daemon=True).start()
