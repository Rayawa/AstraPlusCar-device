"""Read-only web preview for Astra+ and a USB webcam."""

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import signal
from threading import Condition, Event, Thread
import time

import cv2
import numpy as np

from astra_camera import (frame_to_jpeg, open_color_pipeline,
                          prefer_color_frame_rate, restore_color_exposure_priority)


from usb_camera import DEFAULT_WEBCAM, usb_frames
PAGE = """<!doctype html>
<html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>双摄像头预览</title>
<style>
body{background:#14181e;color:#edf0f5;font:16px system-ui;margin:2rem}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,25rem),1fr));gap:1rem}
section{background:#20262f;border-radius:.75rem;padding:1rem}h2{margin-top:0}
img{display:block;width:100%;background:#080a0d}span{color:#acbfce}
</style>
<h1>双摄像头预览</h1>
<main>
<section><h2>Astra+ USB</h2><img alt="Astra+ 实时画面" src="/astra.mjpg"><p id="astra"></p></section>
<section><h2>USB 外接相机</h2><img alt="USB 实时画面" src="/usb.mjpg"><p id="usb"></p></section>
</main>
<script>
async function update(){
  try {
    const reply=await fetch('/status.json',{cache:'no-store'});
    if(!reply.ok)throw new Error(reply.status);
    const data=await reply.json();
    for(const name of ['astra','usb']){
      const source=data[name];
      document.getElementById(name).textContent=source.error ||
        (source.live ? source.fps.toFixed(1)+' FPS · '+source.size : '等待画面');
    }
  } catch {
    for(const name of ['astra','usb'])document.getElementById(name).textContent='状态连接中断';
  }
}
update();setInterval(update,1000);
</script></html>""".encode()


class Feed:
    def __init__(self, capture, stop, retry=False):
        self.condition = Condition()
        self.stop = stop
        self.jpeg = None
        self.timestamps = deque(maxlen=150)
        self.size = None
        self.sequence = 0
        self.error = None
        self.thread = Thread(target=self.run, args=(capture, retry), daemon=True)

    def run(self, capture, retry):
        while not self.stop.is_set():
            try:
                for jpeg, size in capture(self.stop):
                    with self.condition:
                        if self.error is not None:
                            self.timestamps.clear()
                        self.error = None
                        self.jpeg, self.size = jpeg, size
                        self.sequence += 1
                        self.timestamps.append(time.monotonic())
                        self.condition.notify_all()
            except Exception as exc:
                with self.condition:
                    self.error = str(exc)
                    self.condition.notify_all()
            if not retry or self.stop.wait(3):
                return

    def status(self):
        with self.condition:
            live = (self.error is None and bool(self.timestamps)
                    and time.monotonic() - self.timestamps[-1] < 2)
            fps = 0
            if live and len(self.timestamps) > 1:
                fps = (len(self.timestamps) - 1) / (self.timestamps[-1] - self.timestamps[0])
            return dict(live=live, fps=round(fps, 2), size=self.size,
                        frames=self.sequence, error=self.error)


def astra_frames(stop):
    pipeline, profile = open_color_pipeline(1280, 720, 30)
    exposure = None
    try:
        print(f'Astra+ profile: {profile}', flush=True)
        try:
            exposure = prefer_color_frame_rate(pipeline)
        except Exception as exc:
            print(f'Astra+ exposure setting: {exc}', flush=True)
        while not stop.is_set():
            frames = pipeline.wait_for_frames(200)
            frame = frames.get_color_frame() if frames is not None else None
            if frame is not None:
                source = frame_to_jpeg(frame)
                image = cv2.imdecode(np.frombuffer(source, dtype=np.uint8),
                                     cv2.IMREAD_REDUCED_COLOR_2)
                if image is None:
                    continue
                ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    yield jpeg.tobytes(), f'{image.shape[1]}×{image.shape[0]}'
    finally:
        try:
            restore_color_exposure_priority(pipeline, exposure)
        finally:
            pipeline.stop()


class PreviewHandler(BaseHTTPRequestHandler):
    def reply(self, payload, content_type):
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        self.connection.settimeout(3)
        try:
            if self.path == '/':
                self.reply(PAGE, 'text/html; charset=utf-8')
            elif self.path == '/status.json':
                data = {name: feed.status() for name, feed in self.server.feeds.items()}
                self.reply(json.dumps(data).encode(), 'application/json')
            elif self.path in ('/astra.mjpg', '/usb.mjpg'):
                self.stream(self.server.feeds[self.path[1:-5]])
            else:
                self.send_error(404)
        except (ConnectionError, TimeoutError):
            pass

    def stream(self, feed):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        previous = 0
        while not feed.stop.is_set():
            with feed.condition:
                changed = feed.condition.wait_for(
                    lambda: feed.sequence != previous or feed.error or feed.stop.is_set(),
                    timeout=1)
                if feed.error or feed.stop.is_set():
                    return
                if not changed:
                    continue
                previous, jpeg = feed.sequence, feed.jpeg
            header = (f'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}'
                      f'\r\nX-Frame-Sequence: {previous}\r\n\r\n').encode()
            self.wfile.write(header + jpeg + b'\r\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--usb-device', default=DEFAULT_WEBCAM)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    stop = Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    with ThreadingHTTPServer((args.bind, args.port), PreviewHandler) as server:
        server.feeds = {
            'astra': Feed(astra_frames, stop),
            'usb': Feed(lambda event: usb_frames(event.is_set, args.usb_device), stop, retry=True),
        }
        server.timeout = 0.5
        for feed in server.feeds.values():
            feed.thread.start()
        try:
            while not stop.is_set():
                server.handle_request()
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            for feed in server.feeds.values():
                with feed.condition:
                    feed.condition.notify_all()
                feed.thread.join(timeout=3)


if __name__ == '__main__':
    main()
