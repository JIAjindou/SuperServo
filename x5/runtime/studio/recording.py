"""Widget-only capture. Qt owns the snapshots, a bounded worker feeds ffmpeg."""
import queue
import shutil
import subprocess
import threading
import time
from pathlib import Path
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPainter

FPS = 15

class Recorder:
    def __init__(self, widget, badge):
        self.widget = widget
        self.badge = badge
        self.timer = QTimer(widget)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.capture)
        self.path = None
        self.thread = None

    def start(self, log):
        self.path = Path(log).with_suffix('.mp4')
        self.error = None
        self.frames = queue.Queue(4)
        self.badge.setText('● REC')
        self.badge.setToolTip(str(self.path))
        self.width = 1920
        self.height = 2 * round(self.width * self.widget.height() / self.widget.width() / 2)
        self.started = time.monotonic()
        self.thread = threading.Thread(target=self.encode, name='GUI video')
        self.thread.start()
        self.capture()
        self.timer.start(round(1000/FPS))

    def capture(self):
        if self.error:
            self.stop()
        elif not self.frames.full():
            # Never read the desktop or other applications, even when obscured.
            snap = self.widget.grab().toImage()
            self.frames.put((time.monotonic(),snap,0))

    def raw(self, img):
        img.setDevicePixelRatio(1)
        canvas = QImage(self.width,self.height,QImage.Format_RGB888)
        canvas.fill(Qt.black)
        rect = canvas.rect()
        rect.setSize(img.size().scaled(canvas.size(), Qt.KeepAspectRatio))
        rect.moveCenter(canvas.rect().center())
        painter = QPainter(canvas)
        painter.setRenderHint(QPainter.SmoothPixmapTransform)
        painter.drawImage(rect,img)
        painter.end()
        return bytes(canvas.constBits())

    def encode(self):
        exe = shutil.which('ffmpeg') or '/opt/homebrew/bin/ffmpeg'
        args = [exe,'-nostdin','-loglevel','error','-n','-f','rawvideo',
                '-pix_fmt','rgb24','-s',f'{self.width}x{self.height}',
                '-framerate',str(FPS),'-i','pipe:0','-an','-c:v','libx264',
                '-threads','3','-preset','veryfast','-crf','16','-pix_fmt','yuv420p',
                '-g',str(FPS*2),'-movflags','+frag_keyframe+empty_moov+default_base_moof',
                str(self.path)]
        try:
            with subprocess.Popen(args,stdin=subprocess.PIPE) as proc:
                count = 0
                last = None
                while True:
                    stamp,img,tail = self.frames.get()
                    index = round((stamp-self.started)*FPS)
                    if index < count and not tail:
                        continue
                    current = self.raw(img)
                    while count < index:
                        proc.stdin.write(last or current)
                        count += 1
                    for _ in range(tail or 1):
                        proc.stdin.write(current)
                        count += 1
                    last = current
                    if tail:
                        break
                proc.stdin.close()
                if proc.wait():
                    raise RuntimeError('ffmpeg 编码失败')
        except Exception as exc:
            self.error = str(exc)

    def stop(self, scored=False):
        if not self.thread:
            return
        self.timer.stop()
        if not self.error:
            snap = self.widget.grab().toImage()
            item = (time.monotonic(),snap,2*FPS if scored else 1)
            while self.thread.is_alive():
                try:
                    self.frames.put(item,timeout=.1)
                    break
                except queue.Full:
                    continue
        self.thread.join()
        self.thread = None
        self.badge.setText('录制失败' if self.error else '视频已保存')
        self.badge.setToolTip(self.error or str(self.path))
        if self.error:
            print('录制失败',self.error,flush=True)
