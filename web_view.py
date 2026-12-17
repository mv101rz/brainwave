#!/usr/bin/env python3
"""
Live page of the sorter: camera, ball mask and the ball counters.
ball_sorter.py starts it by itself -> open http://<pi-ip>:8080 while sorting.
The preview never runs the model (the sorter needs the CPU) and only works while
somebody has the page open.
"""
import json
import logging
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

import ball_mask

log = logging.getLogger("sorter")
HERE = os.path.dirname(os.path.abspath(__file__))
NAMES = ("pink", "yellow", "turquoise", "undefined")
FPS = 5
VIEW_W = 960


class Counter:
    """How many balls of every colour passed. Saved in counts.json (survives a restart)."""

    def __init__(self, path=os.path.join(HERE, "counts.json")):
        self.path, self.lock = path, threading.Lock()
        self.counts = dict.fromkeys(NAMES, 0)
        self.recent = deque(maxlen=12)              # newest first: {num, name, colour, reason, t}
        try:
            with open(path) as f:
                saved = json.load(f)
            self.counts.update({k: int(saved[k]) for k in NAMES if k in saved})
        except (OSError, ValueError, TypeError):
            pass

    def _save(self):
        try:
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(self.counts, f)
            os.replace(tmp, self.path)
        except OSError as e:
            log.warning("cannot save the counters: %s", e)

    def add(self, num, name, door, reason=""):
        with self.lock:
            key = name if door >= 0 and name in NAMES else "undefined"
            self.counts[key] += 1
            self.recent.appendleft({"num": num, "name": name, "key": key, "reason": reason, "t": time.time()})
            self._save()

    def to_undefined(self, num):
        """The Arduino answered TOOLATE: that ball really went to the undefined box."""
        with self.lock:
            for b in self.recent:
                if b["num"] == num:
                    if b["key"] != "undefined":
                        self.counts[b["key"]] -= 1
                        self.counts["undefined"] += 1
                        b["key"] = "undefined"
                        b["reason"] += " (too late for its servo)"
                        self._save()
                    return

    def reset(self):
        with self.lock:
            self.counts = dict.fromkeys(NAMES, 0)
            self.recent.clear()
            self._save()

    def snapshot(self):
        with self.lock:
            return {"total": sum(self.counts.values()), **self.counts, "recent": list(self.recent)}


PAGE = """<!DOCTYPE html><html lang="ar" dir="rtl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>BRAINWAVE - عداد الكور</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#11151c;color:#e8ecf3;font-family:"Segoe UI",Tahoma,sans-serif}
header{padding:10px 18px;background:#1a2130;display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}
#counts{display:grid;grid-template-columns:repeat(5,1fr);gap:10px;padding:14px 18px 0}
.c{border-radius:12px;padding:8px;text-align:center;font-size:17px;font-weight:600;color:#000}
.c b{display:block;font-size:52px;line-height:1.1}
main{display:grid;grid-template-columns:2fr 1fr;gap:16px;padding:14px 18px}
img{width:100%;border-radius:8px;background:#000;display:block}
.card{background:#1a2130;border-radius:10px;padding:10px 12px;margin-bottom:12px}
#now{font-size:26px;font-weight:700;text-align:center}
table{width:100%;border-collapse:collapse;font-size:14px}td{padding:4px;border-top:1px solid #2a3346}
.dot{display:inline-block;width:13px;height:13px;border-radius:50%;vertical-align:middle;margin-left:6px}
.s{color:#8d99b0;font-size:12px;direction:ltr;text-align:left}
button{background:#2f6fd1;color:#fff;border:0;border-radius:6px;padding:8px 12px;font:inherit;cursor:pointer}
button.r{background:#a33}#msg{color:#ffd400}
@media(max-width:800px){main{grid-template-columns:1fr}.c b{font-size:30px}.c{font-size:12px}}
</style></head><body>
<header><b>BRAINWAVE: عداد الكور والكاميرا</b><span><span id="msg"></span>
<button onclick="post('/roi/auto','أظبط المربع على السير؟ لازم السير يكون فاضي')">ظبط المربع على السير</button>
<button class="r" onclick="post('/counts/reset','أصفّر العداد؟')">صفّر العداد</button></span></header>
<div id="counts">
<div class="c" style="background:#fff"><b id="total">0</b>الكل</div>
<div class="c" style="background:#ff69b4"><b id="pink">0</b>بينك</div>
<div class="c" style="background:#ffd400"><b id="yellow">0</b>أصفر</div>
<div class="c" style="background:#1fd1c1"><b id="turquoise">0</b>تركواز</div>
<div class="c" style="background:#9aa3b2"><b id="undefined">0</b>غير معروف</div></div>
<main><div><img src="/stream"></div><div>
<div class="card"><div id="now">...</div><div class="s" id="why"></div></div>
<div class="card">الماسك (الأبيض = الكورة)<img src="/maskstream" style="margin-top:6px"></div>
<div class="card">آخر الكور<table id="recent"></table></div></div></main>
<script>
const AR={pink:["بينك","#ff69b4"],yellow:["أصفر","#ffd400"],turquoise:["تركواز","#1fd1c1"],blue:["أزرق","#3b7cff"],
orange:["برتقالي","#ff8c2e"],undefined:["غير معروف","#9aa3b2"],none:["لون مش واضح","#9aa3b2"]};
const $=i=>document.getElementById(i);
async function tick(){try{const s=await(await fetch('/status')).json();
 for(const k of["total","pink","yellow","turquoise","undefined"])$(k).textContent=s.counts[k];
 const b=s.ball;$('now').textContent=b?'تحت الكاميرا: '+(AR[b.colour]||[b.colour])[0]:'السير فاضي';
 $('now').style.color=b?(AR[b.colour]||[,'#fff'])[1]:'#8d99b0';
 $('why').textContent=b?`share ${(b.share*100).toFixed(0)}%  angle ${b.angle.toFixed(0)}  round ${b.circ.toFixed(2)}`:'';
 const t=$('recent');t.textContent='';for(const r of s.counts.recent){const tr=t.insertRow(),a=AR[r.key]||[r.key,'#999'];
  const d=document.createElement('span');d.className='dot';d.style.background=a[1];const c=tr.insertCell();c.append(d,'#'+r.num+' '+a[0]);
  const w=tr.insertCell();w.className='s';w.textContent=r.reason.slice(0,70);}
 if($('msg').dataset.lost){$('msg').textContent='';$('msg').dataset.lost='';}
}catch(e){$('msg').textContent='الاتصال بالباي مقطوع ';$('msg').dataset.lost='1';}setTimeout(tick,400);}
async function post(u,q){if(!confirm(q))return;const r=await(await fetch(u,{method:'POST'})).json();$('msg').textContent=r.msg+' ';}
tick();</script></body></html>"""


class WebView:
    def __init__(self, bs, cam, counter, port):
        self.bs, self.cam, self.counter = bs, cam, counter
        self.on_reset = lambda: None                # set by run(): also resets the LCD
        self.lock = threading.Lock()
        self.jpg = self.mask = self.ball = None
        self.last_client = 0.0
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, body, ctype):
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _json(self, obj):
                self._send(json.dumps(obj).encode(), "application/json")

            def do_GET(self):
                view.last_client = time.time()
                try:
                    if self.path == "/":
                        self._send(PAGE.encode(), "text/html; charset=utf-8")
                    elif self.path == "/status":
                        self._json({"counts": view.counter.snapshot(), "ball": view.ball})
                    elif self.path in ("/stream", "/maskstream"):
                        self.send_response(200)
                        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                        self.end_headers()
                        while True:
                            view.last_client = time.time()
                            with view.lock:
                                data = view.jpg if self.path == "/stream" else view.mask
                            if data:
                                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n")
                            time.sleep(1.0 / FPS)
                    else:
                        self.send_error(404)
                except OSError:                     # browser closed the page
                    pass

            def do_POST(self):
                # only our own page may press the buttons (not another web site)
                origin = self.headers.get("Origin")
                if origin and origin.split("//")[-1] != self.headers.get("Host"):
                    self.send_error(403)
                    return
                if self.path == "/counts/reset":
                    view.counter.reset()
                    view.on_reset()
                    self._json({"msg": "العداد اتصفّر"})
                elif self.path == "/roi/auto":
                    frame = view.cam.frame_after(time.monotonic(), timeout=2.0)
                    roi = None if frame is None else view.bs.detect_belt_roi(frame)
                    if roi:
                        view.bs.save_roi(roi)
                    self._json({"msg": "المربع اتظبط" if roi else "السير مش مالي الصورة كفاية، عدّل الكاميرا وجرب تاني"})
                else:
                    self.send_error(404)

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        threading.Thread(target=self._loop, daemon=True).start()
        log.info("live page on http://<pi-ip>:%d", port)

    def _loop(self):
        while True:
            if time.time() - self.last_client > 5:
                time.sleep(0.3)
                continue
            try:
                self._draw()
            except Exception as e:                  # the page must never stop the sorter
                log.warning("live page: %s", e)
                time.sleep(1)
            time.sleep(1.0 / FPS)

    def _draw(self):
        frame = self.cam.frame_after(time.monotonic(), timeout=1.0)
        if frame is None:
            return
        x1, y1, x2, y2 = self.bs.roi_box(frame)
        gains = self.bs.auto_white_balance(frame) if self.bs.WB_AUTO else self.bs.WB_GAINS
        k = VIEW_W / frame.shape[1]
        view = cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
        if gains is not None:
            view = np.clip(view.astype(np.float32) * np.asarray(gains, np.float32), 0, 255).astype(np.uint8)
        x1, y1, x2, y2 = (int(v * k) for v in (x1, y1, x2, y2))
        ball, mask = ball_mask.find(view[y1:y2, x1:x2])
        if ball is not None:
            cv2.drawContours(view, [ball.contour + np.array([x1, y1])], -1, (0, 255, 0), 3)
        cv2.rectangle(view, (x1, y1), (x2 - 1, y2 - 1), (255, 255, 255), 2)
        ok1, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])
        ok2, m = cv2.imencode(".jpg", cv2.resize(mask, None, fx=0.5, fy=0.5))
        with self.lock:
            if ok1 and ok2:
                self.jpg, self.mask = jpg.tobytes(), m.tobytes()
            self.ball = None if ball is None else {
                "colour": ball.colour if ball.share >= 0.5 else "none", "share": ball.share,
                "angle": ball.angle, "circ": ball.circ, "whole": ball.whole}
