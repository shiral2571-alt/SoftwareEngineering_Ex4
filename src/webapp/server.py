"""Phone web app: one page with the live view, Start / Stop and the speed limit (SRS FR-20 .. FR-24).

Routes:
  GET  /             the page
  GET  /video        live overlay video (MJPEG, shown in an <img>)
  GET  /status       JSON status; the page polls it, which also tells the server the phone is still there
  POST /api/start    start driving (and recording)
  POST /api/stop     stop the car
  POST /api/speed    {"limit": 0..100}  speed limit in %
  POST /api/restart  simulator: new random start position
"""

from __future__ import annotations

from flask import Flask, Response, jsonify, request

from src.webapp.session import DriveSession

PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1">
<title>The Amazing Race</title>
<style>
  :root { --bg:#111418; --card:#1c2128; --text:#e8eaed; --dim:#9aa0a6; --go:#1e9e4a; --stop:#d93025; --accent:#f9c80e; }
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
  body { margin:0; background:var(--bg); color:var(--text); font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; }
  header { display:flex; align-items:center; justify-content:space-between; padding:10px 14px; }
  h1 { font-size:18px; margin:0; }
  .badge { font-size:12px; padding:4px 8px; border-radius:999px; background:var(--card); color:var(--dim); }
  .dot { display:inline-block; width:9px; height:9px; border-radius:50%; background:var(--dim); margin-right:6px; }
  .dot.ok { background:var(--go); } .dot.bad { background:var(--stop); }
  main { max-width:720px; margin:0 auto; padding:0 12px 24px; }
  .video { width:100%; aspect-ratio:16/9; background:#000; border-radius:12px; overflow:hidden; }
  .video img { width:100%; height:100%; object-fit:contain; display:block; }
  .state { margin:12px 0 6px; font-size:28px; font-weight:700; text-align:center; }
  .state.driving { color:var(--go); } .state.stopped { color:var(--dim); }
  .note { min-height:22px; text-align:center; color:var(--accent); font-weight:600; }
  .grid { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; margin:10px 0; }
  .stat { background:var(--card); border-radius:10px; padding:8px; text-align:center; }
  .stat b { display:block; font-size:22px; } .stat span { font-size:12px; color:var(--dim); }
  .buttons { display:grid; grid-template-columns:1fr 1fr; gap:10px; margin-top:8px; }
  button { border:0; border-radius:14px; font-size:22px; font-weight:800; padding:22px 0; color:white; cursor:pointer; }
  button:active { transform:scale(0.98); }
  #start { background:var(--go); } #stop { background:var(--stop); }
  button:disabled { opacity:0.35; }
  .row { display:flex; gap:8px; margin-top:12px; }
  .row button { flex:1; min-width:0; font-size:16px; padding:14px 0; background:var(--card); color:var(--text); border:2px solid transparent; }
  .row button.on { border-color:var(--accent); }
  .label { color:var(--dim); font-size:13px; margin-top:14px; }
  #restart { width:100%; margin-top:12px; font-size:16px; padding:14px 0; background:var(--card); color:var(--text); }
  .banner { display:none; background:var(--stop); color:white; text-align:center; padding:8px; font-weight:700; }
  footer { color:var(--dim); font-size:12px; margin-top:16px; word-break:break-all; }
</style>
</head>
<body>
<div class="banner" id="banner">No connection to the laptop</div>
<header>
  <h1>The Amazing Race</h1>
  <span class="badge"><span class="dot" id="dot"></span><span id="backend">...</span></span>
</header>
<main>
  <div class="video"><img id="video" src="/video" alt="live view"></div>
  <div class="state stopped" id="state">STOPPED</div>
  <div class="note" id="note"></div>
  <div class="grid">
    <div class="stat"><b id="wheel">50%</b><span>Wheel</span></div>
    <div class="stat"><b id="speed">0%</b><span>Speed</span></div>
    <div class="stat"><b id="time">0.0s</b><span>Time</span></div>
  </div>
  <div class="buttons">
    <button id="start">START</button>
    <button id="stop">STOP</button>
  </div>
  <div class="label" id="limitLabel">Speed limit</div>
  <div class="row" id="limits">
    <button id="minus">&minus;</button>
    <button data-limit="30">Slow</button>
    <button data-limit="45">Normal</button>
    <button data-limit="60">Fast</button>
    <button id="plus">+</button>
  </div>
  <button id="restart" style="display:none">New start position (simulator)</button>
  <footer>
    <div id="laps"></div>
    <div id="rec"></div>
    <div>Keep this page open while driving: if the phone disconnects, the car stops.</div>
  </footer>
</main>
<script>
const $ = id => document.getElementById(id);
async function post(url, body) {
  try {
    await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify(body||{})});
  } catch (e) {}
  poll();
}
$('start').onclick = () => post('/api/start');
$('stop').onclick = () => post('/api/stop');
$('restart').onclick = () => post('/api/restart');
document.querySelectorAll('#limits button[data-limit]').forEach(b =>
  b.onclick = () => post('/api/speed', {limit: Number(b.dataset.limit)}));
let limitNow = 60;
$('minus').onclick = () => post('/api/speed', {limit: Math.max(10, limitNow - 10)});
$('plus').onclick = () => post('/api/speed', {limit: Math.min(100, limitNow + 10)});

let failures = 0;
async function poll() {
  try {
    const r = await fetch('/status', {cache:'no-store'});
    const s = await r.json();
    failures = 0;
    $('banner').style.display = 'none';
    $('dot').className = 'dot ' + (s.video_ok ? 'ok' : 'bad');
    $('backend').textContent = s.backend.toUpperCase();
    $('state').textContent = s.driving ? 'DRIVING' : 'STOPPED';
    $('state').className = 'state ' + (s.driving ? 'driving' : 'stopped');
    $('note').textContent = s.video_ok ? (s.note || (s.mode === 'lost' ? 'no line in view' : '')) : 'NO VIDEO';
    $('wheel').textContent = Math.round(s.wheel) + '%';
    $('speed').textContent = Math.round(s.speed) + '%';
    $('time').textContent = s.driving_time.toFixed(1) + 's';
    $('start').disabled = s.driving;
    limitNow = Math.round(s.speed_limit);
    document.querySelectorAll('#limits button[data-limit]').forEach(b =>
      b.classList.toggle('on', Number(b.dataset.limit) === limitNow));
    $('limitLabel').textContent = 'Speed limit: ' + limitNow + '%';
    $('restart').style.display = s.backend === 'simulator' ? 'block' : 'none';
    const x = s.extra || {};
    $('laps').textContent = ('laps' in x) ? `Laps: ${x.laps}` + (x.lap_times.length ? `  (${x.lap_times.join('s, ')}s)` : '')
                                            + (x.off_road ? '  OFF ROAD' : '') : '';
    $('rec').textContent = s.recording ? 'Recording: ' + s.recording : '';
  } catch (e) {
    if (++failures > 3) { $('banner').style.display = 'block'; $('dot').className = 'dot bad'; }
  }
}
setInterval(poll, 300);
poll();
// reconnect the video if the stream drops
$('video').onerror = () => setTimeout(() => { $('video').src = '/video?' + Date.now(); }, 1000);
</script>
</body>
</html>
"""


def create_app(session: DriveSession) -> Flask:
    app = Flask(__name__)

    @app.get("/")
    def index():
        return Response(PAGE, mimetype="text/html")

    @app.get("/status")
    def status():
        session.client_seen()
        return jsonify(session.snapshot())

    @app.get("/video")
    def video():
        def frames():
            last = -1
            while True:
                last, jpeg = session.wait_jpeg(last, timeout=1.0)
                if jpeg is None:
                    continue
                yield b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n"

        return Response(frames(), mimetype="multipart/x-mixed-replace; boundary=frame",
                        headers={"Cache-Control": "no-store"})

    @app.post("/api/start")
    def start():
        session.client_seen()
        session.start()
        return jsonify(ok=True)

    @app.post("/api/stop")
    def stop():
        session.stop()
        return jsonify(ok=True)

    @app.post("/api/speed")
    def speed():
        data = request.get_json(silent=True) or {}
        try:
            session.set_speed_limit(float(data.get("limit")))
        except (TypeError, ValueError):
            return jsonify(ok=False, error="limit must be a number 0..100"), 400
        return jsonify(ok=True)

    @app.post("/api/restart")
    def restart():
        session.restart()
        return jsonify(ok=True)

    return app
