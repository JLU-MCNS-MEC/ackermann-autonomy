#!/usr/bin/env python3
"""Host PC Real-Time Web Visualizer v2:
   - AX7020 PS+PL FPGA LiDAR 3D ROI & 3-Sector Obstacle Detection
   - Live Orbbec Gemini RGB Camera (/dev/video0)
   - Interactive Sliders to Dynamically Update FPGA 3D ROI Registers (0x43C0_0008..10)
"""
import base64
import json
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import serial

PORT = 8080
SERIAL_DEV = "/dev/ttyUSB0"
BAUD = 921600

latest_lock = threading.Lock()
ser_lock = threading.Lock()
ser_handle = None

latest_frame = {
    "seq": 0, "total": 0, "roi": 0, "min": 65535,
    "left": 65535, "center": 65535, "right": 65535, "leds": 0,
    "roi_box": [150, 4000, -1000, 1000, -300, 1500],
    "fps": 0.0, "cam_fps": 0.0, "cam_seq": 0, "ts": 0.0,
    "bg": [], "roi_pts": [], "status": "connecting"
}
latest_jpeg = b""

def decode_xy(b64_str):
    if not b64_str:
        return []
    raw = base64.b64decode(b64_str)
    n = len(raw) // 4
    return [list(struct.unpack_from("<hh", raw, i * 4)) for i in range(n)]

def send_roi_to_fpga(vals):
    global ser_handle
    cmd = ("ROI,%d,%d,%d,%d,%d,%d\n" % tuple(vals)).encode()
    with ser_lock:
        if ser_handle is not None and ser_handle.is_open:
            ser_handle.write(cmd)
            ser_handle.flush()
            return True
    return False

def serial_reader():
    global latest_frame, latest_jpeg, ser_handle
    last_t = time.time()
    last_cam_t = time.time()
    fps_ema = 0.0
    cam_fps_ema = 0.0
    while True:
        try:
            s = serial.Serial(SERIAL_DEV, BAUD, timeout=1.0)
            with ser_lock:
                ser_handle = s
            with latest_lock:
                latest_frame["status"] = "connected"
            try:
                while True:
                    line = s.readline()
                    if not line:
                        continue
                    txt = line.decode("utf-8", "ignore").strip()
                    jidx = txt.find("@@J,")
                    if jidx >= 0:
                        parts = txt[jidx + 4:].split(",", 1)
                        if len(parts) == 2:
                            try:
                                cseq = int(parts[0])
                                jpg = base64.b64decode(parts[1])
                                # Require BOTH JPEG SOI (FFD8) and EOI (FFD9) so half-frames are never shown
                                if len(jpg) > 100 and jpg[:2] == b"\xff\xd8" and b"\xff\xd9" in jpg[-16:]:
                                    now_c = time.time()
                                    dtc = max(now_c - last_cam_t, 1e-3)
                                    last_cam_t = now_c
                                    cam_fps_ema = (1.0 / dtc) if cam_fps_ema == 0 else (0.7 * cam_fps_ema + 0.3 / dtc)
                                    with latest_lock:
                                        latest_jpeg = jpg
                                        latest_frame["cam_seq"] = cseq
                                        latest_frame["cam_fps"] = round(cam_fps_ema, 1)
                            except Exception:
                                pass
                        continue
                    fidx = txt.find("@@F,")
                    if fidx < 0:
                        continue
                    parts = txt[fidx + 4:].split(",")
                    if len(parts) < 16:
                        continue
                    try:
                        nums = [int(x) for x in parts[:14]]
                        seq, tot, rcnt, dmin, dl, dc, dr, leds = nums[:8]
                        roi_box = nums[8:14]
                        bg_pts = decode_xy(parts[14])
                        roi_pts = decode_xy(parts[15])
                    except Exception:
                        continue
                    now = time.time()
                    dt = max(now - last_t, 1e-3)
                    last_t = now
                    fps_ema = (1.0 / dt) if fps_ema == 0 else (0.7 * fps_ema + 0.3 / dt)
                    with latest_lock:
                        cseq = latest_frame["cam_seq"]
                        cfps = latest_frame["cam_fps"]
                        latest_frame = {
                            "seq": seq, "total": tot, "roi": rcnt, "min": dmin,
                            "left": dl, "center": dc, "right": dr, "leds": leds,
                            "roi_box": roi_box, "fps": round(fps_ema, 1),
                            "cam_fps": cfps, "cam_seq": cseq, "ts": now,
                            "bg": bg_pts, "roi_pts": roi_pts, "status": "live"
                        }
            finally:
                with ser_lock:
                    ser_handle = None
                s.close()
        except Exception as e:
            with latest_lock:
                latest_frame["status"] = f"uart error: {e}"
            time.sleep(1.0)

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>AX7020 PS+PL FPGA 实时多传感器融合控制台</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0f1219; color: #e6ecf5; font-family: -apple-system, "Segoe UI", Roboto, sans-serif; padding: 14px; }
  .header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; }
  .title { font-size: 19px; font-weight: 700; color: #fff; }
  .badge { padding: 4px 12px; border-radius: 999px; font-size: 13px; font-weight: 600; background: #1e293b; color: #38bdf8; }
  .badge.live { background: #064e3b; color: #34d399; }
  .cards { display: grid; grid-template-columns: repeat(6, 1fr); gap: 10px; margin-bottom: 12px; }
  .card { background: #181d29; border: 1px solid #2b3448; border-radius: 10px; padding: 10px 12px; }
  .card .lbl { font-size: 11px; color: #94a3b8; margin-bottom: 4px; }
  .card .val { font-size: 20px; font-weight: 700; font-variant-numeric: tabular-nums; }
  .card.danger { border-color: #ef4444; background: #2a1419; }
  .card.danger .val { color: #f87171; }
  .main-grid { display: grid; grid-template-columns: 1fr 1fr 380px; gap: 12px; }
  .panel { background: #181d29; border: 1px solid #2b3448; border-radius: 12px; padding: 11px; display: flex; flex-direction: column; }
  .panel h3 { font-size: 13px; color: #cbd5e1; margin-bottom: 8px; display: flex; justify-content: space-between; }
  canvas { width: 100%; height: 480px; background: #111621; border-radius: 8px; display: block; }
  .cam-wrap { background: #111621; border-radius: 8px; overflow: hidden; display: flex; align-items: center; justify-content: center; height: 240px; margin-bottom: 10px; border: 1px solid #263042; }
  #cam_img { width: 100%; height: 100%; object-fit: contain; display: block; }
  .roi-ctrl { display: flex; flex-direction: column; gap: 7px; font-size: 12px; }
  .sl-row { display: grid; grid-template-columns: 58px 1fr 56px; align-items: center; gap: 8px; }
  .sl-row input[type=range] { accent-color: #38bdf8; cursor: pointer; }
  .sl-row .num { text-align: right; font-family: monospace; color: #38bdf8; }
  .btn-row { display: flex; gap: 8px; margin-top: 6px; }
  button { flex: 1; padding: 7px 10px; border: none; border-radius: 7px; font-size: 12px; font-weight: 600; cursor: pointer; background: #0284c7; color: #fff; }
  button.sec { background: #334155; color: #e2e8f0; }
  button:hover { opacity: 0.9; }
  .leds { display: flex; gap: 8px; align-items: center; }
  .led { width: 19px; height: 19px; border-radius: 50%; background: #2b3448; border: 2px solid #475569; }
  .led.on { background: #22c55e; box-shadow: 0 0 10px #22c55e; border-color: #86efac; }
  .led.danger { background: #ef4444; box-shadow: 0 0 12px #ef4444; border-color: #fca5a5; }
  .legend { margin-top: 10px; font-size: 12px; color: #94a3b8; display: flex; gap: 16px; flex-wrap: wrap; }
  .dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 5px; }
</style>
</head>
<body>
  <div class="header">
    <div class="title">AX7020 Zynq PS+PL FPGA 实时多传感器融合控制台（Mid-360s + 奥比中光 Gemini）</div>
    <div><span id="status" class="badge">连接中...</span></div>
  </div>
  <div class="cards">
    <div class="card"><div class="lbl">总点数 / 刷新率</div><div class="val" id="c_tot">--</div></div>
    <div class="card"><div class="lbl">FPGA ROI 命中点数</div><div class="val" id="c_roi" style="color:#38bdf8">--</div></div>
    <div class="card" id="box_min"><div class="lbl">全局最近障碍 (FPGA)</div><div class="val" id="c_min">--</div></div>
    <div class="card"><div class="lbl">左扇区 LEFT (Y&gt;0.3m)</div><div class="val" id="c_left">--</div></div>
    <div class="card" id="box_cent"><div class="lbl">正中 CENTER (±0.3m)</div><div class="val" id="c_cent">--</div></div>
    <div class="card">
      <div class="lbl">右扇区 / AX7020 PL LEDs</div>
      <div style="display:flex;justify-content:space-between;align-items:center">
        <span class="val" id="c_right" style="font-size:17px">--</span>
        <div class="leds"><div class="led" id="l0"></div><div class="led" id="l1"></div><div class="led" id="l2"></div><div class="led" id="l3"></div></div>
      </div>
    </div>
  </div>
  <div class="main-grid">
    <div class="panel">
      <h3><span>BEFORE: Mid-360s 原始 360° 俯视图</span><span style="color:#64748b">X[-3..5m] Y[-4..4m]</span></h3>
      <canvas id="cv_raw" width="640" height="520"></canvas>
    </div>
    <div class="panel">
      <h3><span>AFTER: FPGA 3D ROI 硬件滤波 + 三扇区测距</span><span id="roi_lbl" style="color:#38bdf8">ROI</span></h3>
      <canvas id="cv_roi" width="640" height="520"></canvas>
    </div>
    <div class="panel">
      <h3><span>奥比中光 Gemini 实时 RGB</span><span id="cam_lbl" style="color:#34d399">等待图像...</span></h3>
      <div class="cam-wrap"><img id="cam_img" alt="Gemini RGB"></div>
      <h3><span>FPGA 硬件 3D ROI 动态调节（实时写寄存器）</span></h3>
      <div class="roi-ctrl">
        <div class="sl-row"><span>X_MIN</span><input id="r_xmin" type="range" min="0" max="3000" step="50" value="150"><span class="num" id="v_xmin">150</span></div>
        <div class="sl-row"><span>X_MAX</span><input id="r_xmax" type="range" min="500" max="5000" step="50" value="4000"><span class="num" id="v_xmax">4000</span></div>
        <div class="sl-row"><span>Y_MIN</span><input id="r_ymin" type="range" min="-3000" max="0" step="50" value="-1000"><span class="num" id="v_ymin">-1000</span></div>
        <div class="sl-row"><span>Y_MAX</span><input id="r_ymax" type="range" min="0" max="3000" step="50" value="1000"><span class="num" id="v_ymax">1000</span></div>
        <div class="sl-row"><span>Z_MIN</span><input id="r_zmin" type="range" min="-1500" max="500" step="50" value="-300"><span class="num" id="v_zmin">-300</span></div>
        <div class="sl-row"><span>Z_MAX</span><input id="r_zmax" type="range" min="0" max="2500" step="50" value="1500"><span class="num" id="v_zmax">1500</span></div>
        <div class="btn-row">
          <button onclick="applyRoi()">写入 FPGA ROI 寄存器</button>
          <button class="sec" onclick="resetRoi()">恢复默认</button>
        </div>
      </div>
    </div>
  </div>
  <div class="legend">
    <span><i class="dot" style="background:#ef4444"></i>&lt; 0.5m 危险(4灯快闪)</span>
    <span><i class="dot" style="background:#f97316"></i>0.5 ~ 1.0m 警告(3灯)</span>
    <span><i class="dot" style="background:#eab308"></i>1.0 ~ 2.0m 接近(2灯)</span>
    <span><i class="dot" style="background:#22c55e"></i>2.0 ~ 3.5m 安全(1灯)</span>
    <span><i class="dot" style="background:#64748b"></i>ROI 外已滤除点云</span>
  </div>
<script>
const cvRaw = document.getElementById('cv_raw'), ctxRaw = cvRaw.getContext('2d');
const cvRoi = document.getElementById('cv_roi'), ctxRoi = cvRoi.getContext('2d');
const fmt = v => (v >= 65535 ? '---' : (v < 1000 ? v + ' mm' : (v/1000).toFixed(2) + ' m'));
let lastCamSeq = -1;
let camLoading = false;
let roiTimer = null;

const slIds = ['xmin','xmax','ymin','ymax','zmin','zmax'];
for (const k of slIds) {
  const el = document.getElementById('r_' + k);
  el.addEventListener('input', () => {
    document.getElementById('v_' + k).textContent = el.value;
    clearTimeout(roiTimer);
    roiTimer = setTimeout(applyRoi, 180);
  });
}

async function applyRoi() {
  let vals = slIds.map(k => parseInt(document.getElementById('r_' + k).value, 10));
  if (vals[0] > vals[1]) vals[0] = vals[1];
  if (vals[2] > vals[3]) vals[2] = vals[3];
  if (vals[4] > vals[5]) vals[4] = vals[5];
  await fetch('/api/roi', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({roi: vals})
  });
}

function resetRoi() {
  const defs = [150, 4000, -1000, 1000, -300, 1500];
  slIds.forEach((k, i) => {
    document.getElementById('r_' + k).value = defs[i];
    document.getElementById('v_' + k).textContent = defs[i];
  });
  applyRoi();
}

function distColor(x, y) {
  const ax = Math.abs(x), ay = Math.abs(y);
  const d = Math.max(ax, ay) + (Math.min(ax, ay) >> 1);
  if (d < 500) return '#ef4444';
  if (d < 1000) return '#f97316';
  if (d < 2000) return '#eab308';
  return '#22c55e';
}

function drawGrid(ctx, W, H, xr, yr, box) {
  const toPx = (wx, wy) => [
    W * (yr[1] - wy) / (yr[1] - yr[0]),
    H - H * (wx - xr[0]) / (xr[1] - xr[0])
  ];
  ctx.clearRect(0, 0, W, H);
  ctx.strokeStyle = '#1e2636'; ctx.lineWidth = 1;
  ctx.fillStyle = '#64748b'; ctx.font = '11px monospace';
  for (let gx = Math.ceil(xr[0]/1000)*1000; gx <= xr[1]; gx += 1000) {
    const [, py] = toPx(gx, 0);
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(W, py); ctx.stroke();
    ctx.fillText((gx/1000) + 'm', 6, py - 4);
  }
  for (let gy = Math.ceil(yr[0]/1000)*1000; gy <= yr[1]; gy += 1000) {
    const [px] = toPx(0, gy);
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, H); ctx.stroke();
  }
  // Dynamic FPGA ROI box
  const [xmin, xmax, ymin, ymax] = box;
  const [x1, y1] = toPx(xmax, ymax), [x2, y2] = toPx(xmin, ymin);
  ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 2;
  ctx.strokeRect(x1, y1, x2 - x1, y2 - y1);
  // Sector lines Y=+300, Y=-300 inside ROI
  ctx.strokeStyle = 'rgba(56,189,248,0.45)'; ctx.lineWidth = 1; ctx.setLineDash([5, 5]);
  for (const sy of [300, -300]) {
    if (sy > ymin && sy < ymax) {
      const [a, b] = toPx(xmin, sy), [c, d] = toPx(xmax, sy);
      ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(c, d); ctx.stroke();
    }
  }
  ctx.setLineDash([]);
  const [ox, oy] = toPx(0, 0);
  ctx.fillStyle = '#ffffff';
  ctx.beginPath(); ctx.arc(ox, oy, 5, 0, Math.PI*2); ctx.fill();
  ctx.fillText('Mid-360s', ox + 8, oy + 4);
  return toPx;
}

function render(d) {
  const st = document.getElementById('status');
  st.textContent = d.status === 'live' ? `LIVE · ${d.fps} FPS · 帧 #${d.seq}` : d.status;
  st.className = 'badge' + (d.status === 'live' ? ' live' : '');

  document.getElementById('c_tot').textContent = `${d.total} (${d.fps}Hz)`;
  document.getElementById('c_roi').textContent = d.roi;
  document.getElementById('c_min').textContent = fmt(d.min);
  document.getElementById('c_left').textContent = fmt(d.left);
  document.getElementById('c_cent').textContent = fmt(d.center);
  document.getElementById('c_right').textContent = fmt(d.right);

  const b = d.roi_box || [150,4000,-1000,1000,-300,1500];
  document.getElementById('roi_lbl').textContent = `X[${b[0]}..${b[1]}] Y[${b[2]}..${b[3]}] Z[${b[4]}..${b[5]}]`;

  document.getElementById('box_min').className = 'card' + (d.min < 500 ? ' danger' : '');
  document.getElementById('box_cent').className = 'card' + (d.center < 500 ? ' danger' : '');

  for (let i = 0; i < 4; i++) {
    const el = document.getElementById('l' + i);
    const on = (d.leds >> i) & 1;
    el.className = 'led' + (on ? (d.min < 500 ? ' danger' : ' on') : '');
  }

  if (d.cam_seq > 0 && d.cam_seq !== lastCamSeq && !camLoading) {
    const nextSeq = d.cam_seq;
    camLoading = true;
    const tmp = new Image();
    tmp.onload = () => {
      document.getElementById('cam_img').src = tmp.src;
      lastCamSeq = nextSeq;
      camLoading = false;
      document.getElementById('cam_lbl').textContent = `LIVE · ${d.cam_fps} FPS · 帧 #${nextSeq}`;
    };
    tmp.onerror = () => { camLoading = false; };
    tmp.src = '/api/cam.jpg?s=' + nextSeq;
  }

  const toRaw = drawGrid(ctxRaw, cvRaw.width, cvRaw.height, [-3000, 5000], [-4000, 4000], b);
  ctxRaw.fillStyle = '#64748b';
  for (const [x, y] of d.bg) {
    const [px, py] = toRaw(x, y);
    ctxRaw.fillRect(px - 1, py - 1, 2.5, 2.5);
  }
  ctxRaw.fillStyle = '#38bdf8';
  for (const [x, y] of d.roi_pts) {
    const [px, py] = toRaw(x, y);
    ctxRaw.fillRect(px - 1.5, py - 1.5, 3, 3);
  }

  const toRoi = drawGrid(ctxRoi, cvRoi.width, cvRoi.height, [-200, Math.max(4300, b[1]+300)], [Math.min(-1400, b[2]-300), Math.max(1400, b[3]+300)], b);
  let bestL = null, bestC = null, bestR = null;
  for (const [x, y] of d.roi_pts) {
    const [px, py] = toRoi(x, y);
    ctxRoi.fillStyle = distColor(x, y);
    ctxRoi.beginPath(); ctxRoi.arc(px, py, 3, 0, Math.PI*2); ctxRoi.fill();
    const dd = Math.max(Math.abs(x), Math.abs(y)) + (Math.min(Math.abs(x), Math.abs(y)) >> 1);
    if (y > 300) { if (!bestL || dd < bestL.d) bestL = {px, py, d: dd}; }
    else if (y < -300) { if (!bestR || dd < bestR.d) bestR = {px, py, d: dd}; }
    else { if (!bestC || dd < bestC.d) bestC = {px, py, d: dd}; }
  }
  for (const [lbl, pt, col, exact] of [
    ['L', bestL, '#38bdf8', d.left],
    ['C', bestC, '#f87171', d.center],
    ['R', bestR, '#e879f9', d.right]
  ]) {
    if (!pt || exact >= 65535) continue;
    ctxRoi.strokeStyle = col; ctxRoi.lineWidth = 2.5;
    ctxRoi.beginPath(); ctxRoi.arc(pt.px, pt.py, 9, 0, Math.PI*2); ctxRoi.stroke();
    ctxRoi.fillStyle = col; ctxRoi.font = 'bold 13px monospace';
    ctxRoi.fillText(`${lbl}:${exact}mm`, pt.px + 12, pt.py + 4);
  }
}

async function poll() {
  try {
    const r = await fetch('/api/frame');
    if (r.ok) render(await r.json());
  } catch (e) {}
  setTimeout(poll, 70);
}
poll();
</script>
</body>
</html>
"""

class Handler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass
    def do_GET(self):
        if self.path == "/api/frame":
            with latest_lock:
                body = json.dumps(latest_frame).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/api/cam.jpg"):
            with latest_lock:
                jpg = latest_jpeg
            if jpg:
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
            else:
                self.send_response(204)
                self.end_headers()
        else:
            body = HTML_PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(body)
    def do_POST(self):
        if self.path == "/api/roi":
            ln = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(ln)
            try:
                vals = json.loads(raw.decode())["roi"]
                ok = (len(vals) == 6) and send_roi_to_fpga([int(v) for v in vals])
                self.send_response(200 if ok else 503)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps({"ok": ok}).encode())
            except Exception as e:
                self.send_response(400)
                self.end_headers()
                self.wfile.write(str(e).encode())
        else:
            self.send_response(404)
            self.end_headers()

if __name__ == "__main__":
    t = threading.Thread(target=serial_reader, daemon=True)
    t.start()
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print(f"AX7020 LiDAR+Gemini Web Visualizer v2 running at http://127.0.0.1:{PORT}", flush=True)
    srv.serve_forever()
