#!/usr/bin/env python3
"""
RaspTank2 — live RPLIDAR C1 viewer.

Reads the lidar directly over serial and serves a live top-down view to your
browser. Standalone: it does not touch the firmware and the firmware does not
touch the lidar, so the rasptank service can keep running.

    python3 lidar_view.py                 # then open http://<pi-ip>:8090
    python3 lidar_view.py --demo          # fake room, no lidar needed
    python3 lidar_view.py --record scans.jsonl

Needs pyserial:  sudo apt install python3-serial

What the page shows
  - every point of the latest rotation, robot at the centre, forward up
  - distance rings, nearest obstacle and its bearing
  - BLIND SECTORS: angles that returned nothing across the last few seconds.
    In a room with walls all round, a blind sector means something on the
    robot is in the beam (task T-003). Glass, mirrors and black matt surfaces
    can also return nothing, so check what is actually there.
  - points closer than --self-cm drawn in orange: those are almost certainly
    the robot's own mast, camera or wiring
  - a "forward offset" slider: turn it until the view's up matches the
    robot's real forward. That number is part of task T-004.

Protocol notes (Slamtec standard scan, which the C1 supports)
  request            A5 <cmd>
  scan descriptor    A5 5A 05 00 00 40 81
  each sample        5 bytes
      b0  bit0 = S (start of new rotation), bit1 = !S, bits2-7 = quality
      b1  bit0 = C (always 1), bits1-7 = angle_q6 low bits
      b2  angle_q6 high bits              angle   = angle_q6 / 64   degrees
      b3 b4  distance_q2, little endian   distance = distance_q2 / 4  mm
  The S/!S and C bits are the only framing there is, so a sample that fails
  them means we are misaligned and slide forward one byte.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import random
import shutil
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

BAUD = 460800                  # RPLIDAR C1
CMD_STOP = 0x25
CMD_RESET = 0x40
CMD_SCAN = 0x20
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52
CMD_MOTOR_SPEED = 0xA8         # S/C-series motor control; only used as a fallback

SCAN_DESCRIPTOR = bytes([0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81])
HEALTH_NAMES = {0: "good", 1: "warning", 2: "error"}


# ---------------------------------------------------------------- parsing
def parse_sample(b: bytes) -> tuple[bool, int, float, float] | None:
    """One 5-byte sample -> (start, quality, angle_deg, distance_mm), or None
    if the framing bits say this is not a sample boundary."""
    s = b[0] & 0x01
    not_s = (b[0] >> 1) & 0x01
    check = b[1] & 0x01
    if s == not_s or check != 1:
        return None
    quality = b[0] >> 2
    angle = (((b[1] >> 1) | (b[2] << 7)) / 64.0) % 360.0
    distance = (b[3] | (b[4] << 8)) / 4.0
    return bool(s), quality, angle, distance


class SampleParser:
    """Turns an arbitrary byte stream into complete rotations."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.current: list[tuple[float, float, int]] = []
        self.resyncs = 0

    def feed(self, data: bytes) -> list[list[tuple[float, float, int]]]:
        self.buffer.extend(data)
        finished = []
        i = 0
        buf = self.buffer
        while len(buf) - i >= 5:
            sample = parse_sample(buf[i:i + 5])
            if sample is None:
                i += 1
                self.resyncs += 1
                continue
            start, quality, angle, distance = sample
            if start and self.current:
                finished.append(self.current)
                self.current = []
            self.current.append((angle, distance, quality))
            i += 5
        del buf[:i]
        return finished


# ---------------------------------------------------------------- sources
class Lidar:
    """Real hardware on a serial port."""

    def __init__(self, port: str) -> None:
        try:
            import serial
        except ImportError:
            sys.exit("pyserial missing:  sudo apt install python3-serial")
        self.serial_mod = serial
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.05)
        except serial.SerialException as exc:
            text = str(exc)
            hint = ""
            if "Permission denied" in text:
                hint = "\n  -> add yourself to dialout:  sudo usermod -aG dialout $USER  (then log out/in)"
            elif "busy" in text.lower():
                hint = "\n  -> something else has the port open"
            sys.exit(f"cannot open {port}: {text}{hint}")
        # A-series lidars stop their motor while DTR is high; harmless on the C1.
        try:
            self.ser.dtr = False
        except Exception:
            pass
        self.port = port

    def _send(self, cmd: int, payload: bytes = b"") -> None:
        if payload:
            frame = bytes([0xA5, cmd, len(payload)]) + payload
            checksum = 0
            for byte in frame:
                checksum ^= byte
            self.ser.write(frame + bytes([checksum]))
        else:
            self.ser.write(bytes([0xA5, cmd]))

    def _read_exact(self, n: int, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        out = bytearray()
        while len(out) < n and time.monotonic() < deadline:
            out.extend(self.ser.read(n - len(out)))
        return bytes(out)

    def _request(self, cmd: int, length: int) -> bytes | None:
        self.ser.reset_input_buffer()
        self._send(cmd)
        head = self._read_exact(7, 1.0)
        if len(head) < 7 or head[0] != 0xA5 or head[1] != 0x5A:
            return None
        data = self._read_exact(length, 1.0)
        return data if len(data) == length else None

    def stop(self) -> None:
        try:
            self._send(CMD_STOP)
            time.sleep(0.05)
            self.ser.reset_input_buffer()
        except Exception:
            pass

    def info(self) -> dict:
        self.stop()
        details: dict = {"port": self.port}
        data = self._request(CMD_GET_INFO, 20)
        if data:
            details["model"] = f"0x{data[0]:02X}"
            details["firmware"] = f"{data[2]}.{data[1]:02d}"
            details["hardware"] = data[3]
            details["serial"] = data[4:].hex().upper()
        data = self._request(CMD_GET_HEALTH, 3)
        if data:
            details["health"] = HEALTH_NAMES.get(data[0], str(data[0]))
            details["health_error_code"] = data[1] | (data[2] << 8)
        return details

    def start_scan(self) -> None:
        self.stop()
        self._send(CMD_SCAN)
        head = self._read_exact(7, 2.0)
        if head != SCAN_DESCRIPTOR:
            print(f"  unexpected scan reply: {head.hex(' ') or '(nothing)'}")
            print("  carrying on and trying to sync on the data anyway")

    def nudge_motor(self, rpm: int = 600) -> None:
        """Only used if no samples arrive: ask the motor to spin."""
        self._send(CMD_MOTOR_SPEED, rpm.to_bytes(2, "little"))

    def read(self) -> bytes:
        return self.ser.read(4096)

    def close(self) -> None:
        self.stop()
        try:
            self.ser.close()
        except Exception:
            pass


class DemoLidar:
    """A fake room so the page can be tried without hardware."""

    def __init__(self) -> None:
        self.t = 0.0
        self.port = "demo"

    def info(self) -> dict:
        return {"port": "demo", "model": "demo", "health": "good"}

    def start_scan(self) -> None:
        pass

    def nudge_motor(self, rpm: int = 600) -> None:
        pass

    def close(self) -> None:
        pass

    @staticmethod
    def _ray(angle_deg: float) -> float:
        """Distance in mm from the centre of a 4.2 x 3.2 m room, robot 1 m
        left of centre, with a doorway, a box and a mast occluding 8 degrees."""
        if 172 <= angle_deg <= 180:          # simulated mast in the beam
            return 70.0
        a = math.radians(angle_deg)
        dx, dy = math.sin(a), math.cos(a)    # clockwise from forward
        ox, oy = -1000.0, 0.0
        hits = []
        for wall_x in (-2100.0, 2100.0):
            if dx:
                t = (wall_x - ox) / dx
                y = oy + t * dy
                if t > 0 and -1600 <= y <= 1600:
                    if not (wall_x > 0 and 200 <= y <= 1000):   # doorway
                        hits.append(t)
        for wall_y in (-1600.0, 1600.0):
            if dy:
                t = (wall_y - oy) / dy
                x = ox + t * dx
                if t > 0 and -2100 <= x <= 2100:
                    hits.append(t)
        # a 40 cm box
        bx, by, half = 600.0, 900.0, 200.0
        for edge in (bx - half, bx + half):
            if dx:
                t = (edge - ox) / dx
                y = oy + t * dy
                if t > 0 and by - half <= y <= by + half:
                    hits.append(t)
        for edge in (by - half, by + half):
            if dy:
                t = (edge - oy) / dy
                x = ox + t * dx
                if t > 0 and bx - half <= x <= bx + half:
                    hits.append(t)
        return min(hits) if hits else 0.0

    def rotations(self):
        while True:
            points = []
            base = random.uniform(0, 0.8)
            for i in range(500):
                angle = (base + i * 0.72) % 360
                d = self._ray(angle)
                if d and random.random() > 0.03:
                    points.append((angle, d + random.gauss(0, 8), 47))
            yield points
            time.sleep(0.1)


# ---------------------------------------------------------------- state
class ScanState:
    def __init__(self, self_cm: float, window: int) -> None:
        self.lock = threading.Lock()
        self.points: list[tuple[float, float, int]] = []
        self.rotations = deque(maxlen=window)     # recent rotations, for blind sectors
        self.stamps: deque[float] = deque(maxlen=30)
        self.count = 0
        self.info: dict = {}
        self.error = ""
        self.self_mm = self_cm * 10.0
        self.resyncs = 0

    def add(self, rotation: list[tuple[float, float, int]]) -> None:
        valid = [p for p in rotation if p[1] > 0 and p[2] > 0]
        with self.lock:
            self.points = valid
            self.rotations.append(valid)
            self.stamps.append(time.monotonic())
            self.count += 1

    def snapshot(self) -> dict:
        with self.lock:
            points = list(self.points)
            rotations = list(self.rotations)
            stamps = list(self.stamps)
            count = self.count
        hz = 0.0
        if len(stamps) >= 2 and stamps[-1] > stamps[0]:
            hz = (len(stamps) - 1) / (stamps[-1] - stamps[0])

        # nearest real obstacle, ignoring the robot's own parts
        others = [p for p in points if p[1] >= self.self_mm]
        nearest = min(others, key=lambda p: p[1]) if others else None
        own = sum(1 for p in points if p[1] < self.self_mm)

        # blind sectors: 1-degree bins with no valid return in the whole window
        seen = [False] * 360
        for rot in rotations:
            for angle, _, _ in rot:
                seen[int(angle) % 360] = True
        blind = []
        if rotations:
            start = None
            doubled = seen + seen
            for i in range(720):
                if not doubled[i] and start is None:
                    start = i
                elif doubled[i] and start is not None:
                    if start < 360 and i - start >= 3:
                        blind.append([start % 360, (i - 1) % 360, i - start])
                    start = None
            if not any(seen):
                blind = [[0, 359, 360]]

        return {
            "t": time.time(),
            "count": count,
            "hz": round(hz, 1),
            "points": [[round(a, 2), round(d), q] for a, d, q in points],
            "nearest": None if nearest is None else
                {"angle": round(nearest[0], 1), "mm": round(nearest[1])},
            "own_points": own,
            "blind": blind,
            "self_mm": self.self_mm,
            "info": self.info,
            "error": self.error,
            "resyncs": self.resyncs,
        }


# ---------------------------------------------------------------- reader
def run_reader(source, state: ScanState, record_path: str | None, stop: threading.Event) -> None:
    record = open(record_path, "a") if record_path else None
    try:
        if isinstance(source, DemoLidar):
            for rotation in source.rotations():
                if stop.is_set():
                    return
                state.add(rotation)
                if record:
                    _record(record, rotation)
            return

        parser = SampleParser()
        source.start_scan()
        started = time.monotonic()
        nudged = False
        while not stop.is_set():
            data = source.read()
            if not data:
                if state.count == 0 and not nudged and time.monotonic() - started > 3:
                    print("  no data after 3 s -- asking the motor to spin and restarting the scan")
                    source.nudge_motor()
                    time.sleep(1.0)
                    source.start_scan()
                    nudged = True
                    started = time.monotonic()
                elif state.count == 0 and nudged and time.monotonic() - started > 5:
                    state.error = ("no scan data. Check the USB cable, that the lidar is "
                                   "spinning, and vcgencmd get_throttled for undervoltage.")
                continue
            for rotation in parser.feed(data):
                state.add(rotation)
                if record:
                    _record(record, rotation)
            state.resyncs = parser.resyncs
    except Exception as exc:
        state.error = f"reader stopped: {exc}"
        print(f"  {state.error}")
    finally:
        if record:
            record.close()


def _record(handle, rotation) -> None:
    handle.write(json.dumps({"t": time.monotonic(),
                             "points": [[round(a, 3), round(d, 1), q] for a, d, q in rotation]}))
    handle.write("\n")


# ---------------------------------------------------------------- web
PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Lidar view</title>
<style>
:root{--bg:#0f1115;--panel:#171a21;--line:#2a2f3a;--text:#e6e8ec;--muted:#8b93a3;
--pt:#4cc9f0;--near:#f25f5c;--own:#f5a524;--blind:#f25f5c;--ring:#262b36;--robot:#9aa3b2}
*{box-sizing:border-box}html,body{margin:0;background:var(--bg);color:var(--text);
font:14px/1.45 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
.wrap{display:grid;grid-template-columns:minmax(0,1fr) 300px;gap:16px;padding:16px;max-width:1400px;margin:0 auto}
@media(max-width:900px){.wrap{grid-template-columns:1fr}}
.stage{background:var(--panel);border:1px solid var(--line);border-radius:12px;position:relative;aspect-ratio:1/1;min-height:320px}
canvas{width:100%;height:100%;display:block;border-radius:12px}
.side{display:flex;flex-direction:column;gap:12px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:12px 14px}
.card h2{font-size:12px;font-weight:600;letter-spacing:.06em;text-transform:uppercase;color:var(--muted);margin:0 0 8px}
.kv{display:grid;grid-template-columns:auto 1fr;gap:4px 12px}.kv span:nth-child(odd){color:var(--muted)}
.kv span:nth-child(even){text-align:right;font-variant-numeric:tabular-nums}
label{display:block;color:var(--muted);font-size:12px;margin:8px 0 2px}
input[type=range]{width:100%}select,button{background:#222733;color:var(--text);border:1px solid var(--line);
border-radius:8px;padding:6px 10px;font:inherit}button{cursor:pointer}button:hover{border-color:#3d4556}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}.chk{display:flex;align-items:center;gap:6px;color:var(--text);font-size:13px}
.warn{color:var(--near)}.ok{color:#57cc99}.legend div{display:flex;align-items:center;gap:8px;margin:3px 0;color:var(--muted);font-size:13px}
.dot{width:10px;height:10px;border-radius:50%}.bar{width:14px;height:4px;border-radius:2px}
#err{display:none;background:#3a1d1f;border:1px solid #6b2a2d;color:#ffd7d6;border-radius:12px;padding:10px 12px}
</style></head><body>
<div class="wrap">
  <div class="stage"><canvas id="c"></canvas></div>
  <div class="side">
    <div id="err"></div>
    <div class="card"><h2>Live</h2><div class="kv">
      <span>Rotation rate</span><span id="hz">–</span>
      <span>Points per rotation</span><span id="np">–</span>
      <span>Nearest obstacle</span><span id="near">–</span>
      <span>Own-robot points</span><span id="own">–</span>
      <span>Rotations seen</span><span id="cnt">–</span>
    </div></div>
    <div class="card"><h2>Blind sectors</h2><div id="blind" style="font-size:13px">–</div></div>
    <div class="card"><h2>View</h2>
      <label for="range">Range</label>
      <select id="range"><option>1</option><option selected>3</option><option>5</option><option>8</option><option>12</option></select> m
      <label for="off">Forward offset: <b id="offv">0</b>°</label>
      <input id="off" type="range" min="-180" max="180" value="0">
      <label for="trail">Trail (rotations kept): <b id="trailv">1</b></label>
      <input id="trail" type="range" min="1" max="20" value="1">
      <div class="row"><label class="chk"><input id="mirror" type="checkbox"> Mirror</label>
      <label class="chk"><input id="pause" type="checkbox"> Pause</label></div>
      <div class="row"><button id="png">Save image</button><button id="json">Save scan</button></div>
    </div>
    <div class="card legend"><h2>Key</h2>
      <div><span class="dot" style="background:var(--pt)"></span>Return</div>
      <div><span class="dot" style="background:var(--near)"></span>Nearest obstacle</div>
      <div><span class="dot" style="background:var(--own)"></span><span id="ownlbl">Robot's own parts</span></div>
      <div><span class="bar" style="background:var(--blind)"></span>Blind sector</div>
    </div>
    <div class="card"><h2>Lidar</h2><div class="kv" id="info"></div></div>
  </div>
</div>
<script>
const $=id=>document.getElementById(id);
const cv=$('c'),ctx=cv.getContext('2d');
const store={get(k,d){try{const v=localStorage.getItem('lv.'+k);return v===null?d:v}catch(e){return d}},
             set(k,v){try{localStorage.setItem('lv.'+k,v)}catch(e){}}};
$('off').value=store.get('off',0);$('range').value=store.get('range','3');$('mirror').checked=store.get('mirror','0')==='1';
let last=null,trail=[];
function css(n){return getComputedStyle(document.documentElement).getPropertyValue(n).trim()}
function resize(){const r=cv.getBoundingClientRect(),d=window.devicePixelRatio||1;cv.width=r.width*d;cv.height=r.height*d;draw()}
window.addEventListener('resize',resize);
function toXY(angle,mm,cx,cy,scale){
  const off=+$('off').value,m=$('mirror').checked?-1:1;
  const b=(angle-off)*m*Math.PI/180;       // clockwise from forward
  return [cx+Math.sin(b)*mm*scale, cy-Math.cos(b)*mm*scale];
}
function draw(){
  const W=cv.width,H=cv.height,d=window.devicePixelRatio||1;
  ctx.clearRect(0,0,W,H);
  const cx=W/2,cy=H/2,R=Math.min(W,H)/2-24*d,maxmm=(+$('range').value)*1000,scale=R/maxmm;
  // rings
  ctx.strokeStyle=css('--ring');ctx.fillStyle=css('--muted');ctx.lineWidth=1*d;ctx.font=`${11*d}px system-ui`;
  const step=maxmm<=1000?250:maxmm<=3000?500:1000;
  for(let r=step;r<=maxmm+1;r+=step){ctx.beginPath();ctx.arc(cx,cy,r*scale,0,2*Math.PI);ctx.stroke();
    ctx.fillText((r/1000).toFixed(r%1000?2:0)+' m',cx+r*scale+4*d,cy-4*d)}
  ctx.beginPath();ctx.moveTo(cx,cy-R);ctx.lineTo(cx,cy+R);ctx.moveTo(cx-R,cy);ctx.lineTo(cx+R,cy);ctx.stroke();
  ctx.textAlign='center';ctx.fillText('FORWARD',cx,14*d);ctx.textAlign='start';
  if(!last)return;
  // blind sectors
  ctx.strokeStyle=css('--blind');ctx.lineWidth=5*d;
  for(const [a0,a1,w] of last.blind){
    const off=+$('off').value,m=$('mirror').checked?-1:1;
    let s=((a0-off)*m-90)*Math.PI/180,e=((a1+1-off)*m-90)*Math.PI/180;
    if(m<0)[s,e]=[e,s];
    ctx.beginPath();ctx.arc(cx,cy,R-2*d,s,e);ctx.stroke();
  }
  // points: older trail first, faded
  const n=trail.length;
  trail.forEach((scan,i)=>{
    const age=n-1-i,alpha=age===0?1:Math.max(.08,.5-age*.05);
    for(const [a,mm] of scan.points){
      const own=mm<scan.self_mm;
      if(mm>maxmm*1.05)continue;
      const [x,y]=toXY(a,mm,cx,cy,scale);
      ctx.globalAlpha=alpha;ctx.fillStyle=own?css('--own'):css('--pt');
      ctx.fillRect(x-1.5*d,y-1.5*d,3*d,3*d);
    }
  });
  ctx.globalAlpha=1;
  // robot footprint (approximate) and lidar
  const fw=200*scale,fl=260*scale;
  ctx.strokeStyle=css('--robot');ctx.lineWidth=1.5*d;ctx.strokeRect(cx-fw/2,cy-fl/2,fw,fl);
  ctx.beginPath();ctx.moveTo(cx,cy-fl/2-8*d);ctx.lineTo(cx-6*d,cy-fl/2+2*d);ctx.lineTo(cx+6*d,cy-fl/2+2*d);ctx.closePath();
  ctx.fillStyle=css('--robot');ctx.fill();
  ctx.beginPath();ctx.arc(cx,cy,3*d,0,2*Math.PI);ctx.fill();
  // nearest
  if(last.nearest&&last.nearest.mm<=maxmm){
    const [x,y]=toXY(last.nearest.angle,last.nearest.mm,cx,cy,scale);
    ctx.strokeStyle=css('--near');ctx.lineWidth=1.5*d;ctx.setLineDash([4*d,4*d]);
    ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(x,y);ctx.stroke();ctx.setLineDash([]);
    ctx.fillStyle=css('--near');ctx.beginPath();ctx.arc(x,y,5*d,0,2*Math.PI);ctx.fill();
  }
}
function bearing(a){const off=+$('off').value,m=$('mirror').checked?-1:1;
  let b=((a-off)*m)%360;if(b>180)b-=360;if(b<-180)b+=360;return b}
function side(b){b=Math.round(b);if(Math.abs(b)<=2)return 'ahead';if(Math.abs(b)>=178)return 'behind';
  return b<0?`${-b}° left`:`${b}° right`}
function panel(s){
  $('hz').textContent=s.hz?s.hz+' Hz':'–';$('np').textContent=s.points.length;
  $('near').textContent=s.nearest?(s.nearest.mm/10).toFixed(1)+' cm, '+side(bearing(s.nearest.angle)):'–';
  $('own').textContent=s.own_points;$('cnt').textContent=s.count;$('ownlbl').textContent=`Robot's own parts (under ${(s.self_mm/10).toFixed(0)} cm)`;
  if(!s.blind.length){$('blind').innerHTML='<span class="ok">None — full 360° coverage</span>'}
  else{$('blind').innerHTML=s.blind.map(([a,b,w])=>`<div class="warn">${w}° wide: ${side(bearing(a))} to ${side(bearing(b+1))}</div>`).join('')+
    '<div style="color:var(--muted);margin-top:6px">Nothing came back from these angles. Either something on the robot is in the beam, or it faces an open doorway, glass, a mirror or something matt black.</div>'}
  const info=s.info||{};$('info').innerHTML=Object.entries(info).map(([k,v])=>`<span>${k}</span><span>${v}</span>`).join('')+
    `<span>resyncs</span><span>${s.resyncs}</span>`;
  const e=$('err');if(s.error){e.style.display='block';e.textContent=s.error}else{e.style.display='none'}
}
async function poll(){
  try{
    if(!$('pause').checked){
      const r=await fetch('/scan.json',{cache:'no-store'});const s=await r.json();
      if(!last||s.count!==last.count){trail.push(s);const k=+$('trail').value;while(trail.length>k)trail.shift()}
      last=s;panel(s);draw();
    }
  }catch(err){const e=$('err');e.style.display='block';e.textContent='Lost connection to the viewer on the Pi.'}
  setTimeout(poll,120);
}
for(const id of ['off','range','mirror','trail'])$(id).addEventListener('input',()=>{
  $('offv').textContent=$('off').value;$('trailv').textContent=$('trail').value;
  store.set('off',$('off').value);store.set('range',$('range').value);store.set('mirror',$('mirror').checked?'1':'0');
  const k=+$('trail').value;while(trail.length>k)trail.shift();draw()});
$('offv').textContent=$('off').value;
$('png').onclick=()=>{const a=document.createElement('a');a.download='lidar-'+Date.now()+'.png';a.href=cv.toDataURL('image/png');a.click()};
$('json').onclick=()=>{if(!last)return;const a=document.createElement('a');a.download='scan-'+Date.now()+'.json';
  a.href=URL.createObjectURL(new Blob([JSON.stringify(last)],{type:'application/json'}));a.click()};
resize();poll();
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    state: ScanState = None  # set in main

    def log_message(self, fmt, *args):
        pass

    def _send(self, body: bytes, ctype: str) -> None:
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        if self.path.startswith("/scan.json"):
            self._send(json.dumps(self.state.snapshot()).encode(), "application/json")
        elif self.path in ("/", "/index.html"):
            self._send(PAGE.encode(), "text/html; charset=utf-8")
        else:
            self.send_error(404)


# ---------------------------------------------------------------- main
def find_port() -> str | None:
    for pattern in ("/dev/serial/by-id/*", "/dev/ttyUSB*", "/dev/ttyACM*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


def power_check() -> None:
    if not shutil.which("vcgencmd"):
        return
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True,
                             text=True, timeout=2).stdout.strip()
    except Exception:
        return
    value = out.split("=")[-1] if "=" in out else ""
    try:
        flags = int(value, 16)
    except ValueError:
        return
    if flags & 0x1:
        print(f"  WARNING {out}: under-voltage right now. The lidar draws 300-500 mA from")
        print("  the Pi's USB and has broken the Zero's link before. A powered hub fixes it.")
    elif flags & 0x10000:
        print(f"  note {out}: under-voltage has happened since boot.")


def local_ip() -> str:
    import socket
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("192.168.0.1", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "<pi-ip>"


def main() -> None:
    ap = argparse.ArgumentParser(description="Live RPLIDAR C1 viewer")
    ap.add_argument("--port", help="serial port (default: auto-detect)")
    ap.add_argument("--http", type=int, default=8090, help="web port (default 8090)")
    ap.add_argument("--demo", action="store_true", help="fake room, no lidar needed")
    ap.add_argument("--record", metavar="FILE", help="append every rotation to a JSON-lines file")
    ap.add_argument("--self-cm", type=float, default=15.0,
                    help="points closer than this are drawn as the robot itself (default 15)")
    ap.add_argument("--window", type=int, default=20,
                    help="rotations used to judge blind sectors (default 20, ~2 s)")
    args = ap.parse_args()

    state = ScanState(args.self_cm, args.window)
    Handler.state = state

    if args.demo:
        source = DemoLidar()
    else:
        port = args.port or find_port()
        if not port:
            sys.exit("no serial port found. Is the lidar plugged in?  ls /dev/ttyUSB*")
        power_check()
        print(f"  opening {port} at {BAUD} baud")
        source = Lidar(port)

    state.info = source.info()
    if not args.demo and "model" not in state.info:
        print("  no reply to GET_INFO -- wrong port or baud rate, or the lidar is still booting")
    else:
        print("  lidar: " + ", ".join(f"{k}={v}" for k, v in state.info.items()))

    stop = threading.Event()
    reader = threading.Thread(target=run_reader, args=(source, state, args.record, stop), daemon=True)
    reader.start()

    server = ThreadingHTTPServer(("0.0.0.0", args.http), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"  view:  http://{local_ip()}:{args.http}")
    if args.record:
        print(f"  recording to {args.record}")
    print("  Ctrl-C to stop\n")

    try:
        while True:
            time.sleep(2)
            snap = state.snapshot()
            near = snap["nearest"]
            near_s = f"{near['mm'] / 10:.0f} cm @ {near['angle']:.0f}°" if near else "-"
            blind = ", ".join(f"{a}-{b}°" for a, b, _ in snap["blind"]) or "none"
            print(f"  {snap['hz']:4.1f} Hz  {len(snap['points']):4d} pts  nearest {near_s:<14}"
                  f"  own {snap['own_points']:3d}  blind {blind}", flush=True)
    except KeyboardInterrupt:
        print("\n  stopping")
    finally:
        stop.set()
        server.shutdown()
        source.close()


if __name__ == "__main__":
    main()
