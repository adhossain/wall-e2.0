"""WALL-E 2.0 sensor carrier: placement + ratsnest drawing for a 2-layer board.

Millimetres, board 100 x 80, pitch 2.54. The ESP32 DOIT DevKit V1 (30-pin)
plugs into two 15-way female headers 22.86 mm apart, USB toward the bottom
edge. Every net is drawn as a minimum spanning tree of straight lines between
its pads (the "ratsnest" a PCB tool shows before routing). GND pads go to the
bottom-layer ground pour instead. Writes parts.json for the page.
"""
import html, json, math, sys

P = 2.54
pads = []          # dict(x, y, net, sq, part)
silk = []
problems = []

def pad(x, y, net, part, sq=False):
    pads.append({"x": round(x, 2), "y": round(y, 2), "net": net, "sq": sq, "part": part})

# ---------------------------------------------------------------- ESP32
EL, ER, EY = 38.07, 60.93, 37.5
LEFT = ["EN", "VP36", "VN39", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14",
        "D12", "D13", "GND", "VIN"]
RIGHT = ["D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "TX2/17", "RX2/16", "D4",
         "D2", "D15", "GND", "3V3"]
NET = {"VIN": "5V", "3V3": "3V3", "GND": "GND", "D34": "D34", "D35": "D35", "D32": "D32",
       "D33": "D33", "D25": "D25", "D26": "D26", "D27": "D27", "D14": "D14", "D13": "D13",
       "D23": "D23", "D22": "D22", "D21": "D21", "D19": "D19", "D18": "D18",
       "TX2/17": "D17", "RX2/16": "D16", "D4": "D4"}
for i, n in enumerate(LEFT):
    pad(EL, EY + i * P, NET.get(n, "nc:" + n), "U1", sq=(i == 0))
for i, n in enumerate(RIGHT):
    pad(ER, EY + i * P, NET.get(n, "nc:" + n), "U1")

# ---------------------------------------------------------------- connectors
conns = []
def conn(ref, title, x, y, pins, device, vertical=True, labels="right"):
    pts = []
    for i, (name, net) in enumerate(pins):
        px, py = (x, y + i * P) if vertical else (x + i * P, y)
        pad(px, py, net, ref, sq=(i == 0))
        pts.append((px, py, name))
    conns.append({"ref": ref, "title": title, "pins": pins, "device": device,
                  "pts": pts, "vertical": vertical, "labels": labels})

conn("J1", "PI LINK", 5.0, 4.5, [("5V", "5V"), ("GND", "GND"), ("TX>", "D14"), ("RX<", "D23")],
     "Pi 4 header: 5V pin 2, GND pin 6, RXD pin 10 (from TX>), TXD pin 8 (to RX<)", vertical=False, labels="below")
conn("J2", "SONAR F", 5.0, 28.0, [("VCC", "5V"), ("TRIG", "D18"), ("ECHO", "ECHO_F"), ("GND", "GND")],
     "HC-SR04 front (pin order of the sensor)")
conn("J3", "SONAR R", 5.0, 39.5, [("VCC", "5V"), ("TRIG", "D19"), ("ECHO", "ECHO_R"), ("GND", "GND")],
     "HC-SR04 rear")
conn("J4", "ENC L", 5.0, 51.0, [("3V3", "3V3"), ("GND", "GND"), ("A", "D32"), ("B", "D33")],
     "left motor encoder (motor M+/M- stay on the HAT)")
conn("J5", "ENC R", 5.0, 62.5, [("3V3", "3V3"), ("GND", "GND"), ("A", "D25"), ("B", "D26")],
     "right motor encoder")
conn("J7", "OLED", 95.0, 37.0, [("GND", "GND"), ("VCC", "3V3"), ("SCL", "D22"), ("SDA", "D21")],
     "SH1106 OLED 0x3C (same pin order as the module)", labels="left")
conn("J8", "TOF F", 95.0, 47.5, [("3V3", "3V3"), ("GND", "GND"), ("SDA", "D16"), ("SCL", "D17"), ("XSH", "D4")],
     "VL53L1X front (I2C bus 2, shared with the HuskyLens)", labels="left")
conn("J9", "TOF R", 95.0, 60.5, [("3V3", "3V3"), ("GND", "GND"), ("SDA", "D16"), ("SCL", "D17"), ("XSH", "D13")],
     "VL53L1X rear (I2C bus 2)", labels="left")
conn("J10", "INA219", 64.0, 76.5, [("3V3", "3V3"), ("GND", "GND"), ("SCL", "D22"), ("SDA", "D21")],
     "INA219, reserved for later (0x40)", vertical=False, labels="above")
conn("J11", "HEAD", 77.0, 76.5, [("5V", "5V"), ("3V3", "3V3"), ("GND", "GND"), ("SDA1", "D21"), ("SCL1", "D22"),
                                    ("SDA2", "D16"), ("SCL2", "D17")],
     "head cable up the mast: head VL53L1X on bus 1 (SDA1/SCL1, 3V3), HuskyLens on bus 2 (SDA2/SCL2, 5V)", vertical=False, labels="above")
conn("J12", "ACS712", 62.0, 4.5, [("5V", "5V"), ("GND", "GND"), ("OUT", "ACS_OUT")],
     "ACS712 current sensor (5 V supply)", vertical=False, labels="below")
conn("J13", "CLIFF", 72.0, 4.5, [("VCC", "CLIFF_V"), ("GND", "GND"), ("OUT", "A1")],
     "cliff sensor; its VCC is chosen by JP1", vertical=False, labels="below")
conn("J14", "BATT", 84.0, 4.5, [("BAT+", "BAT+"), ("GND", "GND")],
     "battery + after the BMS: sense only, carries no current", vertical=False, labels="below")
conn("JP1", "CLIFF V", 72.0, 12.0, [("5V", "5V"), ("VCC", "CLIFF_V"), ("3V3", "3V3")],
     "jumper: cap the left pair for a 5 V cliff sensor, the right pair for 3.3 V", vertical=False, labels="below")

# ADS1115 module: pin row at y=21, module body above it
ADSX, ADSY = 33.5, 21.0
ADS = [("VDD", "3V3"), ("GND", "GND"), ("SCL", "D22"), ("SDA", "D21"), ("ADDR", "GND"),
       ("ALRT", "D27"), ("A0", "A0"), ("A1", "A1"), ("A2", "nc:A2"), ("A3", "A3")]
for i, (n, net) in enumerate(ADS):
    pad(ADSX + i * P, ADSY, net, "U2", sq=(i == 0))

# resistors (0.4" axial) and capacitors
RES = []
def res(ref, val, x, y, n1, n2, vertical=False):
    x2, y2 = (x, y + 10.16) if vertical else (x + 10.16, y)
    pad(x, y, n1, ref); pad(x2, y2, n2, ref)
    RES.append((ref, val, x, y, x2, y2))
res("R3", "10k", 62.0, 17.5, "ACS_OUT", "A3")
res("R4", "20k", 62.0, 21.5, "A3", "GND")
res("R1", "4k", 80.0, 17.5, "BAT+", "A0")
res("R2", "1k", 80.0, 21.5, "A0", "GND")
res("R5", "1k", 11.5, 33.08, "ECHO_F", "D34")
res("R6", "2k", 25.0, 33.08, "D34", "GND", vertical=True)
res("R7", "1k", 11.5, 44.58, "ECHO_R", "D35")
res("R8", "2k", 28.5, 44.58, "D35", "GND", vertical=True)
CAPS = []
def cap(ref, val, x, y, n1, n2, polar, vertical=False):
    d = 3.5 if polar else 2.54
    x2, y2 = (x, y + d) if vertical else (x + d, y)
    pad(x, y, n1, ref, sq=polar); pad(x2, y2, n2, ref)
    CAPS.append((ref, val, x, y, x2, y2, polar))
cap("C1", "100µF", 21.5, 4.5, "5V", "GND", True)
cap("C2", "10µF", 64.5, 73.06, "3V3", "GND", True)
cap("C3", "100nF", 30.0, 15.5, "3V3", "GND", False, vertical=True)

HOLES = [(3.5, 22.5), (96.5, 21.0), (3.5, 76.5), (96.5, 76.0)]

# ---------------------------------------------------------------- checks
for i, a in enumerate(pads):
    for b in pads[i + 1:]:
        if math.hypot(a["x"] - b["x"], a["y"] - b["y"]) < 2.2 and a["part"] != b["part"]:
            problems.append(f"pads too close: {a['part']} {a['net']} / {b['part']} {b['net']}")
for hx, hy in HOLES:
    for a in pads:
        if math.hypot(a["x"] - hx, a["y"] - hy) < 3.5:
            problems.append(f"hole too close to {a['part']} {a['net']}")

# ---------------------------------------------------------------- ratsnest
GROUP = {"5V": "pwr5", "3V3": "pwr3", "D21": "i2c1", "D22": "i2c1", "D16": "i2c2", "D17": "i2c2",
         "D14": "uart", "D23": "uart", "A0": "ana", "A1": "ana", "A3": "ana", "ACS_OUT": "ana",
         "BAT+": "ana", "CLIFF_V": "pwr5", "D27": "ana", "D4": "ctl", "D13": "ctl",
         "D32": "enc", "D33": "enc", "D25": "enc", "D26": "enc",
         "D18": "son", "D19": "son", "D34": "son", "D35": "son", "ECHO_F": "son", "ECHO_R": "son"}
lines = []
nets = {}
for p_ in pads:
    if p_["net"] in ("GND",) or p_["net"].startswith("nc:"):
        continue
    nets.setdefault(p_["net"], []).append(p_)
for net, pts in nets.items():
    if len(pts) < 2:
        problems.append(f"net {net} has one pad only")
        continue
    done, todo = [pts[0]], pts[1:]
    while todo:
        best = min(((a, b) for a in done for b in todo),
                   key=lambda ab: math.hypot(ab[0]["x"] - ab[1]["x"], ab[0]["y"] - ab[1]["y"]))
        lines.append((best[0], best[1], net))
        done.append(best[1]); todo.remove(best[1])

# ---------------------------------------------------------------- svg
def esc(t): return html.escape(str(t))
out = []
out.append('<rect class="board" x="0" y="0" width="100" height="80" rx="2.5"/>')
# bottom layer: ground pour with clearances around non-GND pads
out.append('<g class="layer-bottom"><rect class="pour" x="0.8" y="0.8" width="98.4" height="78.4" rx="2"/>')
out.append('<rect class="pour-cut" x="35.3" y="28.8" width="28.4" height="7.8"/>')
for p_ in pads:
    if p_["net"] != "GND":
        out.append(f'<circle class="pour-cut" cx="{p_["x"]}" cy="{p_["y"]}" r="1.35"/>')
    else:
        out.append(f'<g class="thermal"><circle cx="{p_["x"]}" cy="{p_["y"]}" r="1.35"/>'
                   f'<path d="M{p_["x"]-1.4},{p_["y"]}h2.8M{p_["x"]},{p_["y"]-1.4}v2.8"/></g>')
out.append('</g>')
# ratsnest
out.append('<g class="layer-rats">')
for a, b, net in lines:
    out.append(f'<line class="rat g-{GROUP.get(net, "misc")}" data-net="{esc(net)}" '
               f'x1="{a["x"]}" y1="{a["y"]}" x2="{b["x"]}" y2="{b["y"]}"/>')
out.append('</g>')
# silkscreen
s = []
s.append('<rect class="outline" x="35.0" y="28.5" width="29.0" height="51.5" rx="1"/>')
s.append('<rect class="outline dash" x="35.3" y="28.8" width="28.4" height="7.8"/>')
s.append('<text class="silk big" x="49.5" y="32.2" text-anchor="middle">U1 ESP32 DevKit V1</text>')
s.append('<text class="silk tiny" x="49.5" y="34.6" text-anchor="middle">antenna: keep copper clear</text>')
s.append('<rect class="outline" x="45.5" y="76.5" width="8" height="3.5"/>')
s.append('<text class="silk tiny" x="49.5" y="75.4" text-anchor="middle">USB to edge</text>')
for i, n in enumerate(LEFT):
    s.append(f'<text class="silk pin" x="{EL+1.4}" y="{EY+i*P+0.55}">{esc(n)}</text>')
for i, n in enumerate(RIGHT):
    s.append(f'<text class="silk pin" x="{ER-1.4}" y="{EY+i*P+0.55}" text-anchor="end">{esc(n)}</text>')
for c in conns:
    xs = [p[0] for p in c["pts"]]; ys = [p[1] for p in c["pts"]]
    x0, x1, y0, y1 = min(xs) - 1.45, max(xs) + 1.45, min(ys) - 1.45, max(ys) + 1.45
    s.append(f'<rect class="outline" x="{x0:.2f}" y="{y0:.2f}" width="{x1-x0:.2f}" height="{y1-y0:.2f}" rx="0.4"/>')
    if c["vertical"]:
        for px, py, name in c["pts"]:
            if c["labels"] == "right":
                s.append(f'<text class="silk pin" x="{px+2.0}" y="{py+0.55}">{esc(name)}</text>')
            else:
                s.append(f'<text class="silk pin" x="{px-2.0}" y="{py+0.55}" text-anchor="end">{esc(name)}</text>')
        if c["labels"] == "right":
            s.append(f'<text class="silk ref" x="{x0:.2f}" y="{y0-0.7:.2f}">{c["ref"]} {esc(c["title"])}</text>')
        else:
            s.append(f'<text class="silk ref" x="{x1:.2f}" y="{y0-0.7:.2f}" text-anchor="end">{c["ref"]} {esc(c["title"])}</text>')
    else:
        for px, py, name in c["pts"]:
            dy = 3.0 if c["labels"] == "below" else -2.1
            s.append(f'<text class="silk pin" x="{px}" y="{py+dy}" text-anchor="middle">{esc(name)}</text>')
        if c["labels"] == "below":
            s.append(f'<text class="silk ref" x="{x0:.2f}" y="{y0-0.6:.2f}">{c["ref"]} {esc(c["title"])}</text>')
        else:
            s.append(f'<text class="silk ref" x="{x0:.2f}" y="{y0-2.9:.2f}">{c["ref"]} {esc(c["title"])}</text>')
s.append(f'<rect class="outline" x="{ADSX-2.3}" y="6.8" width="{9*P+4.6}" height="{ADSY-6.8+1.6}" rx="0.6"/>')
s.append(f'<text class="silk ref" x="{ADSX-2.3}" y="6.1">U2 ADS1115 module (plugs in, body over this area)</text>')
for i, (n, net) in enumerate(ADS):
    s.append(f'<text class="silk pin" x="{ADSX+i*P}" y="{ADSY-1.6}" text-anchor="middle">{esc(n)}</text>')
for ref, val, x, y, x2, y2 in RES:
    if y == y2:
        s.append(f'<rect class="outline" x="{x+2.0}" y="{y-0.85}" width="{x2-x-4.0}" height="1.7" rx="0.8"/>')
        s.append(f'<text class="silk pin" x="{(x+x2)/2}" y="{y+0.55}" text-anchor="middle">{ref} {val}</text>')
    else:
        s.append(f'<rect class="outline" x="{x-0.85}" y="{y+2.0}" width="1.7" height="{y2-y-4.0}" rx="0.8"/>')
        s.append(f'<text class="silk pin" x="{x+1.3}" y="{(y+y2)/2+0.5}">{ref} {val}</text>')
for ref, val, x, y, x2, y2, polar in CAPS:
    if polar:
        cx, cy = (x + x2) / 2, (y + y2) / 2
        s.append(f'<circle class="outline" cx="{cx}" cy="{cy}" r="2.7"/>')
        s.append(f'<text class="silk pin" x="{x-1.2}" y="{y-1.3}" text-anchor="middle">+</text>')
        s.append(f'<text class="silk pin" x="{cx}" y="{cy+4.3 if y == y2 else cy}" text-anchor="middle">{ref} {val}</text>')
    else:
        s.append(f'<text class="silk pin" x="{x+1.3}" y="{(y+y2)/2+0.5}">{ref} {val}</text>')
for hx, hy in HOLES:
    s.append(f'<circle class="mhole" cx="{hx}" cy="{hy}" r="1.6"/>')
s.append('<text class="silk title" x="2.6" y="79.1">WALL-E 2.0 SENSOR CARRIER v0.1</text>')
s.append('<text class="silk tiny" x="97.4" y="79.1" text-anchor="end">100 × 80 mm · 2 layers</text>')
out.append('<g class="layer-silk">' + "".join(s) + '</g>')
# pads on top
out.append('<g class="layer-pads">')
for p_ in pads:
    net = p_["net"]
    cls = "pad" + (" gnd" if net == "GND" else "") + (" nc" if net.startswith("nc:") else "")
    t = f'<title>{esc(p_["part"])}: {esc(net.replace("nc:", "not connected: "))}</title>'
    if p_["sq"]:
        out.append(f'<rect class="{cls}" data-net="{esc(net)}" x="{p_["x"]-0.85}" y="{p_["y"]-0.85}" width="1.7" height="1.7">{t}</rect>')
    else:
        out.append(f'<circle class="{cls}" data-net="{esc(net)}" cx="{p_["x"]}" cy="{p_["y"]}" r="0.85">{t}</circle>')
    out.append(f'<circle class="drill" cx="{p_["x"]}" cy="{p_["y"]}" r="0.42"/>')
out.append('</g>')

svg = ('<svg id="board" viewBox="-2 -2 104 84" role="img" '
       'aria-label="Sensor carrier board, 100 by 80 millimetres, top view">' + "".join(out) + '</svg>')

rows = []
for c in conns:
    pins = "".join(f'<span class="pin" data-net="{esc(net)}"><i>{i+1}</i>{esc(n)}</span>'
                   for i, (n, net) in enumerate(c["pins"]))
    rows.append(f'<tr><td class="ref">{c["ref"]}</td><td class="pins">{pins}</td><td>{esc(c["device"])}</td></tr>')
json.dump({"svg": svg, "rows": "".join(rows), "problems": problems}, open(sys.argv[1], "w"))
print(f"{len(pads)} pads, {len(lines)} connections, {len(nets)} nets")
print("\n".join(problems) or "no placement problems")
