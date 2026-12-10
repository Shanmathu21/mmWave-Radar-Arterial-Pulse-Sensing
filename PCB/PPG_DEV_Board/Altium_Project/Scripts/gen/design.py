"""PPG board: placement + routing model, DRC check, preview render, Altium script generator.
All coordinates in mm, board-relative (lower-left = 0,0), top view."""
import json, math, sys, os
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
W, H, RC = 15.0, 34.2859, 2.0
DY = (H - 35.0) / 2           # layout was drawn for 35 mm; keep LED on board centre
X0, Y0 = 25.4, 25.4
VIA_D, VIA_H = 0.6096, 0.3048          # 24 / 12 mil
FAN, SIG = 0.0762, 0.254               # 3 mil, 10 mil
CLR = 0.0762                            # 3 mil min clearance (U2 escape)
CLR_GEN = 0.127                         # what we aim for elsewhere

# ---------------- footprint geometry (rel to pad-bbox centre, as saved) ----------------
d = json.load(open(os.path.join(HERE, 'pads.json')))
fp = defaultdict(list)
for p in d['pads']:
    if p['comp'] is None:
        continue
    fp[p['comp']].append(p)
FP = {}
for c, ps in fp.items():
    xs = [p['x'] for p in ps]; ys = [p['y'] for p in ps]
    cx = (max(xs) + min(xs)) / 2; cy = (max(ys) + min(ys)) / 2
    FP[c] = [dict(name=p['name'], net=p['net'], x=p['x'] - cx, y=p['y'] - cy,
                  w=p['sx'] if round(p['rot']) % 180 == 0 else p['sy'],
                  h=p['sy'] if round(p['rot']) % 180 == 0 else p['sx'],
                  round=p['shape'] == 1) for p in ps]
FP['J1'] = FP.pop('J?')

# saved rotation of each part (what Place() must be called with to reproduce FP geometry)
SAVED_ROT = dict(U2=270, U1=0, R1=0, R2=0, R3=0, C1=90, C2=90, C4=90, C5=90, C6=90, C3=0,
                 J1=90, LED1=0, D1=0, D2=0)
BOTTOM = {'U2', 'U1', 'R1', 'R2', 'R3', 'C1', 'C2', 'C3', 'C4', 'C5', 'C6', 'J1'}

# placement: ref -> (x, y, flip180)
PLACE = {
    'LED1': (7.5, 17.5, False),
    'D1':   (7.5, 12.5, True),
    'D2':   (7.5, 22.5, True),
    'U2':   (7.5, 17.5, False),
    'C3':   (8.05, 19.9, False),
    'C4':   (4.3, 18.3, False),
    'C1':   (5.6, 14.3, True),
    'C2':   (3.0, 16.0, False),
    'R3':   (2.6, 20.9, True),
    'U1':   (8.3, 7.5, True),
    'J1':   (2.1, 7.75, False),
    'C5':   (5.1, 10.85, False),
    'C6':   (6.5, 10.9, False),
    'R2':   (11.65, 11.3, False),
    'R1':   (12.35, 12.8, False),
}

PLACE = {k: (x, y + DY, f) for k, (x, y, f) in PLACE.items()}

PADS = []   # dict(ref, name, net, x, y, w, h, round, layer)
for ref, (px, py, flip) in PLACE.items():
    for p in FP[ref]:
        s = -1 if flip else 1
        PADS.append(dict(ref=ref, name=p['name'], net=p['net'], x=px + s * p['x'], y=py + s * p['y'],
                         w=p['w'], h=p['h'], round=p['round'],
                         layer='B' if ref in BOTTOM else 'T'))
MH = [(7.5, 3.0), (7.5, H - 3.0)]
for i, (x, y) in enumerate(MH):
    PADS.append(dict(ref='MH', name='MH%d' % (i + 1), net='GND', x=x, y=y, w=3.3, h=3.3, round=True, layer='TB'))

def pad(ref, name):
    for p in PADS:
        if p['ref'] == ref and p['name'] == name:
            return (p['x'], p['y'])
    raise KeyError(ref + '.' + name)

# ---------------- routing ----------------
TRACKS = []   # (layer, net, width, [(x,y)...])
VIAS = []     # (x, y, net)

def T(layer, net, w, *pts):
    pts = [pad(*p) if isinstance(p[0], str) else p for p in pts]
    TRACKS.append((layer, net, w, pts))

def V(x, y, net):
    VIAS.append((x, y, net))
    return (x, y)

# ---- U2 fan-out (bottom) ----
VGA = V(6.2, 18.85, 'GND')          # A1
VP1 = V(6.85, 15.5, 'PD1_IN')
VP2 = V(5.5, 17.0, 'PD2_IN')
NLV = V(8.7, 18.75, 'NetLED1_3')
V3  = V(8.9, 15.4, '3V3')
VG  = V(9.6, 16.2, 'GND')           # C2/C3/C4

T('B', 'GND', FAN, ('U2', 'A1'), (6.6, 18.45), VGA)
T('B', 'GND', SIG, (6.6, 18.45), VGA)
T('B', '1V8', FAN, ('U2', 'A2'), (6.3, 17.7))
T('B', '1V8', SIG, (6.3, 17.7), ('C4', '1'))
T('B', 'PD2_IN', FAN, ('U2', 'A3'), (6.5, 17.3), (6.2, 17.0))
T('B', 'PD2_IN', SIG, (6.2, 17.0), VP2)
T('B', 'PD1_IN', FAN, ('U2', 'A4'), (6.9, 16.3))
T('B', 'PD1_IN', SIG, (6.9, 16.3), VP1)
T('B', 'NetC3_1', FAN, ('U2', 'B1'), (7.3, 18.6))
T('B', 'NetC3_1', SIG, (7.3, 18.6), ('C3', '1'))
T('B', 'PPG_INT', FAN, ('U2', 'B2'), (7.5, 17.9), (8.6, 17.9))
T('B', '3V3', FAN, ('U2', 'B3'), (7.5, 17.1), (7.5, 16.0))
T('B', '3V3', FAN, (7.5, 16.0), (7.5, 15.4), (7.8, 15.4))
T('B', '3V3', SIG, (7.8, 15.4), V3)
T('B', '1V8', FAN, ('U2', 'B4'), (7.3, 15.0))
T('B', 'NetLED1_3', FAN, ('U2', 'C1'), (7.7, 18.35), (8.1, 18.75), (8.3, 18.75))
T('B', 'NetLED1_3', SIG, (8.3, 18.75), NLV)
T('B', 'GND', FAN, ('U2', 'C2'), ('U2', 'C4'), (7.7, 16.75), (8.0, 16.45), (8.4, 16.45))
T('B', 'GND', SIG, (8.4, 16.45), (9.3, 16.45), VG)
T('B', 'PPG_SDA', FAN, ('U2', 'D3'), (8.6, 17.3))
T('B', 'PPG_SCL', FAN, ('U2', 'D4'), (8.6, 16.9))

# ---- PPG bus channels down the right side to U1 A-side ----
CA, CB, CC = 12.4, 13.1, 13.8
T('B', 'PPG_SCL', SIG, (8.6, 16.9), (CA, 16.9), (CA, pad('U1', '2')[1]), ('U1', '2'))
T('B', 'PPG_SDA', SIG, (8.6, 17.3), (CB, 17.3), (CB, pad('U1', '3')[1]), ('U1', '3'))
T('B', 'PPG_INT', SIG, (8.6, 17.9), (CC, 17.9), (CC, pad('U1', '4')[1]), ('U1', '4'))
T('B', 'PPG_SCL', SIG, (CA, pad('R2', '2')[1]), ('R2', '2'))
T('B', 'PPG_SDA', SIG, (CB, pad('R1', '2')[1]), ('R1', '2'))

# ---- 1V8 ----
T('B', '1V8', SIG, (7.3, 15.0), (7.3, 14.9), (4.3, 14.9), ('C4', '1'))
T('B', '1V8', SIG, (4.3, 14.9), (3.0, 14.9), ('C2', '1'))
T('B', '1V8', SIG, (7.3, 14.9), (7.3, 14.2), (10.2, 11.3), ('R2', '1'))
T('B', '1V8', SIG, ('R2', '1'), (pad('R2', '1')[0], pad('U1', '1')[1]), ('U1', '1'))
T('B', '1V8', SIG, ('R1', '1'), (10.9, 12.1), ('R2', '1'))
T('B', '1V8', SIG, ('U1', '8'), (pad('U1', '8')[0] + 0.9, pad('U1', '8')[1]),
  (10.0, pad('U1', '1')[1]), ('U1', '1'))
T('B', '1V8', SIG, ('J1', '2'), (4.1, pad('J1', '2')[1]), (4.1, pad('U1', '8')[1]), ('U1', '8'))

# ---- connector <-> level shifter ----
T('B', 'I2C_INT_2', SIG, ('J1', '3'), ('U1', '11'))
T('B', 'I2C_SDA_2', SIG, ('J1', '4'), (4.1, pad('J1', '4')[1]), (4.25, pad('U1', '12')[1]), ('U1', '12'))
T('B', 'I2C_SCL_2', SIG, ('J1', '5'), (3.95, pad('J1', '5')[1]), (4.25, pad('U1', '13')[1]), ('U1', '13'))
T('B', '3V3', SIG, ('J1', '6'), (3.85, pad('J1', '6')[1]), (4.3, pad('U1', '14')[1]), ('U1', '14'))
T('B', 'GND', SIG, ('J1', '1'), (1.6, pad('J1', '1')[1]), ('J1', '7'))

# ---- 3V3 ----
V3B = V(7.4, 10.2, '3V3')
T('B', '3V3', SIG, ('U1', '14'), ('C5', '1'), (pad('C6', '1')[0], pad('C5', '1')[1]), ('C6', '1'), V3B)
T('T', '3V3', SIG, V3B, (10.4, 10.2), (10.4, 15.4), V3, (8.15, 16.15), ('LED1', '2'))
T('T', '3V3', SIG, (8.15, 16.35), (6.3, 16.35), (6.3, pad('LED1', '5')[1]), ('LED1', '5'))

# ---- top: LED / photodiodes ----
T('T', 'NetLED1_3', SIG, NLV, (7.5, 18.75), ('LED1', '3'))
T('T', 'PD1_IN', SIG, VP1, ('D1', '3'))
T('T', 'PD2_IN', SIG, VP2, (5.5, 20.0), ('D2', '6'))
VPG = V(4.4, 20.9, 'PD_GND')
T('T', 'PD_GND', SIG, ('D1', '5'), (4.4, pad('D1', '5')[1]), (4.4, pad('D2', '5')[1]), ('D2', '5'))
T('B', 'PD_GND', SIG, VPG, ('R3', '1'))

# ---- GND stitching / pad vias ----
for x, y in [(1.85, 22.1), (5.1, 12.7), (12.6, 5.55), (11.0, 19.6), (3.0, 19.6),
             (3.0, 17.9), (1.2, 4.6), (13.6, 4.0), (1.4, 12.0), (13.6, 21.5), (1.4, 26.0),
             (13.6, 28.0), (7.5, 26.0), (10.5, 23.5), (4.5, 23.5), (11.2, 2.6), (3.8, 2.6),
             (11.2, 32.4), (3.8, 32.4), (1.2, 30.4), (13.8, 30.4)]:
    V(x, y, 'GND')
T('B', 'GND', SIG, ('C5', '2'), (5.1, 12.7))
T('B', 'GND', SIG, ('U1', '7'), (12.6, 5.55))

# ---------------- geometry helpers ----------------
def seg_pt(ax, ay, bx, by, px, py):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)

def seg_seg(a, b, c, d_):
    def ccw(p, q, r): return (r[1] - p[1]) * (q[0] - p[0]) - (q[1] - p[1]) * (r[0] - p[0])
    d1, d2, d3, d4 = ccw(c, d_, a), ccw(c, d_, b), ccw(a, b, c), ccw(a, b, d_)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 * d2 != 0 and d3 * d4 != 0:
        return 0.0
    return min(seg_pt(*a, *b, *c), seg_pt(*a, *b, *d_), seg_pt(*c, *d_, *a), seg_pt(*c, *d_, *b))

def seg_rect(a, b, p):
    """distance from segment ab to rectangle pad p (0 if overlapping)"""
    hw, hh = p['w'] / 2, p['h'] / 2
    if p['round'] and abs(hw - hh) < 1e-6:
        return max(0, seg_pt(*a, *b, p['x'], p['y']) - hw)
    x1, x2, y1, y2 = p['x'] - hw, p['x'] + hw, p['y'] - hh, p['y'] + hh
    for q in (a, b):
        if x1 <= q[0] <= x2 and y1 <= q[1] <= y2:
            return 0.0
    edges = [((x1, y1), (x2, y1)), ((x2, y1), (x2, y2)), ((x2, y2), (x1, y2)), ((x1, y2), (x1, y1))]
    return min(seg_seg(a, b, e0, e1) for e0, e1 in edges)

# primitives: (kind, layerset, net, geom, label)
def prims():
    out = []
    for p in PADS:
        out.append(('pad', set(p['layer']), p['net'], p, '%s.%s' % (p['ref'], p['name'])))
    for i, (l, n, w, pts) in enumerate(TRACKS):
        for a, b in zip(pts, pts[1:]):
            out.append(('seg', {l}, n, (a, b, w), 'trk%d(%s)' % (i, n)))
    for x, y, n in VIAS:
        out.append(('via', {'T', 'B'}, n, (x, y), 'via(%s)@%.2f,%.2f' % (n, x, y)))
    return out

def dist(A, B):
    ka, kb = A[0], B[0]
    if ka == 'pad' and kb == 'pad':
        pa, pb = A[3], B[3]
        dx = max(0, abs(pa['x'] - pb['x']) - (pa['w'] + pb['w']) / 2)
        dy = max(0, abs(pa['y'] - pb['y']) - (pa['h'] + pb['h']) / 2)
        return math.hypot(dx, dy)
    if ka != 'seg' and kb == 'seg':
        A, B = B, A; ka, kb = kb, ka
    if ka == 'seg':
        a, b, w = A[3]
        if kb == 'seg':
            c, d_, w2 = B[3]
            return seg_seg(a, b, c, d_) - w / 2 - w2 / 2
        if kb == 'via':
            return seg_pt(*a, *b, *B[3]) - w / 2 - VIA_D / 2
        return seg_rect(a, b, B[3]) - w / 2
    if ka == 'pad':
        A, B = B, A
    x, y = A[3]
    if B[0] == 'via':
        return math.hypot(x - B[3][0], y - B[3][1]) - VIA_D
    return max(0, seg_rect((x, y), (x, y), B[3])) - VIA_D / 2

def drc():
    P = prims()
    errs = []
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            A, B = P[i], P[j]
            if not (A[1] & B[1]):
                continue
            if A[2] is not None and A[2] == B[2]:
                continue
            if A[0] == 'pad' and B[0] == 'pad' and A[3]['ref'] == B[3]['ref']:
                continue
            dd = dist(A, B)
            lim = CLR if ('U2.' in A[4] or 'U2.' in B[4] or
                          (A[0] == 'seg' and A[3][2] == FAN) or (B[0] == 'seg' and B[3][2] == FAN)) else CLR_GEN
            if dd < lim - 1e-4:
                errs.append('%.3f < %.3f  %s  <->  %s' % (dd, lim, A[4], B[4]))
    # board edge / holes
    for k in P:
        if k[0] == 'seg':
            for q in k[3][:2]:
                if not (0.4 <= q[0] <= W - 0.4 and 0.4 <= q[1] <= H - 0.4):
                    errs.append('edge: ' + k[4])
        if k[0] == 'via':
            x, y = k[3]
            if not (0.6 <= x <= W - 0.6 and 0.6 <= y <= H - 0.6):
                errs.append('edge: ' + k[4])
    return errs

def connectivity():
    """union-find on copper touching with same net"""
    P = [p for p in prims() if p[2]]
    parent = list(range(len(P)))
    def f(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]; i = parent[i]
        return i
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            if P[i][2] != P[j][2] or not (P[i][1] & P[j][1]):
                continue
            if dist(P[i], P[j]) <= 1e-3:
                parent[f(i)] = f(j)
    groups = defaultdict(lambda: defaultdict(list))
    for i, p in enumerate(P):
        if p[0] == 'pad':
            groups[p[2]][f(i)].append(p[4])
    out = {}
    for n, g in groups.items():
        if len(g) > 1:
            out[n] = list(g.values())
    return out

# ---------------- render ----------------
def render(fn, scale=60):
    from PIL import Image, ImageDraw
    m = 1.0
    img = Image.new('RGB', (int((2 * W + 3 * m) * scale), int((H + 2 * m) * scale)), (20, 20, 20))
    dr = ImageDraw.Draw(img)
    for side, ox in (('T', m), ('B', W + 2 * m)):
        def tx(x, y):
            return ((ox + x) * scale, (m + H - y) * scale)
        dr.rounded_rectangle([tx(0, H), tx(W, 0)], radius=RC * scale, outline=(200, 200, 0), width=2)
        dr.text(tx(0.2, H - 0.2), 'TOP' if side == 'T' else 'BOTTOM (seen from top)', fill=(255, 255, 255))
        col = (220, 40, 40) if side == 'T' else (60, 90, 230)
        for p in PADS:
            if side not in p['layer']:
                continue
            a, b = tx(p['x'] - p['w'] / 2, p['y'] + p['h'] / 2), tx(p['x'] + p['w'] / 2, p['y'] - p['h'] / 2)
            (dr.ellipse if p['round'] else dr.rectangle)([a, b], fill=(160, 160, 160) if p['ref'] == 'MH' else col)
        for l, n, w, pts in TRACKS:
            if l != side:
                continue
            dr.line([tx(*q) for q in pts], fill=(255, 140, 140) if side == 'T' else (140, 170, 255),
                    width=max(1, int(w * scale)), joint='curve')
        for x, y, n in VIAS:
            r = VIA_D / 2 * scale
            cx, cy = tx(x, y)
            dr.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(200, 200, 60))
            r = VIA_H / 2 * scale
            dr.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(30, 30, 30))
        for ref, (px, py, _) in PLACE.items():
            if (ref in BOTTOM) == (side == 'B'):
                dr.text(tx(px + 0.3, py + 0.3), ref, fill=(255, 255, 255))
    img.save(fn)

if __name__ == '__main__':
    e = drc()
    print('DRC violations:', len(e))
    for x in e:
        print('  ', x)
    c = connectivity()
    print('Unconnected nets (GND relies on pour):')
    for n, g in c.items():
        print('  ', n, [len(x) for x in g], g if n != 'GND' else '')
    render(os.path.join(HERE, 'preview.png'))
