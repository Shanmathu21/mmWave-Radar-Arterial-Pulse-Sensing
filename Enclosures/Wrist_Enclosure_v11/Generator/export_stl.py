"""Watertight STL from the fallback kernel's welded B-rep: triangulate face loops, drop slivers, split T-junctions."""
import struct, numpy as np
from collections import defaultdict

def watertight(B, tol=1e-6):
    T = np.array(B.triangles_from_loops(), np.float64)
    k = np.round(T.reshape(-1, 3)*1e5).astype(np.int64)
    uk, vid = np.unique(k, axis=0, return_inverse=True); V = uk/1e5
    F = [tuple(t) for t in vid.reshape(-1, 3)]
    def area(t): return np.linalg.norm(np.cross(V[t[1]] - V[t[0]], V[t[2]] - V[t[0]]))
    F = [t for t in F if len(set(t)) == 3 and area(t) > 1e-9]
    for it in range(50):
        cnt = defaultdict(int)
        for t in F:
            for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])): cnt[(min(a, b), max(a, b))] += 1
        open_e = [e for e, c in cnt.items() if c == 1]
        if not open_e: break
        bv = np.array(sorted({v for e in open_e for v in e}))
        split = {}
        for a, b in open_e:
            pa, pb = V[a], V[b]; d = pb - pa; L2 = d @ d
            s = ((V[bv] - pa) @ d)/L2
            perp = np.linalg.norm(V[bv] - pa - s[:, None]*d, axis=1)
            on = (s > 1e-7) & (s < 1 - 1e-7) & (perp < 1e-4)
            if on.any():
                idx = bv[on]; split[(a, b)] = list(idx[np.argsort(s[on])]); split[(b, a)] = split[(a, b)][::-1]
        if not split: break
        NF = []
        for t in F:
            poly = []
            for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
                poly.append(a); poly += split.get((a, b), [])
            if len(poly) == 3: NF.append(t); continue
            # fan from the original corner opposite the longest run of inserted points (convex polygon: any fan works)
            best = None
            for c in t:
                i = poly.index(c); rot = poly[i:] + poly[:i]
                tris = [(rot[0], rot[j], rot[j + 1]) for j in range(1, len(rot) - 1)]
                if all(area(x) > 1e-12 for x in tris): best = tris; break
            NF += best if best else [(poly[0], poly[j], poly[j + 1]) for j in range(1, len(poly) - 1)]
        F = [t for t in NF if area(t) > 1e-12]
    # fill any tiny leftover sliver holes (open loops of near-collinear arc points) with fans of reversed boundary edges
    cnt = defaultdict(int); dirn = {}
    for t in F:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])): cnt[(min(a, b), max(a, b))] += 1; dirn[(min(a, b), max(a, b))] = (a, b)
    nxt = {}
    for e, c in cnt.items():
        if c == 1: a, b = dirn[e]; nxt[b] = a          # hole boundary runs opposite to the existing triangles
    seen = set()
    for s0 in list(nxt):
        if s0 in seen: continue
        loop = [s0]; seen.add(s0); v = nxt.get(s0)
        while v is not None and v != s0 and v not in seen and len(loop) < 64: loop.append(v); seen.add(v); v = nxt.get(v)
        if v == s0 and len(loop) >= 3:
            F += [(loop[0], loop[j], loop[j + 1]) for j in range(1, len(loop) - 1)]
    cnt = defaultdict(int)
    for t in F:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])): cnt[(min(a, b), max(a, b))] += 1
    bad = sum(1 for c in cnt.values() if c != 2)
    return V[np.array(F)], bad

def write_stl(T, fn, name):
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); n /= np.linalg.norm(n, axis=1)[:, None]
    with open(fn, 'wb') as f:
        f.write(name.encode().ljust(80, b' ')[:80]); f.write(struct.pack('<I', len(T)))
        rec = np.zeros(len(T), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]); rec['n'] = n; rec['v'] = T
        f.write(rec.tobytes())

# ------------------------------------------------------------------ main --
if __name__ == '__main__':
    """Write print-ready STLs (watertight, mm) next to the STEP files:
         base: skin face on the bed (as modelled, Z = 0 is the skin face)
         lid:  flipped, flat top face on the bed
       Usage: python export_stl.py [--out ../Print]"""
    import argparse, os, sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import wrist_enclosure as we
    ap = argparse.ArgumentParser(); ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Print'))
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    P = we.Params(); be = we.get_backend(P, 'mesh'); L = we.Layout(P)
    T, bad = watertight(be.finalize(be.ev(we.build_base(P, L))))
    write_stl(T, os.path.join(a.out, 'wrist_enclosure_base_v11.stl'), 'wrist_enclosure_base_v11 (mm, skin face down)')
    print('base:', len(T), 'triangles, open edges', bad)
    T, bad = watertight(be.finalize(be.ev(we.build_lid(P, L))))
    top = T[:, :, 2].max()
    T = np.stack([T[:, :, 0], -T[:, :, 1], top - T[:, :, 2]], -1)     # 180 deg about X: top face onto Z = 0
    write_stl(T, os.path.join(a.out, 'wrist_enclosure_lid.stl'), 'wrist_enclosure_lid (mm, top face down)')
    print('lid:', len(T), 'triangles, open edges', bad)
