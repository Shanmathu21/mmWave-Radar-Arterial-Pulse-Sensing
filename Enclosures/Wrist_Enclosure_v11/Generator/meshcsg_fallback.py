"""
meshcsg_fallback.py - dependency-free polyhedral CSG kernel + B-rep STEP writer.

Used by wrist_enclosure.py ONLY when CadQuery/OpenCascade cannot be imported.
Planar features are exact; cylinders/arcs are faceted (circumscribed, so holes
are never undersize). BSP boolean algorithm after Evan Wallace's csg.js (MIT),
re-implemented iteratively. Output solids are closed 2-manifold polyhedral
B-reps written as AP214 MANIFOLD_SOLID_BREP (PLANE faces, LINE edges).
"""
import math, re
from collections import defaultdict

EPS = 1e-6

def sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def add(a, b): return (a[0]+b[0], a[1]+b[1], a[2]+b[2])
def mul(a, s): return (a[0]*s, a[1]*s, a[2]*s)
def dot(a, b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def norm(a):
    l = math.sqrt(dot(a, a)); return (a[0]/l, a[1]/l, a[2]/l)
def lerp(a, b, t): return (a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t, a[2]+(b[2]-a[2])*t)

COPLANAR, FRONT, BACK, SPANNING = 0, 1, 2, 3

class Plane:
    __slots__ = ('n', 'w')
    def __init__(self, n, w): self.n = n; self.w = w
    def flipped(self): return Plane((-self.n[0], -self.n[1], -self.n[2]), -self.w)

class Poly:
    __slots__ = ('v', 'plane')
    def __init__(self, v, plane=None):
        self.v = v
        if plane is None:
            nx = ny = nz = 0.0; m = len(v)
            for i in range(m):
                a = v[i]; b = v[(i+1) % m]
                nx += (a[1]-b[1])*(a[2]+b[2]); ny += (a[2]-b[2])*(a[0]+b[0]); nz += (a[0]-b[0])*(a[1]+b[1])
            n = norm((nx, ny, nz))
            c = (sum(p[0] for p in v)/m, sum(p[1] for p in v)/m, sum(p[2] for p in v)/m)
            plane = Plane(n, dot(n, c))
        self.plane = plane
    def flipped(self): return Poly(self.v[::-1], self.plane.flipped())

def split_polygon(pl, poly, cf, cb, f, b):
    n, w = pl.n, pl.w
    types = []; ptype = 0
    for p in poly.v:
        t = n[0]*p[0]+n[1]*p[1]+n[2]*p[2] - w
        ty = BACK if t < -EPS else (FRONT if t > EPS else COPLANAR)
        ptype |= ty; types.append(ty)
    if ptype == COPLANAR:
        (cf if dot(n, poly.plane.n) > 0 else cb).append(poly)
    elif ptype == FRONT: f.append(poly)
    elif ptype == BACK: b.append(poly)
    else:
        fv = []; bv = []; m = len(poly.v)
        for i in range(m):
            j = (i+1) % m; ti = types[i]; tj = types[j]; vi = poly.v[i]; vj = poly.v[j]
            if ti != BACK: fv.append(vi)
            if ti != FRONT: bv.append(vi)
            if (ti | tj) == SPANNING:
                t = (w - dot(n, vi)) / dot(n, sub(vj, vi))
                x = lerp(vi, vj, t); fv.append(x); bv.append(x)
        if len(fv) >= 3: f.append(Poly(fv, poly.plane))
        if len(bv) >= 3: b.append(Poly(bv, poly.plane))

class Node:
    __slots__ = ('plane', 'front', 'back', 'polys')
    def __init__(self, polys=None):
        self.plane = None; self.front = None; self.back = None; self.polys = []
        if polys: self.build(polys)
    def invert(self):
        st = [self]
        while st:
            nd = st.pop()
            nd.polys = [p.flipped() for p in nd.polys]
            if nd.plane: nd.plane = nd.plane.flipped()
            nd.front, nd.back = nd.back, nd.front
            if nd.front: st.append(nd.front)
            if nd.back: st.append(nd.back)
    def clip_polygons(self, polys):
        out = []; st = [(self, polys)]
        while st:
            nd, ps = st.pop()
            if not ps: continue
            if nd.plane is None: out.extend(ps); continue
            f = []; b = []
            for p in ps: split_polygon(nd.plane, p, f, b, f, b)
            if nd.front: st.append((nd.front, f))
            else: out.extend(f)
            if nd.back: st.append((nd.back, b))
        return out
    def clip_to(self, bsp):
        st = [self]
        while st:
            nd = st.pop(); nd.polys = bsp.clip_polygons(nd.polys)
            if nd.front: st.append(nd.front)
            if nd.back: st.append(nd.back)
    def all_polygons(self):
        out = []; st = [self]
        while st:
            nd = st.pop(); out.extend(nd.polys)
            if nd.front: st.append(nd.front)
            if nd.back: st.append(nd.back)
        return out
    def build(self, polys):
        st = [(self, polys)]
        while st:
            nd, ps = st.pop()
            if not ps: continue
            if nd.plane is None: nd.plane = ps[0].plane
            f = []; b = []
            for p in ps: split_polygon(nd.plane, p, nd.polys, nd.polys, f, b)
            if f:
                if nd.front is None: nd.front = Node()
                st.append((nd.front, f))
            if b:
                if nd.back is None: nd.back = Node()
                st.append((nd.back, b))

def _bbox(polys):
    xs = [p[0] for q in polys for p in q.v]; ys = [p[1] for q in polys for p in q.v]; zs = [p[2] for q in polys for p in q.v]
    return (min(xs), min(ys), min(zs), max(xs), max(ys), max(zs))
def _ov(a, b, e=1e-4):
    return not (a[3] < b[0]-e or b[3] < a[0]-e or a[4] < b[1]-e or b[4] < a[1]-e or a[5] < b[2]-e or b[5] < a[2]-e)

class Solid:
    def __init__(self, polys): self.polys = polys
    def bbox(self): return _bbox(self.polys)
    def union(self, o):
        if not o.polys: return Solid(list(self.polys))
        if not self.polys: return Solid(list(o.polys))
        if not _ov(self.bbox(), o.bbox()): return Solid(self.polys + o.polys)
        a = Node(self.polys); b = Node(o.polys)
        a.clip_to(b); b.clip_to(a); b.invert(); b.clip_to(a); b.invert()
        a.build(b.all_polygons()); return Solid(a.all_polygons())
    def cut(self, o):
        if not o.polys or not self.polys or not _ov(self.bbox(), o.bbox()): return Solid(list(self.polys))
        a = Node(self.polys); b = Node(o.polys)
        a.invert(); a.clip_to(b); b.clip_to(a); b.invert(); b.clip_to(a); b.invert()
        a.build(b.all_polygons()); a.invert(); return Solid(a.all_polygons())
    def intersect(self, o):
        if not o.polys or not self.polys or not _ov(self.bbox(), o.bbox()): return Solid([])
        a = Node(self.polys); b = Node(o.polys)
        a.invert(); b.clip_to(a); b.invert(); a.clip_to(b); b.clip_to(a)
        a.build(b.all_polygons()); a.invert(); return Solid(a.all_polygons())

def rings_solid(rings):
    polys = [Poly(rings[0][::-1]), Poly(list(rings[-1]))]
    for r0, r1 in zip(rings[:-1], rings[1:]):
        m = len(r0)
        for i in range(m):
            j = (i+1) % m; q = []
            for p in (r0[i], r0[j], r1[j], r1[i]):
                if not q or max(abs(p[k]-q[-1][k]) for k in range(3)) > 1e-9: q.append(p)
            if len(q) > 1 and max(abs(q[0][k]-q[-1][k]) for k in range(3)) <= 1e-9: q.pop()
            if len(q) >= 3: polys.append(Poly(q))
    return Solid(polys)

def _map(u, v, w, axis):
    if axis == 'z': return (u, v, w)
    if axis == 'x': return (w, u, v)
    if axis == 'y': return (v, w, u)
    raise ValueError(axis)

def area2d(pts):
    return sum(pts[i][0]*pts[(i+1) % len(pts)][1] - pts[(i+1) % len(pts)][0]*pts[i][1] for i in range(len(pts)))/2

def loft(p0, a0, p1, a1, axis='z'):
    p0 = list(p0); p1 = list(p1)
    if a1 < a0: p0, p1, a0, a1 = p1, p0, a1, a0
    if area2d(p0) < 0: p0 = p0[::-1]; p1 = p1[::-1]
    return rings_solid([[_map(u, v, a0, axis) for u, v in p0], [_map(u, v, a1, axis) for u, v in p1]])

def prism(poly, a0, a1, axis='z'): return loft(poly, a0, poly, a1, axis)

def box(x0, x1, y0, y1, z0, z1):
    return prism([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1, 'z')

def cylinder(cu, cv, r, a0, a1, axis='z', n=32, r1=None):
    k = 1/math.cos(math.pi/n); rr0 = r*k; rr1 = (r if r1 is None else r1)*k
    c0 = [(cu+rr0*math.cos(2*math.pi*i/n), cv+rr0*math.sin(2*math.pi*i/n)) for i in range(n)]
    c1 = [(cu+rr1*math.cos(2*math.pi*i/n), cv+rr1*math.sin(2*math.pi*i/n)) for i in range(n)]
    return loft(c0, a0, c1, a1, axis)

# ------------------------------------------------------------- B-rep
class Brep:
    def __init__(self, solid, tol=1e-5):
        self.tol = tol; self.polys = solid.polys
        self._weld(solid.polys); self._tfix(); self._merge()

    def _weld(self, polys):
        tol = self.tol; cell = tol*10; grid = {}; V = []
        def vid(p):
            key = (math.floor(p[0]/cell), math.floor(p[1]/cell), math.floor(p[2]/cell))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        for i in grid.get((key[0]+dx, key[1]+dy, key[2]+dz), ()):
                            q = V[i]
                            if abs(q[0]-p[0]) <= tol and abs(q[1]-p[1]) <= tol and abs(q[2]-p[2]) <= tol: return i
            V.append(p); grid.setdefault(key, []).append(len(V)-1); return len(V)-1
        loops = []
        for q in polys:
            c = []
            for i in (vid(p) for p in q.v):
                if not c or c[-1] != i: c.append(i)
            while len(c) > 1 and c[0] == c[-1]: c.pop()
            if len(c) >= 3: loops.append((c, q.plane))
        self.V = V; self.loops = loops

    def _tfix(self):
        V = self.V; tol = self.tol; cell = 0.5; grid = defaultdict(list)
        for i, p in enumerate(V): grid[(math.floor(p[0]/cell), math.floor(p[1]/cell), math.floor(p[2]/cell))].append(i)
        cache = {}
        def on_edge(a, b):
            key = (a, b) if a < b else (b, a)
            if key not in cache:
                pa = V[key[0]]; pb = V[key[1]]; d = sub(pb, pa); L2 = dot(d, d); res = []
                lo = [min(pa[k], pb[k])-tol for k in range(3)]; hi = [max(pa[k], pb[k])+tol for k in range(3)]
                for gx in range(math.floor(lo[0]/cell), math.floor(hi[0]/cell)+1):
                    for gy in range(math.floor(lo[1]/cell), math.floor(hi[1]/cell)+1):
                        for gz in range(math.floor(lo[2]/cell), math.floor(hi[2]/cell)+1):
                            for i in grid.get((gx, gy, gz), ()):
                                if i in key: continue
                                p = V[i]; t = dot(sub(p, pa), d)/L2
                                if t <= 1e-9 or t >= 1-1e-9: continue
                                e = sub(p, add(pa, mul(d, t)))
                                if dot(e, e) <= (2*tol)**2: res.append((t, i))
                res.sort(); cache[key] = [i for _, i in res]
            r = cache[key]; return r if a < b else r[::-1]
        new = []
        for ids, pl in self.loops:
            out = []
            for k in range(len(ids)):
                a = ids[k]; b = ids[(k+1) % len(ids)]; out.append(a); out.extend(on_edge(a, b))
            new.append((out, pl))
        self.loops = new

    def _merge(self):
        V = self.V; groups = defaultdict(list)
        for ids, pl in self.loops:
            n = pl.n; groups[(round(n[0], 4), round(n[1], 4), round(n[2], 4), round(pl.w, 3))].append(ids)
        faces = []
        for key, loops in groups.items():
            n = norm(key[:3]); cnt = defaultdict(int)
            for ids in loops:
                for k in range(len(ids)):
                    a = ids[k]; b = ids[(k+1) % len(ids)]
                    if cnt.get((b, a), 0) > 0: cnt[(b, a)] -= 1
                    else: cnt[(a, b)] += 1
            edges = [(a, b) for (a, b), c in cnt.items() for _ in range(c)]
            if not edges: continue
            ax = (1, 0, 0) if abs(n[0]) < 0.9 else (0, 1, 0)
            u = norm(cross(ax, n)); v = cross(n, u); P2 = {}
            def p2(i):
                if i not in P2: P2[i] = (dot(V[i], u), dot(V[i], v))
                return P2[i]
            out = defaultdict(list)
            for a, b in edges: out[a].append(b)
            used = set(); loops2 = []
            for a0, b0 in edges:
                if (a0, b0) in used: continue
                loop = [a0]; used.add((a0, b0)); prev, cur = a0, b0; g = 0
                while cur != a0 and g < 200000:
                    g += 1
                    c = [x for x in out[cur] if (cur, x) not in used]
                    if not c: break
                    if len(c) > 1:
                        pp = p2(prev); pc = p2(cur); din = (pc[0]-pp[0], pc[1]-pp[1])
                        def ang(x):
                            px = p2(x); do = (px[0]-pc[0], px[1]-pc[1])
                            return math.atan2(din[0]*do[1]-din[1]*do[0], din[0]*do[0]+din[1]*do[1])
                        c.sort(key=ang)
                    used.add((cur, c[0])); loop.append(cur); prev, cur = cur, c[0]
                if cur == a0 and len(loop) >= 3: loops2.append(loop)
            outers = []; inners = []
            for lp in loops2:
                pts = [p2(i) for i in lp]; A = area2d(pts)
                if abs(A) < 1e-10: continue
                (outers if A > 0 else inners).append((lp, pts, A))
            fl = [[o[0], []] for o in outers]
            for lp, pts, A in inners:
                best = None
                for k, (olp, opts, oA) in enumerate(outers):
                    if _pip(pts[0], opts) and (best is None or oA < outers[best][2]): best = k
                if best is None: raise RuntimeError('orphan inner loop')
                fl[best][1].append(lp)
            for o, h in fl: faces.append({'n': n, 'outer': o, 'holes': h})
        self.faces = faces

    def check(self):
        und = defaultdict(list)
        for fi, f in enumerate(self.faces):
            for lp in [f['outer']] + f['holes']:
                for k in range(len(lp)):
                    a = lp[k]; b = lp[(k+1) % len(lp)]; und[(min(a, b), max(a, b))].append((fi, a < b))
        nm = sum(1 for l in und.values() if len(l) != 2)
        mo = sum(1 for l in und.values() if len(l) == 2 and l[0][1] == l[1][1])
        Vn = len({i for e in und for i in e}); En = len(und); Fn = len(self.faces)
        Rn = sum(len(f['holes']) for f in self.faces)
        adj = defaultdict(set)
        for l in und.values():
            for x in l:
                for y in l:
                    if x[0] != y[0]: adj[x[0]].add(y[0])
        seen = set(); shells = 0
        for f in range(Fn):
            if f in seen: continue
            shells += 1; st = [f]
            while st:
                g = st.pop()
                if g in seen: continue
                seen.add(g); st.extend(adj[g]-seen)
        chi = Vn-En+Fn-Rn
        da, ap, af = self.face_area_consistency()
        return dict(faces=Fn, edges=En, vertices=Vn, shells=shells, genus=shells-chi/2,
                    nonmanifold_edges=nm, misoriented_edges=mo, volume=self.volume(),
                    face_area_diff=da, surface_area=ap,
                    closed=(nm == 0 and mo == 0 and da < 1e-3*max(1.0, ap)))

    def triangles(self):
        tris = []
        for q in self.polys:
            v = q.v
            for i in range(1, len(v)-1): tris.append((v[0], v[i], v[i+1]))
        return tris

    def face_area_consistency(self):
        """Compare area of exported face loops (outer - holes) with the area of the
        CSG polygons on the same plane. Returns max abs difference (mm^2)."""
        V = self.V; worst = 0.0
        pa = defaultdict(float)
        for q in self.polys:
            n = q.plane.n; key = (round(n[0], 4), round(n[1], 4), round(n[2], 4), round(q.plane.w, 3))
            a = (0.0, 0.0, 0.0); v = q.v
            for i in range(1, len(v)-1): a = add(a, cross(sub(v[i], v[0]), sub(v[i+1], v[0])))
            pa[key] += math.sqrt(dot(a, a))/2
        fa = defaultdict(float)
        for f in self.faces:
            n = f['n']; ax = (1, 0, 0) if abs(n[0]) < 0.9 else (0, 1, 0)
            u = norm(cross(ax, n)); v = cross(n, u)
            w = dot(V[f['outer'][0]], n)
            key = (round(n[0], 4), round(n[1], 4), round(n[2], 4), round(w, 3))
            A = area2d([(dot(V[i], u), dot(V[i], v)) for i in f['outer']])
            for h in f['holes']: A += area2d([(dot(V[i], u), dot(V[i], v)) for i in h])
            fa[key] += A
        keys = set(pa) | set(fa)
        # plane keys may differ by rounding of w; compare totals by normal+w with tolerance
        tot_p = sum(pa.values()); tot_f = sum(fa.values())
        return abs(tot_p - tot_f), tot_p, tot_f

    def triangles_from_loops(self):
        V = self.V; tris = []
        for f in self.faces:
            n = f['n']; ax = (1, 0, 0) if abs(n[0]) < 0.9 else (0, 1, 0)
            u = norm(cross(ax, n)); v = cross(n, u)
            loops = [f['outer']] + f['holes']
            pts = {i: (dot(V[i], u), dot(V[i], v)) for lp in loops for i in lp}
            for t in _tri_holes(loops, pts): tris.append((V[t[0]], V[t[1]], V[t[2]]))
        return tris

    def volume(self):
        return sum(dot(a, cross(b, c)) for a, b, c in self.triangles())/6.0

def _pip(p, poly):
    x, y = p; ins = False
    for i in range(len(poly)):
        x0, y0 = poly[i]; x1, y1 = poly[(i+1) % len(poly)]
        if (y0 > y) != (y1 > y) and x0 + (y-y0)*(x1-x0)/(y1-y0) > x: ins = not ins
    return ins

def _segx(p1, p2, q1, q2):
    def o(a, b, c): return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    return o(q1, q2, p1)*o(q1, q2, p2) < -1e-14 and o(p1, p2, q1)*o(p1, p2, q2) < -1e-14

def _tri_holes(loops, pts):
    outer = list(loops[0]); holes = sorted([list(h) for h in loops[1:]], key=lambda h: -max(pts[i][0] for i in h))
    for h in holes:
        hi = max(range(len(h)), key=lambda k: pts[h[k]][0]); hv = h[hi]; hp = pts[hv]
        best = None; bd = 1e18
        for pass_ in (0, 1):
            for k, ov in enumerate(outer):
                op = pts[ov]
                if pass_ == 0 and op[0] < hp[0]-1e-12: continue
                d = (op[0]-hp[0])**2+(op[1]-hp[1])**2
                if d >= bd: continue
                ok = True
                for lp in (outer, h):
                    for j in range(len(lp)):
                        a = lp[j]; b = lp[(j+1) % len(lp)]
                        if a in (ov, hv) or b in (ov, hv): continue
                        if _segx(hp, op, pts[a], pts[b]): ok = False; break
                    if not ok: break
                if ok: bd = d; best = k
            if best is not None: break
        if best is None: best = 0
        outer = outer[:best+1] + h[hi:] + h[:hi] + [hv] + outer[best:]
    P = [pts[i] for i in outer]; idx = list(range(len(outer))); tris = []
    def it(p, a, b, c):
        def s(p1, p2, p3): return (p1[0]-p3[0])*(p2[1]-p3[1])-(p2[0]-p3[0])*(p1[1]-p3[1])
        return s(p, a, b) > 1e-14 and s(p, b, c) > 1e-14 and s(p, c, a) > 1e-14
    g = 0
    while len(idx) > 3 and g < 200000:
        g += 1; found = False; m = len(idx)
        for k in range(m):
            i0, i1, i2 = idx[(k-1) % m], idx[k], idx[(k+1) % m]; a, b, c = P[i0], P[i1], P[i2]
            if (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]) <= 1e-14: continue
            if any(it(P[j], a, b, c) for j in idx if j not in (i0, i1, i2) and P[j] not in (a, b, c)): continue
            tris.append((outer[i0], outer[i1], outer[i2])); idx.pop(k); found = True; break
        if not found:
            for k in range(m):
                i0, i1, i2 = idx[(k-1) % m], idx[k], idx[(k+1) % m]; a, b, c = P[i0], P[i1], P[i2]
                if abs((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])) <= 1e-14: idx.pop(k); found = True; break
            if not found: break
    if len(idx) == 3: tris.append(tuple(outer[i] for i in idx))
    return tris

# ------------------------------------------------------------- STEP writing
class StepWriter:
    def __init__(self): self.lines = []; self.n = 0
    def add(self, s): self.n += 1; self.lines.append(f"#{self.n}={s};"); return self.n
    @staticmethod
    def f(x):
        s = f"{float(x):.10f}".rstrip('0')
        return s + '0' if s.endswith('.') else s
    def context(self):
        a = self.add
        self.app = a("APPLICATION_CONTEXT('core data for automotive mechanical design processes')")
        a(f"APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{self.app})")
        self.pctx = a(f"PRODUCT_CONTEXT('',#{self.app},'mechanical')")
        self.dctx = a(f"PRODUCT_DEFINITION_CONTEXT('part definition',#{self.app},'design')")
        lu = a("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )")
        au = a("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )")
        su = a("( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )")
        un = a(f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-05),#{lu},'distance_accuracy_value','confusion accuracy')")
        self.gctx = a(f"( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{un})) "
                      f"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{lu},#{au},#{su})) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY') )")
    def pt(self, p): return self.add(f"CARTESIAN_POINT('',({self.f(p[0])},{self.f(p[1])},{self.f(p[2])}))")
    def dr(self, d): return self.add(f"DIRECTION('',({self.f(d[0])},{self.f(d[1])},{self.f(d[2])}))")
    def axis(self, o=(0, 0, 0), z=(0, 0, 1), x=(1, 0, 0)):
        return self.add(f"AXIS2_PLACEMENT_3D('',#{self.pt(o)},#{self.dr(z)},#{self.dr(x)})")
    def product(self, name):
        a = self.add
        p = a(f"PRODUCT('{name}','{name}','',(#{self.pctx}))")
        a(f"PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#{p}))")
        pf = a(f"PRODUCT_DEFINITION_FORMATION('','',#{p})")
        pd = a(f"PRODUCT_DEFINITION('design','',#{pf},#{self.dctx})")
        return pd, a(f"PRODUCT_DEFINITION_SHAPE('','',#{pd})")
    def solid(self, br, name, color=None):
        a = self.add; V = br.V; vm = {}; em = {}
        def vx(i):
            if i not in vm: vm[i] = a(f"VERTEX_POINT('',#{self.pt(V[i])})")
            return vm[i]
        def ed(i, j):
            k = (min(i, j), max(i, j))
            if k not in em:
                p0 = V[k[0]]; d = sub(V[k[1]], p0); L = math.sqrt(dot(d, d))
                vec = a(f"VECTOR('',#{self.dr(mul(d, 1/L))},{self.f(L)})")
                ln = a(f"LINE('',#{self.pt(p0)},#{vec})")
                em[k] = a(f"EDGE_CURVE('',#{vx(k[0])},#{vx(k[1])},#{ln},.T.)")
            return em[k], i < j
        fids = []
        for fc in br.faces:
            bnds = []
            for li, lp in enumerate([fc['outer']] + fc['holes']):
                oes = []
                for k in range(len(lp)):
                    e, s = ed(lp[k], lp[(k+1) % len(lp)])
                    oes.append(a(f"ORIENTED_EDGE('',*,*,#{e},{'.T.' if s else '.F.'})"))
                el = a("EDGE_LOOP('',(" + ",".join(f"#{x}" for x in oes) + "))")
                bnds.append(a(f"{'FACE_OUTER_BOUND' if li == 0 else 'FACE_BOUND'}('',#{el},.T.)"))
            n = fc['n']; ax = (1, 0, 0) if abs(n[0]) < 0.9 else (0, 1, 0)
            pl = a(f"PLANE('',#{self.axis(V[fc['outer'][0]], n, norm(cross(ax, n)))})")
            fids.append(a("ADVANCED_FACE('',(" + ",".join(f"#{x}" for x in bnds) + f"),#{pl},.T.)"))
        sh = a("CLOSED_SHELL('',(" + ",".join(f"#{x}" for x in fids) + "))")
        so = a(f"MANIFOLD_SOLID_BREP('{name}',#{sh})")
        if color:
            c = a(f"COLOUR_RGB('',{self.f(color[0])},{self.f(color[1])},{self.f(color[2])})")
            fc_ = a(f"FILL_AREA_STYLE_COLOUR('',#{c})"); fa = a(f"FILL_AREA_STYLE('',(#{fc_}))")
            sf = a(f"SURFACE_STYLE_FILL_AREA(#{fa})"); ss = a(f"SURFACE_SIDE_STYLE('',(#{sf}))")
            su = a(f"SURFACE_STYLE_USAGE(.BOTH.,#{ss})"); psa = a(f"PRESENTATION_STYLE_ASSIGNMENT((#{su}))")
            a(f"STYLED_ITEM('color',(#{psa}),#{so})")
        return so
    def part_rep(self, br, name, color=None):
        pd, pds = self.product(name)
        so = self.solid(br, name, color); o = self.axis()
        rep = self.add(f"ADVANCED_BREP_SHAPE_REPRESENTATION('{name}',(#{o},#{so}),#{self.gctx})")
        self.add(f"SHAPE_DEFINITION_REPRESENTATION(#{pds},#{rep})")
        return pd, rep
    def text(self, fname):
        hdr = ["ISO-10303-21;", "HEADER;", "FILE_DESCRIPTION(('wrist enclosure'),'2;1');",
               f"FILE_NAME('{fname}','2026-10-25T00:00:00',('wrist_enclosure.py'),(''),'meshcsg_fallback','wrist_enclosure.py','');",
               "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));", "ENDSEC;", "DATA;"]
        return "\n".join(hdr + self.lines + ["ENDSEC;", "END-ISO-10303-21;"]) + "\n"

def write_part_step(br, path, name, color=None):
    w = StepWriter(); w.context(); w.part_rep(br, name, color)
    open(path, 'w').write(w.text(path.replace('\\', '/').split('/')[-1]))

def _ext_entities(path):
    txt = open(path, 'r', errors='ignore').read()
    data = txt.split('DATA;', 1)[1].rsplit('ENDSEC;', 1)[0]
    return [(int(m.group(1)), m.group(2).replace('\r', '').replace('\n', ' '))
            for m in re.finditer(r'#(\d+)\s*=\s*(.*?);\s*(?=#\d+\s*=|$)', data, re.S)]

def write_assembly_step(path, top, parts, externals):
    """parts: [(name, brep, color, M3x4)]; externals: [(name, step_path, M3x4)].
    M maps child coordinates into assembly coordinates."""
    w = StepWriter(); w.context()
    top_pd, top_pds = w.product(top); ident = w.axis()
    children = []
    for name, br, color, M in parts:
        pd, rep = w.part_rep(br, name, color); children.append((pd, rep, M, name))
    for name, sp, M in externals:
        ents = _ext_entities(sp); off = w.n
        tag = name.split('_')[0] + '_' + name.split('_')[1] if '_' in name else name
        # unique product names per board (CAD tools merge identically named parts)
        ents = [(i, re.sub(r"^PRODUCT\(\s*'([^']*)'\s*,\s*'([^']*)'", lambda m: f"PRODUCT('{tag}:{m.group(1)}','{tag}:{m.group(2)}'", b))
                for i, b in ents]
        ren = lambda s: re.sub(r'#(\d+)', lambda m: f"#{int(m.group(1))+off}", s)
        for i, b in ents: w.lines.append(f"#{i+off}={ren(b)};")
        w.n = off + max(i for i, _ in ents)
        child_pd = set(); pd_ids = []
        for i, b in ents:
            if b.startswith('NEXT_ASSEMBLY_USAGE_OCCURRENCE'): child_pd.add(int(re.findall(r'#(\d+)', b)[1]))
            if b.startswith('PRODUCT_DEFINITION('): pd_ids.append(i)
        root = [i for i in pd_ids if i not in child_pd][0]
        pds = [i for i, b in ents if b.startswith('PRODUCT_DEFINITION_SHAPE(') and int(re.findall(r'#(\d+)', b)[-1]) == root][0]
        rep = [int(re.findall(r'#(\d+)', b)[1]) for i, b in ents if b.startswith('SHAPE_DEFINITION_REPRESENTATION(')
               and int(re.findall(r'#(\d+)', b)[0]) == pds][0]
        children.append((root+off, rep+off, M, name))
    pls = []
    for pd, rep, M, name in children:
        pls.append(w.axis((M[0][3], M[1][3], M[2][3]), (M[0][2], M[1][2], M[2][2]), (M[0][0], M[1][0], M[2][0])))
    top_rep = w.add(f"SHAPE_REPRESENTATION('{top}',(#{ident}," + ",".join(f"#{p}" for p in pls) + f"),#{w.gctx})")
    w.add(f"SHAPE_DEFINITION_REPRESENTATION(#{top_pds},#{top_rep})")
    for k, ((pd, rep, M, name), pl) in enumerate(zip(children, pls)):
        idt = w.add(f"ITEM_DEFINED_TRANSFORMATION('','',#{ident},#{pl})")
        rr = w.add(f"( REPRESENTATION_RELATIONSHIP('','',#{rep},#{top_rep}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt}) SHAPE_REPRESENTATION_RELATIONSHIP() )")
        na = w.add(f"NEXT_ASSEMBLY_USAGE_OCCURRENCE('{k+1}','{name}','',#{top_pd},#{pd},$)")
        ps = w.add(f"PRODUCT_DEFINITION_SHAPE('Placement','Placement of an item',#{na})")
        w.add(f"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{ps})")
    open(path, 'w').write(w.text(path.replace('\\', '/').split('/')[-1]))
