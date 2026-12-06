"""Tiny signed-distance-field toolkit on numpy grids: 2D profiles, extrusion, CSG, marching cubes, STL export."""
import numpy as np
from functools import reduce
from skimage.measure import marching_cubes

class Grid:
    def __init__(self, xr, yr, zr, res):
        self.res = res
        self.x = np.arange(xr[0], xr[1]+res/2, res, dtype=np.float32)
        self.y = np.arange(yr[0], yr[1]+res/2, res, dtype=np.float32)
        self.z = np.arange(zr[0], zr[1]+res/2, res, dtype=np.float32)
        self.X, self.Y = np.meshgrid(self.x, self.y, indexing='ij')
        self.Z = self.z

def U(*a): return reduce(np.minimum, a)
def I(*a): return reduce(np.maximum, a)
def D(a, *b): return reduce(lambda p, q: np.maximum(p, -q), b, a)
def smin(a, b, k):
    h = np.clip(0.5+0.5*(b-a)/k, 0, 1)
    return b*(1-h) + a*h - k*h*(1-h)

def circle(g, cx, cy, r): return np.hypot(g.X-cx, g.Y-cy) - r
def rbox(g, cx, cy, hx, hy, r=0.0):
    qx = np.abs(g.X-cx)-(hx-r); qy = np.abs(g.Y-cy)-(hy-r)
    return np.hypot(np.maximum(qx,0), np.maximum(qy,0)) + np.minimum(np.maximum(qx,qy),0) - r
def ellipse(g, cx, cy, a, b, ang=0.0):
    t = np.radians(ang); dx, dy = g.X-cx, g.Y-cy
    u = dx*np.cos(t)+dy*np.sin(t); v = -dx*np.sin(t)+dy*np.cos(t)
    return (np.hypot(u/a, v/b)-1)*min(a, b)
def polygon(g, pts):
    P = np.asarray(pts, np.float64); X, Y = g.X, g.Y
    d = np.full(np.broadcast(X, Y).shape, np.inf); s = np.ones_like(d)
    n = len(P)
    for i in range(n):
        a, b = P[i], P[i-1]
        ex, ey = b-a; wx, wy = X-a[0], Y-a[1]
        h = np.clip((wx*ex+wy*ey)/(ex*ex+ey*ey), 0, 1)
        d = np.minimum(d, (wx-ex*h)**2+(wy-ey*h)**2)
        c1 = Y >= a[1]; c2 = Y < b[1]; c3 = ex*wy > ey*wx
        flip = (c1 & c2 & c3) | (~c1 & ~c2 & ~c3)
        s = np.where(flip, -s, s)
    return (s*np.sqrt(d)).astype(np.float32)
def ext(g, d2, z0, z1):
    d2 = d2[:, :, None] if d2.ndim == 2 else d2
    dz = np.maximum(z0-g.Z, g.Z-z1)[None, None, :]
    return (np.minimum(np.maximum(d2, dz), 0) + np.hypot(np.maximum(d2,0), np.maximum(dz,0))).astype(np.float32)

def mesh(g, vol):
    v, f, _, _ = marching_cubes(np.asarray(vol, np.float32), 0.0, spacing=(g.res,)*3, gradient_direction='descent')
    return (v + np.array([g.x[0], g.y[0], g.z[0]])).astype(np.float32), f
def write_stl(fn, v, f):
    t = v[f]; n = np.cross(t[:,1]-t[:,0], t[:,2]-t[:,0])
    n /= np.linalg.norm(n, axis=1, keepdims=True)+1e-12
    data = np.zeros(len(f), dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
    data['n'] = n; data['v'] = t
    with open(fn, 'wb') as fh:
        fh.write(b'\0'*80); fh.write(np.uint32(len(f)).tobytes()); fh.write(data.tobytes())
def volume(v, f):
    t = v[f].astype(np.float64)
    return np.einsum('ij,ij->i', t[:,0], np.cross(t[:,1], t[:,2])).sum()/6
