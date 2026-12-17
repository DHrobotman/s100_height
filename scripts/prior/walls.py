"""Independent vertical support in gravity-aligned PCD and LiDAR scans."""
from collections import deque

import numpy as np
from scipy.ndimage import binary_closing, convolve
from scipy.spatial import cKDTree

from terrain import HEIGHT, WIDTH, SIZE, apply

WALL_Z = 1.0  # relative to base_link_fix, not height above the floor
PCD_WALL, LIDAR_WALL = 6, 7
_LINES = (np.ones((1, 4), bool), np.ones((4, 1), bool),
          np.eye(3, dtype=bool), np.fliplr(np.eye(3, dtype=bool)))


def columns(xyz):
    """Return x,y,lower,upper for tall runs. Each 10 cm level votes once."""
    if not np.isfinite(xyz).all():
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if len(xyz) < 6:
        return np.empty((0, 4))
    # Shift into unsigned coordinates before packing like terrain.keys.
    if np.max(np.abs(xyz)) > 50000:
        raise ValueError('invalid wall point')
    ijk = np.floor(xyz*10).astype(np.int64) + (1 << 20)
    x, y, z = ijk.T
    k = np.unique((x << 42) | (y << 21) | z)
    # Split at gaps > 20 cm so floor + ceiling cannot create a wall.
    col = k >> 21
    start = np.r_[0, np.flatnonzero((col[1:] != col[:-1]) | (np.diff(k) > 3))+1]
    end = np.r_[start[1:], len(k)]-1
    use = (end-start >= 5) & (k[end]-k[start] >= 7)
    lo, hi = k[start[use]], k[end[use]]
    mask = (1 << 21)-1
    return (np.column_stack((lo >> 42, (lo >> 21) & mask, lo & mask, hi & mask))
            - (1 << 20) + .5)*.1


def complete(mask):
    """Keep supported faces and bridge only short, two-sided gaps."""
    m = mask.reshape(HEIGHT, WIDTH)
    near = convolve(m.astype(np.uint8), np.ones((3, 3), np.uint8), mode='constant')
    face = m & (near >= 2)
    if not face.any():
        return face.ravel()
    # Close each direction independently on measured faces. Never grow from
    # inferred cells, flood an enclosed room or extend a single face into shadow.
    out = face.copy()
    for line in _LINES:
        out |= binary_closing(face, structure=line)
    return out.ravel()


def project(runs, base, ground, shift=0.):
    """Use the footprint at body height, accounting for small map tilts."""
    mask = np.zeros(SIZE, bool)
    if not len(runs):
        return mask
    local = apply(np.linalg.inv(base), runs[:, :3])
    low = local[:, 2]
    x, y = (local[:, :2]-low[:, None]*base[2, :2]/base[2, 2]).T
    high = low+(runs[:, 3]-runs[:, 2])*base[2, 2]
    ix = np.floor(x*10+5.5).astype(int)
    iy = np.floor(y*10+30).astype(int)
    valid = ((ix>=0) & (ix<WIDTH) & (iy>=0) & (iy<HEIGHT) &
             (low+shift <= ground+.4) & (high+shift >= ground+.8))
    mask[iy[valid]*WIDTH + ix[valid]] = True
    return complete(mask)


class WallMap:
    def __init__(self, xyz):
        self.runs = columns(xyz)
        self.tree = cKDTree(self.runs[:, :2])

    def crop(self, base, ground=-.38, shift=0.):
        sel = self.tree.query_ball_point(base[:2, 3], 5.3)
        return project(self.runs[sel], base, ground, shift)


class LiveWalls:
    def __init__(self):
        self.scans = deque(maxlen=4)

    def add(self, stamp, xyz):
        if not self.scans or stamp > self.scans[-1][0]:
            self.scans.append((stamp, columns(xyz)))

    def crop(self, base, stamp, ground=-.38):
        ages = np.full(SIZE, np.nan)
        if base is not None:
            for t, runs in self.scans:
                if 0 <= stamp-t <= 300_000_000:
                    ages[project(runs, base, ground)] = (stamp-t)*1e-9
        return np.isfinite(ages), ages


def overlay(z, source, static, lidar):
    """Apply only after bias, conflict and fallback decisions."""
    z, source = z.copy(), source.copy()
    z[lidar | static] = WALL_Z
    source[lidar] = LIDAR_WALL
    source[static] = PCD_WALL
    return z, source
