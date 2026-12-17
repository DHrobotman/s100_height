"""Sparse, gravity-aligned, single-level S100 prior. All angles are radians."""
from pathlib import Path
import json
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

RES = 0.05
WIDTH, HEIGHT = 46, 60
PCD = np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('support','<u4')])
Y, X = np.mgrid[0:HEIGHT,0:WIDTH]
XY = np.column_stack((X.ravel()*.1-.5, Y.ravel()*.1-2.95))
SIZE = WIDTH*HEIGHT
AGREEMENT = .06  # metres, normal prior/live fusion tolerance


def save_pcd(path, xyz, votes):
    data = np.empty(len(xyz), PCD)
    data['x'], data['y'], data['z'] = xyz.T
    data['support'] = votes
    with open(path,'xb') as f:
        f.write(('VERSION 0.7\nFIELDS x y z support\nSIZE 4 4 4 4\nTYPE F F F U\n'
                 'COUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 'POINTS %d\nDATA binary\n' % (len(data),len(data))).encode())
        data.tofile(f)


def read_pcd(path):
    # Accept only this writer's binary schema. Never silently reinterpret a foreign PCD.
    with open(path,'rb') as f:
        info = {}
        for _ in range(32):
            parts = f.readline(1024).decode('ascii').strip().split()
            if not parts:
                raise ValueError('incomplete PCD')
            info[parts[0]] = ' '.join(parts[1:])
            if parts[0]=='DATA':
                break
        if any(info.get(k)!=v for k,v in {'DATA':'binary','FIELDS':'x y z support',
               'SIZE':'4 4 4 4','TYPE':'F F F U','COUNT':'1 1 1 1','HEIGHT':'1'}.items()):
            raise ValueError('unsupported PCD schema')
        n = int(info['POINTS'])
        if n<=0 or n!=int(info['WIDTH']) or path.stat().st_size-f.tell()!=n*16:
            raise ValueError('invalid PCD length')
        data = np.fromfile(f,PCD,n)
    xyz = np.column_stack([data[k] for k in 'xyz'])
    if not np.isfinite(xyz).all() or not (data['support']>0).all():
        raise ValueError('invalid PCD values')
    return xyz, data['support']


def planar(x,y,z,yaw):
    a = np.eye(4)
    a[:3,:3] = Rotation.from_euler('z',yaw).as_matrix()
    a[:3,3] = x,y,z
    return a


def flat(p):
    return planar(*p[:3,3], math.atan2(p[1,0],p[0,0]))


def apply(mat, xyz):
    return xyz @ mat[:3,:3].T + mat[:3,3]


def interpolate(rows, stamps, max_gap):
    # t in integer ns, xyz xyzw. No extrapolation across localization gaps.
    times = np.array([r[0] for r in rows],dtype=np.int64)
    vals = np.asarray([r[1:] for r in rows],float)
    times, i = np.unique(times,return_index=True)
    if len(times)<2:
        raise ValueError('missing pose history')
    vals = vals[i]
    stamps = np.asarray(stamps,dtype=np.int64)
    hi = np.searchsorted(times, stamps).clip(1,len(times)-1)
    valid = ((times[hi]-times[hi-1]<=max_gap)|(times[hi]==stamps)|(times[hi-1]==stamps))
    valid &= (stamps>=times[0]) & (stamps<=times[-1])
    t = (times-times[0])*1e-9
    q = ((stamps-times[0])*1e-9).clip(t[0],t[-1])
    out = np.repeat(np.eye(4)[None],len(q),0)
    out[:,:3,:3] = Slerp(t,Rotation.from_quat(vals[:,3:]))(q).as_matrix()
    out[:,:3,3] = np.stack([np.interp(q,t,v) for v in vals[:,:3].T],1)
    return out, valid


def keys(xyz):
    # Signed 21-bit voxel coordinates. Quantize in the final map frame.
    if not np.isfinite(xyz).all() or np.max(abs(xyz),initial=0)>50000:
        raise ValueError('invalid point or map origin')
    x,y,z = (np.floor(xyz/RES).astype(np.int64)+(1<<20)).T
    return (x<<42)|(y<<21)|z


def centers(k):
    v = np.stack([k>>42,(k>>21)&2097151,k&2097151],1)
    return ((v-(1<<20)+.5)*RES).astype(np.float32)


def merge(frames, minimum):
    # Each capture contributes at most one vote to each voxel.
    # Merge partial histograms in a binary tree, not a copy of all raw points.
    levels = {}
    for frame in frames:
        if not len(frame):
            continue
        k = np.unique(keys(frame))
        c = np.ones(len(k),np.uint32)
        level = 0
        while level in levels:
            b,d = levels.pop(level)
            k,inv = np.unique(np.concatenate([k,b]),return_inverse=True)
            c = np.bincount(inv.ravel(),weights=np.concatenate([c,d])).astype(np.uint32)
            level += 1
        levels[level] = (k,c)
    if not levels:
        raise ValueError('no clouds matched a pose')
    kk,cc = zip(*levels.values())
    k,inv = np.unique(np.concatenate(kk),return_inverse=True)
    c = np.bincount(inv.ravel(),weights=np.concatenate(cc)).astype(np.uint32)
    use = c>=minimum
    if not use.any():
        raise ValueError('insufficient repeated observations')
    k,c = k[use],c[use]
    # Lexicographic order means the last surviving z in each column is the top.
    top = np.r_[(k[:-1]>>21)!=(k[1:]>>21),True]
    return centers(k),c,top


def _lateral_support(k, vertical):
    """Sum same-level evidence in eight neighbouring columns, once at load."""
    score = np.zeros_like(vertical)
    count = np.zeros(len(k), np.uint8)
    # Sorted unique keys, x/y strides as in keys(). Check each pair once.
    # The coordinate bound in keys() leaves room on either side of each axis.
    dx, dy = 1 << 42, 1 << 21
    for stride in (dy, dx-dy, dx, dx+dy):
        target = k + stride
        other = np.searchsorted(k, target).clip(max=len(k)-1)
        here = np.flatnonzero(k[other] == target)
        there = other[here]
        # A single densely scanned floor neighbour must not erase a narrow
        # step. With the 1/4 weight each neighbour adds at most half a vote
        # relative to this voxel's own vertical support.
        score[here] += np.minimum(vertical[there], 2*vertical[here])
        score[there] += np.minimum(vertical[here], 2*vertical[there])
        count[here] += 1
        count[there] += 1
    return score, count


def _context_layers(xyz, votes, neighbours, adjacent, start, lengths, best, use):
    """Resolve rejected columns against nearby reliable surfaces, without growing edges."""
    ambiguous = np.flatnonzero(~use)
    if not len(ambiguous) or use.sum() < 5:
        return np.empty(0, dtype=np.intp)
    # Only original winners provide context. Never spread a recovered height.
    anchors = xyz[best[use]]
    tree = cKDTree(anchors[:, :2])
    heights = np.r_[anchors[:, 2], np.nan]
    centre = np.full(len(best), np.nan)
    for offset in range(0, len(ambiguous), 4096):
        group = ambiguous[offset:offset+4096]
        _, ids = tree.query(xyz[best[group], :2], k=32, distance_upper_bound=.16)
        enough = ids[:, 4] < len(anchors)
        if not enough.any():
            continue
        h = heights[ids[enough]]
        med = np.nanmedian(h, axis=1)
        # Reject competing levels at discontinuities, including overhangs.
        coherent = np.nanmedian(abs(h-med[:, None]), axis=1) <= .15
        centre[group[enough][coherent]] = med[coherent]

    # A horizontal patch can be a tread. A vertical face needs a continuous
    # run of at least five voxels plus support in two adjacent XY columns.
    runs = np.diff(np.r_[0, np.flatnonzero(~adjacent)+1, len(xyz)])
    face = (np.repeat(runs, runs) >= 5) & (neighbours >= 2)
    patch = neighbours >= 4
    distance = abs(xyz[:, 2]-np.repeat(centre, lengths))
    eligible = (face | patch) & (distance <= .15)
    # Rank every actual candidate in the column. Never write the median.
    merit = np.zeros(len(xyz), dtype=np.float32)
    merit[eligible] = votes[eligible]/(1+(distance[eligible]/.10)**2)
    peak = np.maximum.reduceat(merit, start)
    choice = np.flatnonzero(eligible & (merit == np.repeat(peak, lengths)))
    if not len(choice):
        return choice
    cols = np.searchsorted(start, choice, side='right')
    return choice[np.r_[cols[1:] != cols[:-1], True]]


def _surface_layers(xyz, support, context=False):
    """Keep measured heights, raw capture counts and separate ranking scores."""
    # The saved global PCD contains voxel centres. Group by integer keys even
    # if an external tool reordered them. Never count a duplicate as a vote.
    k = keys(xyz)
    if np.any(k[1:] <= k[:-1]):
        order = np.argsort(k)
        xyz, support, k = xyz[order], support[order], k[order]
        if np.any(k[1:] == k[:-1]):
            raise ValueError('duplicate global map voxel')
    columns = k >> 21
    start = np.r_[0, np.flatnonzero(columns[1:] != columns[:-1])+1]
    lengths = np.diff(np.r_[start, len(xyz)])
    # Soft support from adjacent 5 cm bins handles range noise near a voxel
    # boundary. Lateral votes can only reinforce an existing voxel.
    adjacent = (k[1:]-k[:-1] == 1) & (columns[1:] == columns[:-1])
    votes = support.astype(np.float32)
    votes[:-1] += .65*support[1:]*adjacent
    votes[1:] += .65*support[:-1]*adjacent
    lateral, neighbours = _lateral_support(k, votes)
    votes += .25*lateral
    peak = np.maximum.reduceat(votes, start)
    best = np.flatnonzero(votes == np.repeat(peak, lengths))
    best = best[np.r_[columns[best][1:] != columns[best][:-1], True]]
    # Broad columns with competing surfaces are unreliable. Leave these to
    # live observations. Preserve the higher return for a thin, tied pair.
    separated = np.abs(xyz[:,2]-np.repeat(xyz[best,2], lengths)) > 2.5*RES
    rival = np.maximum.reduceat(votes*separated, start)
    limit = np.where(neighbours[best] >= 2, .80, .70)
    use = (rival <= limit*peak) | (lengths <= 2)
    primary = best[use]
    if not context:
        return xyz[primary], support[primary], peak[use]
    secondary = _context_layers(xyz, votes, neighbours, adjacent, start, lengths, best, use)
    ids = np.r_[primary, secondary]
    return xyz[ids], support[ids], votes[ids], len(primary)


def supported_surface(xyz, support):
    return _surface_layers(xyz, support)[:2]


def layer_mean(bins, z, score):
    """Average fine cells around the strongest measured layer in each FDM cell."""
    peak = np.zeros(SIZE, score.dtype)
    np.maximum.at(peak, bins, score)
    strongest = score == peak[bins]
    anchor = np.full(SIZE, -np.inf)
    np.maximum.at(anchor, bins[strongest], z[strongest])
    # Do not average a step top and the floor into an artificial ramp.
    same = np.abs(z-anchor[bins]) <= 1.5*RES
    bins = bins[same]
    counts = np.bincount(bins, minlength=SIZE)
    sums = np.bincount(bins, weights=z[same], minlength=SIZE)
    return np.divide(sums, counts, where=counts>0,
                     out=np.full(SIZE, np.nan, np.float32))


class Terrain:
    def __init__(self, folder, global_cloud=None, *, primary_only=False):
        folder = Path(folder)
        meta = json.loads((folder/'metadata.yaml').read_text())
        if meta['format']!='s100-prior-1' or meta['resolution']!=RES:
            raise ValueError('incompatible scene')
        self.anchor = np.array(meta['start_base'],float)
        if self.anchor.shape!=(4,4) or not np.isfinite(self.anchor).all():
            raise ValueError('invalid saved start pose')
        if global_cloud is None and (folder/'global_map.pcd').is_file():
            global_cloud = read_pcd(folder/'global_map.pcd')
        if global_cloud is not None and primary_only:
            self.xyz,self.support,self.score = _surface_layers(*global_cloud)
            self.primary_count = len(self.xyz)
        elif global_cloud is not None:
            self.xyz,self.support,self.score,self.primary_count = _surface_layers(
                *global_cloud, context=True)
        else:
            self.xyz,self.support = read_pcd(folder/'elevation_map.pcd')
            self.primary_count = len(self.xyz)
            self.score = None
        self.tree = cKDTree(self.xyz[:,:2])

    def crop(self, base, live=None):
        pose = base
        idx = np.asarray(self.tree.query_ball_point(pose[:2,3],5.3), dtype=np.intp)
        local = apply(np.linalg.inv(pose), self.xyz[idx])
        x,y,z = local.T
        ix,iy = np.floor((x+.5)*10+.5).astype(int),np.floor((y+2.95)*10+.5).astype(int)
        ok = (ix>=0)&(ix<WIDTH)&(iy>=0)&(iy<HEIGHT)&(z>=-1.)&(z<=1.2)
        if self.score is not None:
            bins, z, idx = iy[ok]*WIDTH+ix[ok], z[ok], idx[ok]
            main = idx < self.primary_count
            out = layer_mean(bins[main], z[main], self.score[idx[main]])
            # Check the final 10 cm lattice. A second 5 cm column in the
            # same bin must not replace a primary or a real observation.
            missing = ~np.isfinite(out)
            if live is not None:
                missing &= ~np.isfinite(live)
            fill = ~main & missing[bins]
            if fill.any():
                extra = layer_mean(bins[fill], z[fill], self.score[idx[fill]])
                out[missing] = extra[missing]
            return out
        # A legacy 2D-only export has no layer scores. Keep its original crop.
        out = np.full(SIZE,-np.inf,np.float32)
        np.maximum.at(out,iy[ok]*WIDTH+ix[ok],z[ok])
        out[~np.isfinite(out)] = np.nan
        return out


def close_pose(a, b):
    return (np.linalg.norm(a[:3,3]-b[:3,3]) < .08 and
            (a[:3,:3] @ b[:3,:3].T).trace() > 1+2*math.cos(.05))


def register(tree, cloud, seed, tracking=False):
    """Bounded rigid ICP on a gravity-aligned local scan, allowing small tilt."""
    if len(cloud)<100:
        return None
    source = cloud[np.linspace(0,len(cloud)-1,min(2800,len(cloud)),dtype=int)]
    current = seed.copy()
    pivot = source.mean(0)
    coarse = source[np.linspace(0,len(source)-1,min(900,len(source)),dtype=int)]
    radii = (.16,.10,.08) if tracking else (.35,.25,.18,.12,.08)
    for radius in np.repeat(radii,4 if tracking else 6):
        p = apply(current,coarse if radius>.12 else source)
        dist,idx = tree.query(p,distance_upper_bound=radius)
        ok = np.isfinite(dist)
        if ok.sum()<80:
            return None
        a,b = p[ok],tree.data[idx[ok]]
        u,v = a.mean(0),b.mean(0)
        left,_,right = np.linalg.svd((a-u).T@(b-v))
        rot = right.T@left.T
        if np.linalg.det(rot)<0:
            right[-1] *= -1
            rot = right.T@left.T
        current[:3,:3] = rot@current[:3,:3]
        current[:3,3] = rot@(current[:3,3]-u)+v
    p = apply(current,source)
    dist = tree.query(p,distance_upper_bound=.10)[0]
    ok = np.isfinite(dist)
    high = p[:,2]>np.percentile(p[:,2],15)+.15
    shift = np.linalg.norm(apply(current,pivot)-apply(seed,pivot))
    if (ok.mean()<.65 or (high&ok).sum()<50 or ok[high].mean()<.55 or
        np.median(dist[ok])>.065 or shift>.45 or current[2,2]<math.cos(.15) or
        (current[:3,:3]@seed[:3,:3].T).trace()<1+2*math.cos(.22)):
        return None
    score = .5*((dist<.06).mean()+(dist[high]<.06).mean())
    return current,float(score)


def raised_prior(prior, ground):
    return prior > ground + AGREEMENT


def combine(prior, live, age, confirmed, max_age=.6, *, ground=-.38):
    """Protect raised map surfaces after alignment and vertical correction."""
    # 0 missing, 1 static, 2 live, 3 agreement, 4 rise, 5 confirmed lower surface.
    known = np.isfinite(prior)
    seen = np.isfinite(live)&np.isfinite(age)&(age>=0)
    fresh = seen&(age<=max_age)
    # A return on a box face can repeat without ever seeing the top.
    # Reject it even inside the averaging band. Keep the floor eligible
    # for confirmed drops, and leave higher returns and unmapped cells alone.
    fresh &= ~(raised_prior(prior, ground) & (live < prior))
    out = prior.copy()
    source = known.astype(np.uint8)
    only = ~known & fresh
    out[only],source[only] = live[only],2
    agree = known & fresh & (abs(live-prior)<=AGREEMENT)
    out[agree],source[agree] = prior[agree]+.3*(live[agree]-prior[agree]),3
    rise = known & fresh & (live>prior+AGREEMENT)
    out[rise],source[rise] = live[rise],4
    lower = known & fresh & (live<prior-AGREEMENT) & confirmed
    out[lower],source[lower] = live[lower],5
    return out,source


def filled(height,ground=-.38):
    if not math.isfinite(ground):
        raise ValueError('invalid ground height')
    return np.where(np.isfinite(height),height,ground).astype(np.float32)


class HeightBias:
    """Track slow vertical drift of a fixed lock, in the local output frame."""
    def __init__(self, ground=-.38):
        self.ground = ground
        self.reset()

    def reset(self):
        self.shift = 0.
        self.last = -np.inf
        self.previous = None
        self.active = False

    def correct(self, t, prior, live, age):
        # Only a new capture can refresh the estimate. A repeated grid can
        # have a new header stamp but identical observation timestamps.
        # Brief occlusions freeze the bias, but a long gap invalidates it.
        if t < self.last or t-self.last > 2.5:
            self.reset()
        valid = (np.isfinite(prior) & (age >= 0) & (age <= .6)
                 & (abs(live-self.ground) < .18))
        if valid.sum() >= 200:
            self._observe(t, live[valid]-prior[valid], XY[valid], age[valid])
        return prior + self.shift if self.shift else prior

    def _observe(self, t, residual, xy, age):
        dz = float(np.median(residual))
        # Never explain a sudden step, a different floor or a bad initial
        # alignment by gradually pulling the entire map towards it.
        # Compare measurements before slew limiting. The applied shift can
        # lag the measured bias while crossing the agreement band.
        reference = self.previous if self.previous is not None else 0.
        if abs(dz) > .30 or abs(dz-reference) > .08:
            return
        agree = abs(residual-dz) <= AGREEMENT
        near = xy[:, 0] < 1.2
        if (agree.sum() < 200 or agree.mean() < .65 or near.sum() < 40
                or abs(float(np.median(residual[near]))-dz) > AGREEMENT
                or np.min(np.std(xy[agree], axis=0)) < .30):
            return
        captures = t-age[agree].astype(float)
        if (captures > self.last+.025).sum() < 40:
            return
        now = float(captures.max())
        if self.previous is not None and now-self.last <= .6 and abs(dz-self.previous) <= .04:
            # Within the existing agreement band, leave the prior untouched.
            # Require two independent crossings and hysteresis on recovery.
            if abs(dz) < AGREEMENT/2:
                self.active = False
            elif min(abs(dz), abs(self.previous)) > AGREEMENT:
                self.active = True
            target = dz if self.active else 0.
            # Limit slew by sensor time even if processing stalls.
            limit = .08*min(.25, now-self.last)
            self.shift += max(-limit, min(limit, target-self.shift))
        self.previous = dz
        self.last = now


class LowerEvidence:
    """Track independent source timestamps in map coordinates, not array indices."""
    def __init__(self):
        self.states={}

    def update(self,base,t,prior,live,age,*,ground=-.38):
        # Do not accumulate box-face hits as evidence for a nearby drop.
        idx=np.flatnonzero(np.isfinite(age)&(age>=0)&(age<=.6)&
                           ~raised_prior(prior, ground)&(live<prior-AGREEMENT))
        result=np.zeros(SIZE,bool)
        self.states={k:v for k,v in self.states.items() if 0<=t-v[0]<=.8}
        if not len(idx):
            return result
        world=apply(base,np.column_stack([XY[idx],live[idx]]))
        for i,(x,y,z) in zip(idx,world):
            k=(round(x*10),round(y*10))
            seen=t-float(age[i])
            prev,count,level=self.states.get(k,(-np.inf,0,0))
            if abs(z-level)>.06 or seen-prev>.4:
                count=0
            if seen>prev+.025:
                count+=1
                self.states[k]=(seen,count,z)
            result[i]=count>=3 and abs(z-level)<=.06
        return result
