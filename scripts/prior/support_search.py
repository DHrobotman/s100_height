"""Multi-resolution scan matching for PCDs with per-voxel capture counts."""
import math
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates, maximum_filter
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from terrain import apply, close_pose


def sample(points, limit):
    return points[np.linspace(0, len(points)-1, min(len(points), limit), dtype=int)]


def density(xyz, votes, origin, step, shape, sigma, floor):
    # Cap repeated observations from stationary parts of the mapping run.
    # Normalize by nearby peaks to avoid always preferring the busiest room.
    voxels = np.zeros(shape, np.float32)
    index = np.floor((xyz-origin)/step).astype(np.int32)
    np.add.at(voxels, tuple(index.T), np.minimum(votes, 45))
    smooth = gaussian_filter(voxels, sigma)
    peaks = maximum_filter(smooth, 7)
    peaks *= .8
    peaks += floor
    smooth /= peaks
    return np.sqrt(smooth, out=smooth)


def route_samples(positions):
    # A return traversal need not pass through the recorded body centres.
    # Retain separate levels of the trajectory if they overlap in XY.
    offsets = np.mgrid[-2:3,-2:3].reshape(2,-1).T * .4
    sites = []
    for level in np.unique(np.floor(positions[:,2]/.8)):
        path = positions[np.floor(positions[:,2]/.8) == level]
        nearby = (path[:,None,:2] + offsets).reshape(-1,2)
        xy = np.unique(np.rint(nearby/.4), axis=0)*.4
        dist, j = cKDTree(path[:,:2]).query(xy)
        use = dist < .9
        sites.append(np.column_stack((xy[use], path[j[use],2])))
    return np.vstack(sites)


class SupportSearch:
    """Use capture density for proposals, then check independent point and ray evidence."""
    coarse_step = .125
    fine_step = .08

    @classmethod
    def build(cls, xyz, votes, positions):
        if votes is None or len(xyz) < 1000 or np.max(votes) == np.min(votes):
            return None
        origin = xyz.min(0)
        shape = np.floor((xyz.max(0)-origin)/cls.fine_step).astype(int)+1
        # Limit startup memory on the S100. Large scenes retain the sparse ICP path.
        if math.prod(map(int, shape)) > 24000000:
            return None
        return cls(xyz, votes, positions, origin, shape)

    def __init__(self, xyz, votes, positions, origin, shape):
        self.origin = origin
        self.sites = route_samples(positions)
        # Includes a margin for scans within 6 m horizontally and 1.6 m vertically.
        pad = np.array([6.5,6.5,2.])
        self.offset = np.minimum(self.sites.min(0), origin)-pad
        top = np.maximum(self.sites.max(0), xyz.max(0))+pad
        size = np.ceil((top-self.offset)/self.coarse_step).astype(int)
        coarse = density(xyz, votes, self.offset, self.coarse_step, size, .7, 40)
        self.coarse = gaussian_filter(coarse, .9)
        self.coarse /= self.coarse.max()
        self.stride = np.array([size[1]*size[2], size[2], 1], np.int32)
        self.index = np.rint((self.sites-self.offset)/self.coarse_step-.5).astype(np.int32) @ self.stride
        self.lookup = np.rint(255*self.coarse).astype(np.uint8).ravel()
        self.fine = density(xyz, votes, origin, self.fine_step, shape, .6, 20)

    def seeds(self, local):
        raised = local[local[:,2] > -.25]
        if len(raised) < 50:
            return []
        x,y,z = sample(raised, 220).T
        angles = np.arange(72)*np.pi/36
        c,s = np.cos(angles)[:,None], np.sin(angles)[:,None]
        dx = np.rint((c*x-s*y)/self.coarse_step)
        dy = np.rint((s*x+c*y)/self.coarse_step)
        offsets = (dx*self.stride[0]+dy*self.stride[1]+np.rint(z/self.coarse_step)).astype(np.int32)
        scores = np.empty((len(self.index),len(angles)), np.int32)
        for j in range(0,len(self.index),48):
            hits = self.lookup[self.index[j:j+48,None,None] + offsets]
            scores[j:j+48] = hits.sum(2, dtype=np.int32)
        result = []
        for _ in range(16):
            i,j = np.unravel_index(scores.argmax(), scores.shape)
            if scores[i,j] == 0:
                break
            result.append([*self.sites[i], 0., 0., angles[j]])
            close = np.linalg.norm(self.sites-self.sites[i], axis=1) < .55
            scores[close[:,None] & (np.cos(angles-angles[j]) > np.cos(.25))] = 0
        return result

    def optimize(self, local, seeds):
        # Evaluate the centre and +/- one step per axis together. A bounded
        # quadratic update avoids a KD-tree query for every ICP iteration.
        poses = np.asarray(seeds, dtype=float)
        stencil = np.vstack([np.zeros(6), np.eye(6), -np.eye(6)])
        for grid, origin, resolution, limit, steps in (
                (self.coarse, self.offset, self.coarse_step, 220, (.18,.12,.08,.055,.04)),
                (self.fine, self.origin, self.fine_step, 400, (.07,.05,.035,.024,.016,.01))):
            points = sample(local, limit)
            for scale in steps:
                delta = scale*np.array([1,1,.6,.22,.22,.32])
                candidates = (poses[:,None,:]+stencil*delta).reshape(-1,6)
                rot = Rotation.from_euler('xyz', candidates[:,3:]).as_matrix()
                transformed = rot@points.T + candidates[:,:3,None]
                coords = (transformed.transpose(1,0,2)-origin[:,None,None])/resolution-.5
                values = map_coordinates(grid, coords, order=1).mean(1).reshape(-1,13)
                slope = .5*(values[:,1:7]-values[:,7:])
                curvature = 2*values[:,:1]-values[:,1:7]-values[:,7:]
                poses += .75*delta*np.clip(slope/np.maximum(curvature,.0002), -1, 1)
            if grid is self.coarse:
                poses = poses[np.argsort(-values[:,0])[:7]]
        result = np.repeat(np.eye(4)[None], len(poses), axis=0)
        result[:,:3,:3] = Rotation.from_euler('xyz', poses[:,3:]).as_matrix()
        result[:,:3,3] = poses[:,:3]
        return result

    def evidence(self, points):
        return map_coordinates(self.fine, ((points-self.origin)/self.fine_step-.5).T, order=1)

    def verify(self, tree, local, candidates):
        raised = local[:,2] > -.25
        rays = local[raised & (np.linalg.norm(local,axis=1)>1.5)]
        if len(rays) < 50:
            return None, []
        # Points in the first and last part of the ray may be near the
        # body or the endpoint. Only score the interior as expected free space.
        free = (sample(rays, 300)[:,None,:]*np.arange(.25,.88,.08)[None,:,None]).reshape(-1,3)
        ranked = []
        competitors = []
        for base in candidates:
            if base[2,2] < math.cos(.15):
                continue
            endpoints = apply(base, local)
            dist = tree.query(endpoints, distance_upper_bound=.10)[0]
            hit = .5*((dist<.06).mean()+(dist[raised]<.06).mean())
            if hit < .74:
                continue
            competitors.append((base, hit))
            strength = self.evidence(endpoints)
            visibility = self.evidence(apply(base,free)).mean()
            value = hit + .45*(strength.mean()+strength[raised].mean()) - .7*visibility
            ranked.append((value, hit, base))
        if not ranked:
            return None, []
        ranked.sort(key=lambda x:-x[0])
        value, hit, best = ranked[0]
        if hit < .80 or any(value-v < .05 and not close_pose(best,b) for v,_,b in ranked[1:]):
            return None, competitors
        return (best, float(hit)), competitors
