"""Search positions along the saved route at all headings, then verify in 3D."""
from pathlib import Path
import math

import numpy as np
from scipy.ndimage import maximum_filter
from keyframes import Keyframes
from support_search import SupportSearch
from terrain import apply, planar, register, close_pose


class RouteSearch:
    def __init__(self, scene, xyz, support=None):
        with np.load(Path(scene)/'localization'/'poses.npz') as poses:
            route = poses['map_base']
        if route.ndim != 3 or route.shape[1:] != (4,4) or not len(route) or not np.isfinite(route).all():
            raise ValueError('invalid saved trajectory')
        index_path=Path(scene)/'localization'/'keyframes.npz'
        self.keyframes=Keyframes(index_path,route) if index_path.exists() else None
        positions = route[:,:3,3]
        _, i = np.unique(np.floor(positions/.22), axis=0, return_index=True)
        self.positions = positions[i]
        # Pad for the largest rotated local cloud, including quantization.
        self.origin = np.minimum(xyz.min(0),positions.min(0)) - [6.5,6.5,2]
        top = np.maximum(xyz.max(0),positions.max(0)) + [6.5,6.5,2]
        self.step = .125
        shape = np.ceil((top-self.origin)/self.step).astype(int)
        if math.prod(map(int,shape)) > 48000000:
            raise ValueError('scene too large for automatic search, specify --initial')
        self.support = SupportSearch.build(xyz, support, self.positions)
        grid = np.zeros(shape,np.uint8)
        grid[tuple(((xyz-self.origin)/self.step).astype(np.int32).T)] = 1
        # 3 for a hit, 2/1 for neighbouring cells, 0 elsewhere.
        around = maximum_filter(grid,3)
        grid += around
        grid += maximum_filter(around,3)
        self.grid = grid.ravel()
        self.stride = np.array([shape[1]*shape[2],shape[2],1],np.int32)
        self.index = ((self.positions-self.origin)/self.step).astype(np.int32) @ self.stride

    def candidates(self, local):
        # Ignore the floor during coarse search. The refinement uses all surfaces.
        sample = local[local[:,2] > -.25]
        if len(sample) < 50:
            return []
        sample = sample[np.linspace(0,len(sample)-1,min(400,len(sample)),dtype=int)]
        # Dense clutter can match almost every endpoint. Also rank candidates
        # using free space along the rays. Interleave the two rankings since
        # the merged cloud does not carry each individual laser origin.
        n=len(sample)
        rays=sample[np.linalg.norm(sample,axis=1)>1.5]
        rays=rays[::3]
        # Golden ratio spacing avoids correlating the depths with scan order.
        fraction = (np.arange(len(rays))*((math.sqrt(5)-1)/2)) % 1
        free = rays * (.35+.45*fraction)[:,None]
        x,y,z = np.vstack([sample,free]).T
        theta = np.arange(72)*np.pi/36
        c,s = np.cos(theta)[:,None],np.sin(theta)[:,None]
        dx = np.rint((c*x-s*y)/self.step)
        dy = np.rint((s*x+c*y)/self.step)
        offsets = (dx*self.stride[0]+dy*self.stride[1]+np.rint(z/self.step)).astype(np.int32)
        scores = np.empty((len(self.index),len(theta)))
        endpoint = np.empty_like(scores)
        for j in range(0,len(self.index),32):
            hits = self.grid[self.index[j:j+32,None,None]+offsets]
            scores[j:j+32] = endpoint[j:j+32] = hits[:,:,:n].mean(2)
            if len(free):
                scores[j:j+32] -= .95 * hits[:,:,n:].mean(2)
        result = []
        for rank in [scores,endpoint,scores,endpoint,scores]:
            x,y = np.unravel_index(rank.argmax(),rank.shape)
            if rank[x,y] <= 0:
                continue
            result.append(planar(*self.positions[x],theta[y]))
            nearby = np.linalg.norm(self.positions-self.positions[x],axis=1) < .65
            remove = nearby[:,None] & (np.cos(theta-theta[y]) > np.cos(.35))
            endpoint[remove] = scores[remove] = 0
        # Retain independent competitors even with a high descriptor score.
        if self.keyframes is not None:
            for seed in self.keyframes.candidates(local):
                if not any(close_pose(seed,old) for old in result):
                    result.append(seed)
        return result


def unique_fit(matches):
    matches.sort(key=lambda pair:pair[1],reverse=True)
    if not matches or matches[0][1] < .80:
        return None
    best,score = matches[0]
    for other,value in matches[1:]:
        if score-value < .06 and not close_pose(best,other):
            return None
    return best,score


def rays_blocked(tree, base, local):
    """Reject gross contradictions only. The origin approximates both heads."""
    rays = local[local[:,2] > -.25]
    if len(rays)<50:
        return False
    rays = rays[np.linspace(0,len(rays)-1,min(len(rays),256),dtype=int)]
    lengths = np.linalg.norm(rays,axis=1)
    steps = np.arange(.6,6.,.08)
    valid = steps[None,:] < lengths[:,None]-.25
    direction = rays/np.maximum(lengths[:,None],1e-6)
    samples = direction[:,None,:]*steps[None,:,None]
    occupied = np.zeros(valid.shape,bool)
    dist = tree.query(apply(base,samples[valid]),distance_upper_bound=.05)[0]
    occupied[valid] = np.isfinite(dist)
    return np.mean(occupied.sum(1)>=2) > .75


def locate(tree, cloud, pose, search, initial):
    """Worker only reads immutable arrays. Return T_map_odom at capture time."""
    inv = np.linalg.inv(pose)
    local = apply(inv, cloud[np.isfinite(cloud).all(1)])
    local = local[(np.hypot(local[:,0],local[:,1]) < 6) & (abs(local[:,2]) < 1.6)]
    if len(local)<100:
        return None
    # Uniform sampling prevents a single dense patch from dominating the score.
    k = np.floor(local/.14).astype(np.int32)
    _,idx = np.unique(k[:,0]*65536+k[:,1]*256+k[:,2],return_index=True)
    local = local[idx]
    competitors=[]
    use_support=not initial and search.support is not None
    if use_support:
        field = search.support
        seeds = field.seeds(local)
        if not seeds or not observable(local[::max(1,len(local)//700)]):
            return None
        if search.keyframes is not None:
            for p in search.keyframes.candidates(local):
                seeds.append([*p[:3,3],0.,0.,math.atan2(p[1,0],p[0,0])])
        candidates=field.optimize(local,seeds)
        result,competitors=field.verify(tree,local,candidates)
        if result is not None:
            base,score=result
            if rays_blocked(tree,base,local):
                return None
            fine=register(tree,local,base,tracking=True)
            if (fine is not None and fine[1]>score and close_pose(fine[0],base)
                    and not rays_blocked(tree,fine[0],local)):
                base,score=fine
            return base@inv,score
        # Nonuniform map coverage can hide a quieter area in the support
        # ranking. A geometric rescue must dominate *both* proposal sets.
        if competitors and max(score for _,score in competitors)>=.90:
            return None
    # A second scan must independently beat the other global hypotheses.
    # Tracking solely from the first seed can confirm a wrong corridor.
    seeds = [planar(*initial)] if initial else search.candidates(local)
    matches = []
    for seed in seeds:
        result = register(tree,local,seed)
        if result is not None and result[1]>=.74 and not rays_blocked(tree,result[0],local):
            matches.append(result)
    result = unique_fit(matches)
    if result is None:
        return None
    base,score=result
    if use_support and (score<.92 or any(score-v<.06 and not close_pose(base,b) for b,v in competitors)):
        return None
    # Check whether the optimum was trapped along the axis of a corridor.
    # Bound this second pass to the neighbourhood of the unique winner.
    seed=translation_seed(tree,local,base,steps=5)
    if seed is not base:
        corrected=register(tree,local,seed,tracking=True)
        if (corrected is None or corrected[1]<score or
                not close_pose(corrected[0],seed) or rays_blocked(tree,corrected[0],local)):
            return None
        base,score=corrected
    return base@inv,score


def translation_seed(tree,sample,predicted,steps=2):
    # A planar wall can trap nearest-neighbour ICP along its tangent.
    # Compare bounded offsets in the predicted body plane before refinement.
    xy=np.arange(-steps,steps+1)*.05
    offsets=np.array([(x,y,0.) for x in xy for y in xy if x*x+y*y<=(steps*.05+.045)**2])
    subset=sample[np.linspace(0,len(sample)-1,min(160,len(sample)),dtype=int)]
    queries=apply(predicted,subset)[None,:,:]+(offsets@predicted[:3,:3].T)[:,None,:]
    distances=tree.query(queries,distance_upper_bound=.12)[0]
    costs=np.mean(np.minimum(distances,.12)**2,axis=1)
    best=costs.argmin()
    if costs[best]>=.9*costs[len(offsets)//2]:
        return predicted
    seed=predicted.copy()
    seed[:3,3]+=predicted[:3,:3]@offsets[best]
    return seed


def observable(sample):
    # Approximate point-to-plane observability in x, y and yaw. Floor points
    # alone, or two parallel corridor walls, do not constrain all three.
    from scipy.spatial import cKDTree
    neighbours=cKDTree(sample).query(sample,k=10)[1]
    p=sample[neighbours]
    centered=p-p.mean(1,keepdims=True)
    values,vectors=np.linalg.eigh(centered.transpose(0,2,1)@centered)
    planar=(values[:,1]>1e-5)&(values[:,0]<.25*values[:,1])
    if planar.sum()<50:
        return False
    x,y=sample[planar,:2].T
    a,b=vectors[planar,:2,0].T
    jac=np.column_stack((a,b,(b*x-a*y)/3))
    return np.linalg.eigvalsh(jac.T@jac/len(jac))[0]>.005


def refine_pair(tree, scans, alignment,require_observable=False):
    """Independent small corrections around the same previously locked pose."""
    fits=[]
    for cloud,pose in scans:
        inv=np.linalg.inv(pose)
        local=apply(inv,cloud[np.isfinite(cloud).all(1)])
        if len(local)<100:
            return None
        # Uniform voxel sampling keeps the dense floor from dominating ICP.
        k=np.floor(local/.14).astype(np.int32)
        _,idx=np.unique(k[:,0]*65536+k[:,1]*256+k[:,2],return_index=True)
        sample=local[idx[np.linspace(0,len(idx)-1,min(800,len(idx)),dtype=int)]]
        if require_observable and not observable(sample):
            return None
        predicted=alignment@pose
        result=register(tree,sample,translation_seed(tree,sample,predicted),tracking=True)
        if result is None:
            return None
        base,score=result
        if (score<.80 or np.linalg.norm(base[:3,3]-predicted[:3,3])>.15 or
                (base[:3,:3]@predicted[:3,:3].T).trace()<1+2*math.cos(.06) or
                rays_blocked(tree,base,sample)):
            return None
        fits.append((base@inv,score))
    if len(fits)!=2 or not close_pose(fits[0][0]@pose,fits[1][0]@pose):
        return None
    return fits[-1][0],min(s for _,s in fits)
