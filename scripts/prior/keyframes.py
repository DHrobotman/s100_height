"""Compact, yaw-searchable index of real LiDAR scans in a saved scene."""
import math
import numpy as np

from terrain import apply, flat, keys, planar

RINGS, SECTORS = 20, 72


def descriptor(cloud):
    x,y,z=cloud.T
    r=np.hypot(x,y)
    keep=(r<6)&(r>.4)&(z>-.25)&(z<1.6)
    ring=(r[keep]*(RINGS/6)).astype(int).clip(0,RINGS-1)
    sector=np.floor(np.arctan2(y[keep],x[keep])*(SECTORS/(2*np.pi))).astype(int)%SECTORS
    bins=np.zeros((RINGS,SECTORS),np.float32)
    np.maximum.at(bins,(ring,sector),z[keep]+.35)
    return bins/max(float(np.linalg.norm(bins)),1e-6)


def save_index(dest,folder,selected,labels,world,correction,xyz):
    # Match the exported geometry, including its minimum support and dynamic veto.
    stable=keys(xyz)
    positions=[]
    descriptors=[]
    indices=[]
    clouds=[]
    offsets=[0]
    for i,j in enumerate(selected):
        if labels[j]!='lidar':
            continue
        base=flat(world[j])
        if positions:
            delta=np.linalg.inv(positions[-1])@base
            if np.linalg.norm(delta[:3,3])<.4 and abs(math.atan2(delta[1,0],delta[0,0]))<.25:
                continue
        points=apply(correction[i],np.load(folder/f'{j}.npy'))
        k=keys(points)
        keep=stable[np.searchsorted(stable,k).clip(max=len(stable)-1)]==k
        local=apply(np.linalg.inv(base),points[keep])
        if len(local)<100:
            continue
        _,idx=np.unique(np.floor(local/.14).astype(int),axis=0,return_index=True)
        local=local[idx].astype(np.float32)
        desc=descriptor(local)
        if np.count_nonzero(desc)<25:
            continue
        descriptors.append(desc)
        positions.append(base)
        indices.append(i)
        clouds.append(local)
        offsets.append(offsets[-1]+len(local))
    if positions:
        np.savez_compressed(dest/'keyframes.npz',version=1,pose_index=indices,
                            descriptors=descriptors,offsets=offsets,xyz=np.vstack(clouds))
    return len(positions)


class Keyframes:
    def __init__(self,path,route):
        with np.load(path) as data:
            ids=data['pose_index']
            desc=data['descriptors']
            if (data['version']!=1 or ids.ndim!=1 or not len(ids) or
                    np.any(ids<0) or np.any(ids>=len(route)) or
                    desc.shape!=(len(ids),RINGS,SECTORS) or not np.isfinite(desc).all()):
                raise ValueError('invalid PCD keyframe index')
        self.poses=route[ids]
        self.rings=np.linalg.norm(desc,axis=2)
        self.descriptors=desc

    def candidates(self,cloud):
        desc=descriptor(cloud)
        if np.count_nonzero(desc)<25:
            return []
        nearest=np.argsort(np.linalg.norm(self.rings-np.linalg.norm(desc,axis=1),axis=1))[:12]
        spectra=np.fft.rfft(self.descriptors[nearest],axis=2)
        scores=np.fft.irfft((spectra*np.fft.rfft(desc).conj()).sum(1),axis=1)
        seeds=[]
        for i in np.argsort(-scores.max(1)):
            angle=int(scores[i].argmax())
            if scores[i,angle]<.5:
                break
            p=self.poses[nearest[i]]
            yaw=math.atan2(p[1,0],p[0,0])+angle*2*np.pi/SECTORS
            seeds.append(planar(*p[:3,3],yaw))
            if len(seeds)==2:
                break
        return seeds
