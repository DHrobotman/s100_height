"""Inspect saved trajectories. Pairwise differences do not imply ground truth."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def statistics(values):
    return dict(zip(('median','p95','max'),map(float,np.percentile(values,[50,95,100]))))


def audit(scene):
    root=Path(scene)/'localization'
    with np.load(root/'poses.npz') as data:
        odom,world,t=data['odom_base'],data['map_base'],data['stamps']
    if not len(t) or world.shape!=odom.shape or world.shape!=(len(t),4,4) or np.any(np.diff(t)<0):
        raise ValueError('invalid paired trajectory')
    correction=world@np.linalg.inv(odom)
    fixed=correction[0]@odom
    difference=(fixed-world)[:,:3,3]
    # Compare adjacent corrections at the same robot pose.
    old=correction[:-1]@odom[1:]
    translation=np.linalg.norm((old-world[1:])[:,:3,3],axis=1)
    angle=Rotation.from_matrix(old[:,:3,:3].transpose(0,2,1)@world[1:,:3,:3]).magnitude()
    result=dict(pairs=len(t),duration_s=(int(t[-1])-int(t[0]))/1e9,
                odom_endpoint_xy_m=float(np.linalg.norm(odom[-1,:2,3]-odom[0,:2,3])),
                map_endpoint_xy_m=float(np.linalg.norm(world[-1,:2,3]-world[0,:2,3])),
                fixed_vs_saved_m=statistics(np.linalg.norm(difference,axis=1)),
                fixed_vs_saved_abs_z_m=statistics(abs(difference[:,2])),
                saved_correction_jumps=int(((translation>.35)|(angle>.12)).sum()),
                recorded_loop_constraints=None,recorded_lidar_keyframes=None)
    if (root/'session.npz').exists():
        with np.load(root/'session.npz') as data:
            result['odom_samples']=len(data['odom'])
            result['trajectory_samples']=len(data['path'])
            if 'received' in data and bool(data['received']):
                result['recorded_loop_constraints']=len(data['loops'])
                result['global_loop_constraints']=int((data['loops'][:,4]==1).sum())
    if (root/'keyframes.npz').exists():
        with np.load(root/'keyframes.npz') as data:
            result['recorded_lidar_keyframes']=len(data['pose_index'])
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene',type=Path)
    print(json.dumps(audit(parser.parse_args().scene),indent=2,allow_nan=False))
