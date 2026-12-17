"""Conservative save-time visibility checks on corrected S100 scans."""
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from terrain import RES, keys

# Times are integer nanoseconds relative to the recording's first capture.
SHORT = 2_000_000_000
SEPARATION = 500_000_000
MIN_CLEAR = 3
MARGIN = 0.20
PROTECT_RADIUS = 2.5*RES  # allow a two-cell shift near sparse edges


def mounts():
    """Merged lidar XYZ lacks a head ID. Require agreement for both origins."""
    import yaml
    config = (Path(__file__).resolve().parents[2] / 'src/sapphire_ros2/config'
              / 'calibration_results_s100.yaml')
    transforms = yaml.safe_load(config.read_text())['extrinsic_transforms']
    def matrix(name):
        m = np.asarray(transforms[name], dtype=float)
        if m.shape != (4, 4) or not np.isfinite(m).all():
            raise ValueError('invalid calibration for ' + name)
        return m
    front = matrix('imu_front_to_base') @ matrix('lidar_front_to_imu_front')
    rear = front @ matrix('lidar_back_to_lidar_front')
    camera = front @ matrix('camera_front_to_lidar_front')
    return {'lidar': [front[:3, 3], rear[:3, 3]], 'depth': [camera[:3, 3]]}


def clear_rays(scan, origin, candidates):
    """A measured ray must pass within half a voxel of the candidate center."""
    ok = np.zeros(len(candidates), bool)
    rays = scan - origin
    ranges = np.linalg.norm(rays, axis=1)
    valid = ranges > 1e-6
    if not valid.any():
        return ok
    ranges = ranges[valid]
    directions = rays[valid] / ranges[:, None]
    delta = candidates - origin
    d = np.linalg.norm(delta, axis=1)
    i = np.flatnonzero((d >= .45) & (d <= 5.5))
    if not len(i):
        return ok
    # Use a metric tolerance because 5 cm subsampling leaves gaps in a fixed
    # angular image at short range. Chord length slightly overestimates the
    # perpendicular distance. Veto conflicting returns near silhouettes.
    d = d[i, None]
    chord, j = cKDTree(directions).query(delta[i] / d, k=4)
    miss = chord * d
    distance = np.r_[ranges, np.inf][j]  # sentinel for fewer than four rays
    ok[i] = (miss[:, 0] <= RES/2) & ((miss > RES) | (distance > d+MARGIN)).all(axis=1)
    return ok


def transient_mask(xyz, frames, stamps, sources, poses, offsets):
    """frames() yields each corrected XYZ cloud in increasing capture time."""
    if len(stamps) != len(poses) or len(stamps) != len(sources) or np.any(np.diff(stamps) < 0):
        raise ValueError('inconsistent capture history')
    # merge() returns sorted voxel centers. A hit is positive evidence from
    # either sensor. Missing frames, blocked rays and unseen directions do not vote.
    ids = keys(xyz)
    if np.any(ids[1:] <= ids[:-1]):
        raise ValueError('expected sorted distinct voxels')
    first = np.full(len(ids), np.iinfo(np.int64).max, np.int64)
    last = np.full(len(ids), np.iinfo(np.int64).min, np.int64)
    for t, scan in zip(stamps, frames()):
        k = keys(scan)
        i = np.searchsorted(ids, k).clip(max=len(ids)-1)
        i = i[ids[i] == k]
        first[i] = np.minimum(first[i], t)
        last[i] = t
    if np.any(last < first):
        raise ValueError('point history inconsistent with merged cloud')
    possible = np.flatnonzero((last-first < SHORT) &
                              ((first-stamps[0] >= MIN_CLEAR*SEPARATION) |
                               (stamps[-1]-last >= MIN_CLEAR*SEPARATION)))
    removed = np.zeros(len(ids), bool)
    # Small pose drift can shift a wall, step edge or the ground by a few
    # cells. A nearby persistent return vetoes removal.
    stable = last-first >= SHORT
    if stable.any() and len(possible):
        anchors = cKDTree(xyz[stable])
        distance = anchors.query(xyz[possible],distance_upper_bound=PROTECT_RADIUS)[0]
        possible = possible[~np.isfinite(distance)]
        del anchors
    if not len(possible):
        return removed
    tree = cKDTree(xyz[possible])
    votes = np.zeros(len(ids), np.uint8)
    previous = np.full(len(ids), int(stamps[0])-SEPARATION, np.int64)
    # Cap projection work to ~3 Hz per source. Both sensors together still
    # contribute at most one negative vote per voxel in a 500 ms interval.
    checked = {}
    for t, source, pose, scan in zip(stamps, sources, poses, frames()):
        if source in checked and t-checked[source] < 330_000_000:
            continue
        checked[source] = t
        near = tree.query_ball_point(pose[:3, 3], 5.9)
        i = possible[near]
        i = i[(votes[i] < MIN_CLEAR) & (t-previous[i] >= SEPARATION) &
              ((t <= first[i]-SEPARATION) | (t >= last[i]+SEPARATION))]
        for offset in offsets[source]:
            if not len(i):
                break
            origin = pose[:3, 3] + pose[:3, :3] @ offset
            i = i[clear_rays(scan, origin, xyz[i])]
        votes[i] += 1
        previous[i] = t
    removed[:] = votes >= MIN_CLEAR
    return removed
