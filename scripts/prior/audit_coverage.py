"""Offline frame-cell coverage and delayed checks for one fixed map-from-odom."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

from check_heights import observations
from online import height_conflict
from terrain import (HEIGHT, SIZE, WIDTH, XY, HeightBias, LowerEvidence, Terrain, apply,
                     combine, raised_prior, read_pcd)


def cells(x, y):
    ix = np.floor((x+.5)*10+.5).astype(int)
    iy = np.floor((y+2.95)*10+.5).astype(int)
    ok = (ix >= 0) & (ix < WIDTH) & (iy >= 0) & (iy < HEIGHT)
    return iy*WIDTH+ix, ok


def raw_masks(tree, xyz, hull, base):
    # Same crop as Terrain, before choosing a single supported layer.
    idx = tree.query_ball_point(base[:2, 3], 5.3, return_sorted=False)
    xyz = xyz[idx]
    x, y, z = apply(np.linalg.inv(base), xyz).T
    bins, ok = cells(x, y)
    any_z = np.zeros(SIZE, bool)
    in_band = np.zeros(SIZE, bool)
    any_z[bins[ok]] = True
    in_band[bins[ok & (z >= -1.) & (z <= 1.2)]] = True
    # Outer envelope only. Concavities and occlusions are indistinguishable.
    ground = apply(base, np.column_stack((XY, np.full(SIZE, -.38))))
    inside = (ground[:, :2] @ hull[:, :2].T + hull[:, 2] <= 0).all(axis=1)
    return any_z, in_band, inside


def replay(scene, frames, alignment, primary_only=False, height_bias=True):
    xyz, votes = read_pcd(scene/'global_map.pcd')
    terrain = Terrain(scene, (xyz, votes), primary_only=primary_only)
    tree = cKDTree(xyz[:, :2])
    hull = ConvexHull(tree.data).equations
    lower = LowerEvidence()
    bias = HeightBias()
    blocked = False
    rows = []
    last_t = None
    for t, pose, live, age in frames:
        base = alignment @ pose
        if t != last_t:
            masks = raw_masks(tree, xyz, hull, base)
            last_t = t
        # Frames with equal stamps may have different observation masks.
        prior = terrain.crop(base, live)
        if height_bias:
            prior = bias.correct(t, prior, live, age)
        confirmed = lower.update(base, t, prior, live, age)
        blocked = height_conflict(prior, live, age, blocked)
        out = live if blocked else combine(prior, live, age, confirmed)[0]
        rows.append((*masks, prior, out, blocked))
    return tuple(map(np.asarray, zip(*rows)))


def later_heights(times, poses, live, age, horizon):
    """First fresh later observation of each blind centre, relative to source base."""
    if np.any(np.diff(times) < 0) or not np.isfinite(horizon) or horizon <= 0:
        raise ValueError('need ordered timestamps and a positive finite horizon')
    result = np.full_like(live, np.nan)
    stable = np.full_like(live, np.nan)
    for i, t in enumerate(times):
        if t+horizon > times[-1]:
            break  # no full follow-up window
        blind = np.flatnonzero(~np.isfinite(live[i]))
        j = np.arange(times.searchsorted(t, 'right'), times.searchsorted(t+horizon, 'right'))
        if not len(j) or not len(blind):
            continue
        # Poses are yaw-only in odom. Reproject to the nearest 10 cm cell centre.
        world = XY[blind] @ poses[i, :2, :2].T + poses[i, :2, 3]
        p = poses[j]
        xy = (world[None, :, :]-p[:, None, :2, 3]) @ p[:, :2, :2]
        idx, ok = cells(xy[..., 0], xy[..., 1])
        idx[~ok] = 0
        dt = age[j[:, None], idx]
        heights = live[j[:, None], idx]
        ok &= np.isfinite(heights) & (dt >= 0) & (dt <= .6)
        ok &= times[j, None]-dt > t+.001  # exclude re-published history
        # Sensitivity check using the first three distinct captures. Do not
        # search for the three that best agree with the PCD.
        sample = np.full((3, len(blind)), np.nan)
        captured = times[j, None]-dt
        for r in range(3):
            k = np.flatnonzero(ok.any(axis=0))
            first = ok[:, k].argmax(axis=0)
            sample[r, k] = heights[first, k]+p[first, 2, 3]-poses[i, 2, 3]
            if r < 2:
                threshold = np.full(len(blind), np.inf)
                threshold[k] = captured[first, k]+.025
                ok &= captured > threshold
        result[i, blind] = sample[0]
        consistent = np.ptp(sample, axis=0) <= .06
        stable[i, blind[consistent]] = np.median(sample[:, consistent], axis=0)
    return result, stable


def pct(count, total):
    return round(100*int(count)/int(total), 2) if total else None


def coverage(region, live, fresh, known):
    total = region.sum()
    added = region & ~live & known
    lost = region & live & ~known
    return dict(cells=int(total), live_pct=pct((region & live).sum(), total),
                fresh_pct=pct((region & fresh).sum(), total),
                fused_pct=pct((region & known).sum(), total),
                added_pct=pct(added.sum(), total), lost_pct=pct(lost.sum(), total),
                net_pp=pct(added.sum()-lost.sum(), total),
                blind_filled_pct=pct(added.sum(), (region & ~live).sum()))


def validation(reference, out, added):
    seen = np.isfinite(reference)
    checked = seen & added
    ref = reference[checked]
    error = out[checked]-ref
    ground = -.38-ref
    good = abs(error) <= .10
    flat_good = abs(ground) <= .10
    raised = ref > -.38+.20
    count = len(ref)
    # Keep the evaluation set fixed across algorithms, including blind cells
    # that are still missing and would be filled with the default ground.
    target = reference[seen]
    estimate = np.where(added[seen], out[seen], -.38)
    delta = estimate-target
    high = target > -.38+.20
    flat = abs(target+.38) <= .10
    return dict(later_seen=int(seen.sum()), checked=int(count),
                all_mae_cm=round(float(abs(delta).mean())*100, 2) if len(target) else None,
                raised_seen=int(high.sum()),
                raised_recall_pct=pct((high & (estimate > -.38+.20)).sum(), high.sum()),
                raised_good_pct=pct((high & (abs(delta) <= .10)).sum(), high.sum()),
                flat_seen=int(flat.sum()),
                flat_false_raised_pct=pct((flat & (estimate > -.38+.20)).sum(), flat.sum()),
                filled_pct=pct(count, seen.sum()),
                filled_and_within_10cm_pct=pct(good.sum(), seen.sum()),
                within_10cm_pct=pct(good.sum(), count),
                over_20cm_pct=pct((abs(error) > .20).sum(), count),
                fallback_within_10cm_pct=pct(flat_good.sum(), count),
                gained_vs_ground=int((good & ~flat_good).sum()),
                lost_vs_ground=int((~good & flat_good).sum()),
                mae_cm=round(float(abs(error).mean())*100, 2) if count else None,
                fallback_mae_cm=round(float(abs(ground).mean())*100, 2) if count else None,
                raised_checked=int(raised.sum()),
                raised_within_10cm_pct=pct((good & raised).sum(), raised.sum()))


def audit(scene, frames, alignment, horizon, primary_only=False, height_bias=True):
    raw, band, hull, prior, out, blocked = replay(scene, frames, alignment, primary_only, height_bias)
    times, poses, live, age = map(np.asarray, zip(*frames))
    first, stable = later_heights(times, poses, live, age, horizon)
    valid = np.isfinite(live)
    fresh = valid & (age >= 0) & (age <= .6)
    known = np.isfinite(out)
    added = known & ~valid
    overlap = fresh & np.isfinite(prior)
    # A frame in live fallback deliberately bypasses the prior.
    protected = raised_prior(prior, -.38) & ~blocked[:, None]
    high = protected & (prior > -.38+.20)
    missing = {
        'no_point_outside_hull': ~raw & ~hull,
        'no_point_inside_hull': ~raw & hull,
        'outside_z': raw & ~band,
        'no_selected_surface': band & ~np.isfinite(prior),
        'prior_vetoed': np.isfinite(prior),
    }
    if np.any(np.isfinite(prior) & ~band):
        raise ValueError('PCD projection differs from Terrain')
    return dict(frames=len(frames), blocked=int(blocked.sum()), primary_only=primary_only,
                height_bias=height_bias,
                raised_prior_cells=int(protected.sum()),
                raised_prior_lower_returns=int((protected & fresh & (live < prior)).sum()),
                raised_prior_lowered=int((protected & (out < prior)).sum()),
                prior_over_20cm_cells=int(high.sum()),
                prior_over_20cm_lowered_over_20cm=int((high & (prior-out > .20)).sum()),
                conflict_pct=pct((overlap & (abs(prior-live) > .20)).sum(), overlap.sum()),
                fused_vs_fresh_over_20cm_pct=pct((fresh & (abs(out-live) > .20)).sum(),
                                                fresh.sum()),
                all_cells=coverage(np.ones_like(known), valid, fresh, known),
                inside_hull=coverage(hull, valid, fresh, known),
                raw_in_band=coverage(band, valid, fresh, known),
                missing_pct_of_all={k: pct((v & ~known).sum(), known.size)
                                    for k, v in missing.items()},
                all_band_plus_fresh_pct=pct((band | fresh).sum(), known.size),
                added_with_full_horizon=int(added[times+horizon <= times[-1]].sum()),
                first_seen=validation(first, out, added),
                three_consistent=validation(stable, out, added))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', type=Path)
    parser.add_argument('bag', type=Path, help='single .db3 file')
    parser.add_argument('--alignment', type=Path, required=True,
                        help='4x4 map-from-odom matrix saved as .npy')
    parser.add_argument('--start', type=float, required=True, help='seconds from first lidar_world')
    parser.add_argument('--horizon', type=float, default=5.)
    parser.add_argument('--height-bias', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--primary-only', action='store_true',
                        help='Baseline without secondary surfaces in blind cells')
    args = parser.parse_args()
    alignment = np.load(args.alignment, allow_pickle=False)
    if alignment.shape != (4, 4) or not np.isfinite(alignment).all():
        parser.error('expected a finite 4x4 alignment')
    frames = [row for row in observations(args.bag) if row[0] >= args.start]
    if not frames:
        parser.error('no matching frames')
    report = audit(args.scene, frames, alignment, args.horizon, args.primary_only, args.height_bias)
    report.update(start=args.start, horizon=args.horizon, alignment=alignment.tolist())
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
