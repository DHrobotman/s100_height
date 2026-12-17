"""Rebuild a separate scene from --keep-scans, without starting ROS nodes."""
import argparse
import json
from pathlib import Path
import tempfile

import numpy as np

from build_scene import finish


def rebuild(scene, output, minimum=None, filter_dynamic=None):
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    info = json.loads((scene/'metadata.yaml').read_text())
    archive = info.get('scan_archive', {})
    if archive.get('format') != 'sapphire_odom_xyz_npy_v1':
        raise ValueError('scene has no --keep-scans archive')
    if minimum is None:
        minimum = int(info['min_observations'])
    if minimum < 1:
        raise ValueError('min observations must be positive')
    if filter_dynamic is None:
        filter_dynamic = 'dynamic_filter' in info
    session = scene/'localization/session.npz'
    with np.load(session) as data:
        count = len(data['stamps'])
        if not count or count != len(data['sources']) or count != archive['count']:
            raise ValueError('inconsistent scan index')
    # Only link inputs. finish() writes exclusively in this private directory.
    with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
        stage = Path(scratch)
        (stage/'session.npz').symlink_to(session.resolve(strict=True))
        for i in range(count):
            name = f'{i}.npy'
            (stage/name).symlink_to((scene/'scans'/name).resolve(strict=True))
        result = finish(stage, minimum, filter_dynamic)
        if output.exists() or output.is_symlink():
            raise FileExistsError(output)
        (stage/'export').rename(output)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--min-observations', type=int)
    parser.add_argument('--filter-dynamic', action=argparse.BooleanOptionalAction)
    args = parser.parse_args()
    print(json.dumps(rebuild(args.scene, args.output, args.min_observations,
                             args.filter_dynamic), indent=2))
