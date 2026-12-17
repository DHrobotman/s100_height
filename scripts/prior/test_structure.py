"""Secondary surfaces fill double misses only. Scan archives remain replayable."""
import json
from pathlib import Path
import shutil
import tempfile
from unittest import TestCase

import numpy as np

from build_scene import finish
from rebuild_scene import rebuild
from terrain import SIZE, Terrain, _surface_layers, planar


class StructureTest(TestCase):
    def patch(self):
        # Four supporting columns and two more on the same tread. The centre
        # also contains a separated competing peak with almost equal support.
        offsets = [(1,0),(-1,0),(0,1),(0,-1),(2,0),(-2,0)]
        points = [[.025+.05*i,.025+.05*j,-.125] for i,j in offsets]
        points += [[.025,.025,z] for z in [-.425,-.125,.575]]
        return np.array(points), np.array([10]*6+[20,10,3])

    def test_patch_reselects_measured_height(self):
        xyz, support = self.patch()
        for order in (slice(None), slice(None,None,-1)):
            h, v, _, split = _surface_layers(xyz[order], support[order], context=True)
            self.assertEqual(split, 6)
            np.testing.assert_allclose(h[split:], [[.025,.025,-.125]])
            self.assertEqual(v[split], 10)
        # No measured voxel on the tread in the centre. Do not copy a
        # neighbouring height across this gap.
        xyz[-2,2] = .325
        support[-2] = 20
        h, _, _, split = _surface_layers(xyz, support, context=True)
        self.assertEqual(len(h), split)

    def test_vertical_face_requires_continuous_returns(self):
        offsets = [(1,0),(-1,0),(2,0),(-2,0),(0,2)]
        base = [[.025+.05*i,.025+.05*j,.025] for i,j in offsets]
        for gap in (False, True):
            levels = [-.075,-.025,.025,.075,.125,.525]
            if gap:
                levels.pop(0)
            xyz = np.array(base+[[.025,.025,z] for z in levels])
            support = np.array([10]*5+[10]*(len(levels)-1)+[28])
            h, _, _, split = _surface_layers(xyz, support, context=True)
            self.assertEqual(split, 5)
            self.assertEqual(len(h)-split, int(not gap))
            if not gap:
                self.assertAlmostEqual(h[-1,2], .025)

    def test_live_and_primary_take_priority_on_output_lattice(self):
        with tempfile.TemporaryDirectory() as tmp:
            scene = Path(tmp)
            meta = dict(format='s100-prior-1',resolution=.05,start_base=np.eye(4).tolist())
            (scene/'metadata.yaml').write_text(json.dumps(meta))
            terrain = Terrain(scene, self.patch())
            # Isolate the secondary column to exercise the 10 cm collision.
            from scipy.spatial import cKDTree
            terrain.xyz = np.array([[.025,.025,.4],[.075,.025,-.125]])
            terrain.tree = cKDTree(terrain.xyz[:,:2])
            terrain.primary_count = 1
            terrain.score = np.array([10.,100.])
            live = np.full(SIZE,np.nan)
            separate = terrain.crop(np.eye(4), live)
            j = np.nanargmin(separate)
            self.assertAlmostEqual(separate[j], -.125)
            live[j] = .15
            self.assertTrue(np.isnan(terrain.crop(np.eye(4), live)[j]))
            combined = terrain.crop(planar(.05,0,0,0))
            self.assertEqual(np.isfinite(combined).sum(), 1)
            self.assertAlmostEqual(np.nanmax(combined), .4)


class ArchiveTest(TestCase):
    def test_mixed_sources_rebuild_without_staging_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            source=root/'.map.partial'
            source.mkdir()
            stamps=np.arange(6)*80_000_000
            pose=np.array([[t,0,0,0,0,0,0,1] for t in stamps])
            np.savez(source/'session.npz', stamps=stamps, sources=['depth','lidar']*3,
                     odom=pose, path=pose)
            for i in range(6):
                np.save(source/f'{i}.npy', [[1.,0.,-.4],[1.,.2,float(i%2)]])
            meta=finish(source,filter_dynamic=True,keep_scans=True)
            scene=root/'map'
            (source/'export').rename(scene)
            shutil.rmtree(source)
            self.assertEqual(meta['scan_archive']['count'],6)
            dest=root/'replay'
            self.assertEqual(rebuild(scene,dest)['captures'],dict(depth=3,lidar=3))
            for name in ['global_map.pcd','elevation_map.pcd','unfiltered/global_map.pcd']:
                self.assertEqual((scene/name).read_bytes(),(dest/name).read_bytes())
            with self.assertRaises(FileExistsError):
                rebuild(scene,dest)
            (scene/'scans/1.npy').unlink()
            with self.assertRaises(FileNotFoundError):
                rebuild(scene,root/'missing')
            self.assertFalse((root/'missing').exists())
