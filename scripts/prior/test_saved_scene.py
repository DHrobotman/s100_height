import tempfile
from pathlib import Path
from unittest import TestCase
import numpy as np
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

from audit_scene import audit
from build_scene import Recorder,finish
from relocalize import RouteSearch
from terrain import apply,planar,read_pcd


class SceneRecordTest(TestCase):
    def test_export_and_retrieve_rotated_scan(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)
            ts=np.arange(6)*50_000_000
            path=np.array([[t,1.,2.,0.,0.,0.,0.,1.] for t in ts])
            odom=path.copy()
            odom[:,1:3]=0.
            points=np.random.default_rng(9).uniform([-3,-2,0],[1,3,1],(2000,3))
            for i in range(len(ts)):
                np.save(p/f'{i}.npy',points)
            loops=np.zeros((1,48))
            loops[0,4]=1.
            np.savez(p/'session.npz',stamps=ts,sources=['lidar']*len(ts),epoch=20_000_000_000,
                     odom=odom,path=path,loops=loops,received=True)
            meta=finish(p)
            self.assertEqual(meta['lidar_keyframes'],1)
            self.assertEqual(meta['loop_constraints'],1)
            scene=p/'export'
            xyz,_=read_pcd(scene/'global_map.pcd')
            search=RouteSearch(scene,xyz)
            with np.load(scene/'localization/keyframes.npz') as data:
                self.assertEqual(data['offsets'][-1],len(data['xyz']))
                rotated=apply(planar(0,0,0,-np.pi/2),data['xyz'])
            guesses=search.keyframes.candidates(rotated)
            np.testing.assert_allclose(guesses[0],planar(1,2,0,np.pi/2),atol=1e-5)
            self.assertEqual(audit(scene)['global_loop_constraints'],1)
            self.assertEqual(audit(scene)['fixed_vs_saved_m']['max'],0.)
            (scene/'localization/keyframes.npz').unlink()
            self.assertIsNone(RouteSearch(scene,xyz).keyframes)

    def test_loop_snapshot_validation(self):
        rec=Recorder.__new__(Recorder)
        rec.constraints=None
        msg=Float64MultiArray()
        rec.on_constraints(msg)
        self.assertIsNone(rec.constraints)
        msg.layout.dim=[MultiArrayDimension(label='sapphire_loop_v1',size=0),
                        MultiArrayDimension(size=48)]
        rec.on_constraints(msg)
        self.assertEqual(rec.constraints.shape,(0,48))
        msg.layout.dim[0].size=1
        msg.data=[0.]*48
        rec.on_constraints(msg)
        self.assertEqual(rec.constraints.shape,(1,48))
        msg.data=[float('nan')]*48
        rec.on_constraints(msg)
        self.assertTrue(np.isfinite(rec.constraints).all())
