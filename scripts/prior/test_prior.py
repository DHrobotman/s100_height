import tempfile
import unittest
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from terrain import (SIZE, XY, Terrain, combine, filled, planar, apply, register,
                     LowerEvidence, read_pcd, interpolate)
from build_scene import finish
from online import message, read_live
from std_msgs.msg import Header


class PriorTest(unittest.TestCase):
    def test_scene(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)
            a=[0,0,0,1]
            times=np.arange(5)*50000000
            odom=np.array([[t,0,0,0,*a] for t in times])
            path=np.array([[t,2,-1,.2,*a] for t in times])
            np.savez(p/'session.npz',stamps=times,odom=odom,path=path,sources=['lidar','depth','lidar','depth','lidar'])
            for j in range(5):
                pts=[[1.01,.06,-.38],[1.01,.06,.11],[.61,.06,-.38]]
                if j==0:
                    pts+=[[2.,2.,.75]]*500
                np.save(p/f'{j}.npy',np.array(pts))
            result=finish(p)
            self.assertEqual(result['global_points'],3)
            self.assertEqual(result['elevation_cells'],2)
            grid=Terrain(p/'export')
            xyz,count=read_pcd(p/'export'/'global_map.pcd')
            self.assertTrue((count==5).all())
            self.assertGreater(xyz[:,0].min(),2.5)
            z=grid.crop(planar(2,-1,.2,0))
            self.assertAlmostEqual(float(np.nanmax(z)),.125,places=5)
            self.assertAlmostEqual(float(np.nanmin(z)),-.375,places=5)
            turned=grid.crop(planar(2,-1,.2,np.pi/2))
            self.assertLess(XY[np.nanargmax(turned),1],-.9)
            self.assertTrue(np.isnan(grid.crop(planar(20,0,0,0))).all())
            with open(p/'export'/'global_map.pcd','ab') as f:
                f.write(b'x')
            with self.assertRaises(ValueError):
                read_pcd(p/'export'/'global_map.pcd')

    def test_merge(self):
        n=np.nan
        p=np.array([n,n,-.38,.21,-.38,.1,.1])
        live=np.array([n,-.17,n,.23,.16,-.38,-.38])
        age=np.array([n,.1,n,0,0,0,.7])
        z,src=combine(p,live,age,False)
        np.testing.assert_allclose(filled(z),[-.38,-.17,-.38,.216,.16,.1,.1],atol=1e-6)
        np.testing.assert_array_equal(src,[0,2,1,3,4,1,1])
        z,src=combine(p,live,age,True)
        self.assertEqual(src[5],1)
        self.assertEqual(z[5],p[5])
        self.assertEqual(src[6],1)

    def test_raised_floor_and_new_obstacles(self):
        ground = -.55
        prior = ground + np.array([.10, .10, .10, .10, .10, .05, .0, -.10])
        live = prior + np.array([-.04, -.30, .04, .30, .30, -.04, -.30, -.30])
        age = np.zeros_like(prior)
        age[4] = .61
        z, src = combine(prior, live, age, True, ground=ground)
        np.testing.assert_allclose(z-ground, [.10,.10,.112,.40,.10,.038,-.30,-.40])
        np.testing.assert_array_equal(src, [1,1,3,4,1,3,5,5])

    def test_outside_map(self):
        missing=np.full(SIZE,np.nan)
        live=missing.copy()
        live[:2]=[-.12,.25]
        age=missing.copy()
        age[:2]=[.1,1.2]
        z,src=combine(missing,live,age,False)
        out=message(Header(),z,src,age,-.38)
        rows=np.frombuffer(out.data,'<f4').reshape(SIZE,7)
        self.assertAlmostEqual(rows[0,2],-.12)
        self.assertEqual(rows[0,5],2)
        self.assertTrue((rows[1:,2]==np.float32(-.38)).all())
        self.assertTrue((rows[1:,5]==0).all())
        self.assertTrue((rows[:,3]==1).all())

    def test_output(self):
        z=np.full(SIZE,np.nan)
        src=np.zeros(SIZE)
        msg=message(Header(),z,src,z,-.38)
        data=np.frombuffer(msg.data,'<f4').reshape(SIZE,-1)
        self.assertTrue((data[:,2]==np.float32(-.38)).all())
        self.assertTrue((data[:,3]==1).all())
        self.assertTrue((data[:,5]==0).all())
        live,_=read_live(msg)
        self.assertTrue(np.isfinite(live).all())

    def test_lower(self):
        x=np.full(SIZE,np.nan)
        x[10]=-.38
        x[12]=.02
        seen=LowerEvidence()
        def check(t,age):
            confirmed=seen.update(np.eye(4),t,x,x-.38,np.full(SIZE,age))
            self.assertFalse(confirmed[12])
            return confirmed[10]
        self.assertFalse(check(1.,0))
        self.assertFalse(check(1.1,.1))
        self.assertFalse(check(1.2,0))
        self.assertTrue(check(1.3,0))
        self.assertFalse(check(3.,0))

    def test_alignment(self):
        rng=np.random.default_rng(4)
        a=rng.uniform(-1.,1.,(1200,3))
        target=planar(.04,-.03,.02,.02)
        result=register(cKDTree(apply(target,a)),a,np.eye(4))
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result[0],target,atol=.002)
        a[:,2]=0
        self.assertIsNone(register(cKDTree(a),a,np.eye(4)))
        self.assertIsNone(register(cKDTree(a),a,planar(10,0,0,0)))

    def test_no_extrapolation(self):
        rows=[[0,0,0,0,0,0,0,1],[100,1,0,0,0,0,0,1]]
        poses,ok=interpolate(rows,[-1,0,50,100,101],90)
        np.testing.assert_equal(ok,[False,True,False,True,False])
        self.assertEqual(poses[2,0,3],.5)


if __name__=='__main__':
    unittest.main()
