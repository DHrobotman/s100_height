from unittest import TestCase
import numpy as np

from terrain import SIZE, XY, planar
from walls import LiveWalls, WallMap, overlay, columns, complete


def panel(x, ys, levels=np.arange(-.35, .86, .1)):
    return np.array([[x, y, z] for y in ys for z in levels])


class TestWalls(TestCase):
    def test_two_faces_and_open_door(self):
        ys = np.arange(-1.95, 2, .1)
        ys = ys[abs(ys)>.4]
        points = np.vstack([panel(x,ys) for x in (1.02,1.32)])
        layer = WallMap(points)
        mask = layer.crop(np.eye(4))
        x,y = XY.T
        self.assertTrue(mask[(x>1.05)&(x<1.35)&(abs(y)>.5)&(abs(y)<1.9)].all())
        self.assertFalse(mask[(abs(y)<.4)|(x<.95)|(x>1.45)].any())
        self.assertFalse(layer.crop(planar(20,0,0,0)).any())
        self.assertFalse(layer.crop(planar(0,0,-2,0)).any())

    def test_no_hallucinated_wall(self):
        ys = np.arange(-1.95,2,.1)
        for levels in [[-.4, .7],np.arange(-.35,.16,.05),np.arange(.2,1.5,.05),
                       [-.4,-.3,-.2,.3,.4,.5,.6,.7]]:
            points = np.repeat(panel(1.01,ys,levels),4,axis=0)
            self.assertFalse(WallMap(points).crop(np.eye(4)).any())
        self.assertFalse(WallMap(panel(1.02,[.05])).crop(np.eye(4)).any())
        self.assertFalse(len(columns(np.empty((0,3)))))

    def test_single_face_and_bounded_gaps(self):
        m = np.zeros((60,46),bool)
        m[10,2:7] = m[10,10:16] = True
        m[10,20:25] = True
        out=complete(m).reshape(m.shape)
        self.assertTrue(out[10,2:16].all())
        self.assertFalse(out[10,16:20].any())
        self.assertFalse(out[11:].any())

    def test_live_motion_expiry_and_future_scan(self):
        buf=LiveWalls()
        pts=panel(1.02,np.arange(-.95,1,.1))
        t=1_000_000_000
        buf.add(t,pts)
        buf.add(t+200_000_000,pts+[1.,0,0])
        base=planar(.5,0,0,0)
        mask,age=buf.crop(base,t+100_000_000)
        self.assertTrue(mask.any())
        self.assertTrue((XY[mask,0]<.7).all())
        np.testing.assert_allclose(age[mask],.1)
        self.assertFalse(buf.crop(None,t)[0].any())
        self.assertFalse(buf.crop(base,t+500_000_001)[0].any())

    def test_overlay_precedence_and_unknown(self):
        z=np.full(SIZE,np.nan)
        src=np.zeros(SIZE,np.uint8)
        z[0]=-.38
        a,b=np.arange(SIZE)<2,np.isin(np.arange(SIZE),[1,2])
        out,codes=overlay(z,src,a,b)
        np.testing.assert_equal(out[:4],[1.,1.,1.,np.nan])
        np.testing.assert_equal(codes[:4],[6,6,7,0])
        self.assertEqual(z[0],-.38)
