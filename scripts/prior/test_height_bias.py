from unittest import TestCase

import numpy as np

from terrain import HeightBias, SIZE, XY, combine


class HeightBiasTest(TestCase):
    def setUp(self):
        self.ground = np.full(SIZE, -.38)
        self.fresh = np.zeros(SIZE)
        self.bias = HeightBias()

    def test_both_drift_signs_on_ramp_with_step_and_missing_cells(self):
        for sign in (-1, 1):
            self.bias.reset()
            # Test on a slope with a fixed tread and a new obstacle.
            terrain = self.ground + .03*XY[:, 0]
            terrain[XY[:, 1] < -2] += .17
            live = terrain.copy()
            obstacle = (XY[:, 0] > 2) & (XY[:, 1] > 1)
            live[obstacle] += .32
            live[:100] = np.nan
            for i in range(101):
                shift = sign*.002*i
                prior = terrain-shift
                prior[0] = np.nan
                corrected = self.bias.correct(i/10, prior, live, self.fresh)
                self.assertTrue(np.isnan(corrected[0]))
            self.assertAlmostEqual(self.bias.shift, shift)
            np.testing.assert_allclose(corrected[1:], terrain[1:])
            np.testing.assert_allclose(prior[1:], terrain[1:]-shift)
            z, src = combine(corrected, live, self.fresh, False)
            np.testing.assert_allclose(z[obstacle], live[obstacle])
            self.assertTrue((src[obstacle] == 4).all())
            self.assertEqual(src[0], 0)

    def test_step_missing_near_support_and_narrow_strip(self):
        for change in (.05, .14, .4, .07*(XY[:, 0] >= 1.2),
                       np.where(abs(XY[:, 1]) < .35, .07, np.nan)):
            for i in range(15):
                self.bias.correct(i/10, self.ground, self.ground+change, self.fresh)
            self.assertEqual(self.bias.shift, 0.)
            self.bias.reset()

    def test_new_capture_required_slew_limited_and_expired(self):
        prior = self.ground-.07
        self.bias.correct(1., prior, self.ground, self.fresh)
        for dt in (.0, .1, .2):
            self.bias.correct(1.+dt, prior, self.ground, self.fresh+dt)
        self.assertEqual(self.bias.shift, 0.)
        self.bias.correct(1.3, prior, self.ground, self.fresh)
        self.assertAlmostEqual(self.bias.shift, .02)
        self.bias.correct(1.4, prior, self.ground, self.fresh+1.)
        self.assertAlmostEqual(self.bias.shift, .02)
        self.bias.correct(4., prior, self.ground, self.fresh+1.)
        self.assertEqual(self.bias.shift, 0.)
        self.assertIsNone(self.bias.previous)

    def test_conflicting_layers_and_unmeasured_cells(self):
        prior = self.ground-.07
        for i in range(15):
            mixed = self.ground.copy()
            mixed[XY[:, 1] < 0] -= .14
            self.bias.correct(i/10, prior, mixed, self.fresh)
        self.assertEqual(self.bias.shift, 0.)
        sparse = self.ground.copy()
        sparse[199:] = np.nan
        for i in range(15):
            self.bias.correct(2+i/10, prior, sparse, self.fresh)
        self.assertEqual(self.bias.shift, 0.)
