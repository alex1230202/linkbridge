import unittest
import numpy as np
from tools.tone_cancel import cancel_tone


class TestTone(unittest.TestCase):
    def test_off_grid_positive_and_negative_frequencies(self):
        rng=np.random.default_rng(713)
        n=np.arange(9503)
        for f in (.12548,-.49993):
            tone=9*np.exp(2j*np.pi*f*n+.31j)
            noise=.075*(rng.normal(size=len(n))+1j*rng.normal(size=len(n)))
            recovered,d=cancel_tone(tone+noise)
            self.assertTrue(d["applied"])
            self.assertLess(abs(d["tone_cycles_per_sample"]-f),2e-7)
            self.assertLess(np.sqrt(np.mean(abs(recovered-noise)**2)),.04)

    def test_not_stationary_is_not_modified(self):
        n=np.arange(9503)
        z=np.exp(2j*np.pi*(.1129*n+.091*np.maximum(n-4700,0)))
        y,d=cancel_tone(z)
        self.assertFalse(d["applied"])
        self.assertEqual(d["reason"],"tone_not_stationary")
        np.testing.assert_array_equal(y,z)

    def test_noise_not_treated_as_tone(self):
        rng=np.random.default_rng(390)
        z=rng.normal(size=401)+1j*rng.normal(size=401)
        y,d=cancel_tone(z)
        self.assertFalse(d["applied"])
        np.testing.assert_array_equal(y,z)

    def test_reject_invalid_interval(self):
        for z in [np.ones(64),np.ones((300,3)),np.full(300,np.nan)]:
            with self.assertRaises(ValueError):
                cancel_tone(z)
