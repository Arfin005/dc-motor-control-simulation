import unittest
import motor
class MotorTests(unittest.TestCase):
    def test_equilibrium(self):
        p = motor.Motor()
        di, dw = motor.derivative((9.0, 20.0), 6.5, 0.5, p)
        self.assertAlmostEqual(di, 0.0)
        self.assertAlmostEqual(dw, 0.0)
        i, w = motor.rk4((9.0, 20.0), 6.5, 0.5, 0.001, p)
        self.assertAlmostEqual(i, 9.0)
        self.assertAlmostEqual(w, 20.0)
    def test_zero_state(self):
        p = motor.Motor()
        self.assertEqual(motor.derivative((0.0, 0.0), 0.0, 0.0, p), (0.0, 0.0))
    def test_closed_loop(self):
        rows = list(motor.simulate())
        self.assertGreater(len(rows), 100)
        self.assertLess(abs(rows[-1][2] - 20.0), 1.0)
        self.assertTrue(all(abs(row[3]) <= 24.0 for row in rows))
    def test_invalid_step(self):
        with self.assertRaises(ValueError):
            list(motor.simulate(dt=0.0))
if __name__ == "__main__":
    unittest.main()
