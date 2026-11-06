"""Regression on the first real clip (data/bench/DJI_20261105095429_0001_D, the author's gesture series, O4 Air Unit Pro).

The whole clip (2515 frames of real MediaPipe landmarks, no video) goes through the bench replay with the current
engines and is compared with the author's labels. What must hold (measured 06.11.2026):
  * 0 false positives and 0 false landings for the raw engines and for the production FSM;
  * both "sit down" signals are found (the second one was lost to the walking filter before 06.11.2026);
  * ORBIT is found on the second circle (before 06.11.2026 only on the third, 5.06 s after the start);
  * the first DRONY sweep, made 0.42 s before COMMAND_READY, is executed by the FSM from the early-command buffer.
numpy only; skipped if the dataset is not in the checkout.
"""
import os
import unittest

from bench.labels import load_labels
from bench.metrics import evaluate
from bench.replay import ReplayConfig, replay_file

CLIP_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "data", "bench", "DJI_20261105095429_0001_D")
LANDMARKS = os.path.join(CLIP_DIR, "DJI_20261105095429_0001_D.landmarks.jsonl")
LABELS = os.path.join(CLIP_DIR, "DJI_20261105095429_0001_D.labels.txt")


@unittest.skipUnless(os.path.isfile(LANDMARKS) and os.path.isfile(LABELS), "clip dataset not in the checkout")
class TestFirstRealClip(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = replay_file(LANDMARKS, ReplayConfig())
        intervals = load_labels(LABELS)
        duration = cls.result.rows[-1]["t_s"] if cls.result.rows else 0.0
        cls.metrics = {eng: evaluate(cls.result.events, intervals, engine=eng, duration_s=duration)
                       for eng in ("raw", "processor")}

    def recalled(self, engine, gesture):
        m = self.metrics[engine].per_gesture[gesture]
        return m.n_recalled, m.n_intervals

    def test_no_false_positives_and_no_false_landings(self):
        for eng, m in self.metrics.items():
            self.assertEqual(m.total_fp, 0, eng)
            self.assertEqual(m.landing_fp, 0, eng)

    def test_both_sit_down_signals_found(self):
        self.assertEqual(self.recalled("raw", "SINE_LAND"), (2, 2))
        self.assertEqual(self.recalled("processor", "SINE_LAND"), (2, 2))

    def test_orbit_found_on_the_second_circle(self):
        self.assertEqual(self.recalled("raw", "ORBIT"), (1, 1))
        first = min(e.t_s for e in self.result.events if e.engine == "detector" and e.gesture == "ORBIT")
        self.assertLess(first, 14.5)
        orbit = [e for e in self.result.events if e.engine == "detector" and e.gesture == "ORBIT"]
        self.assertTrue(all(11.2 <= e.t_s <= 18.0 for e in orbit), [e.t_s for e in orbit])

    def test_early_drony_executed_from_the_buffer(self):
        buffered = [e for e in self.result.events if e.engine == "processor" and e.gesture == "DRONY"
                    and e.details.get("buffered")]
        self.assertTrue(buffered)
        self.assertAlmostEqual(buffered[0].t_s, 23.91, delta=0.05)


if __name__ == "__main__":
    unittest.main()
