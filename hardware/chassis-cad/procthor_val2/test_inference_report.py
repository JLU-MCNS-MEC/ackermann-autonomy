import unittest

from inference_report import summarize


class ReportTests(unittest.TestCase):
    def test_excludes_stationary_warmup(self):
        def reply(t, age):
            return {
                "capture_s": t,
                "age_s": age,
                "latency_ms": 100 if t else 3000,
                "target_source": "route recovery",
                "timing_ms": {"read": 2},
            }

        result = summarize([reply(0, 0), reply(0.2, 1.0), reply(1.2, 1.1)])
        self.assertEqual(result["replies"], 2)
        self.assertEqual(result["over_one_second"], 1)
        self.assertEqual(result["age_p95_s"], 1.1)
        self.assertEqual(result["median_generation_ms"], 100)
        self.assertEqual(result["median_ms"]["read"], 2)
        self.assertAlmostEqual(result["frequency_hz"], 2 / 2.3)

    def test_negative_age(self):
        with self.assertRaises(ValueError):
            summarize([{"capture_s": 0, "age_s": 0}, {"capture_s": 1, "age_s": -0.1}])

    def test_missing_and_duplicate(self):
        for records in ([], [{"capture_s": 0, "age_s": 0}] * 2):
            with self.assertRaises(ValueError):
                summarize(records)
