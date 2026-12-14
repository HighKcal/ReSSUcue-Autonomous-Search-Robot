import unittest

from tools.replay import opening_example, post_stop_trace, read_stops, summarize


class EvidenceTests(unittest.TestCase):
    def test_continuous_opening(self):
        events, plan = opening_example()
        self.assertEqual(events, [(3, "opened"), (6, "closed")])
        self.assertTrue(plan.predicted_within_window)
        self.assertEqual(plan.reverse_mm, 322)

    def test_no_opening(self):
        for distances in ((180, 290, 180), (180, 290, -1, 300), (310, 320, 315)):
            with self.subTest(distances=distances):
                self.assertEqual(opening_example(distances), ([], None))

    def test_stops(self):
        c = summarize()
        self.assertEqual((c["total"], c["initial_ok"], c["final_ok"]), (453, 177, 438))
        self.assertEqual((c["skipped"], c["balanced"], c["stalled"]), (177, 261, 15))
        self.assertEqual((c["better"], c["same"], c["worse"]), (2, 7, 6))

    def test_examples(self):
        rows = {r["sample"]: (r["outcome"], a, b) for r, a, b in read_stops()}
        self.assertEqual(rows[410], (3, 5, 0))
        self.assertEqual(rows[413], (4, 3, 5))

    def test_odd_counts_persist_despite_quiet_output_reports(self):
        first, last = post_stop_trace()
        self.assertEqual((first["raw_right"], last["raw_right"]), (29, 1410))
        self.assertEqual(last["elapsed_ms"] - first["elapsed_ms"], 4487)
        self.assertEqual((last["net_right"], last["encoder_flags"]), (-1356, 0))
