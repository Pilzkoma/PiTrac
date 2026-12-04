"""live_replay.PrepTimeline: the preps the live service has at each instant
(final review I5 2026-12-03: the replay assumed every prep at once, live
gets each one its cost later and renews it every max(PREP_REFRESH_S, cost))."""

import unittest

from sp1_vision import fast_analysis, live_replay


class P(object):
    def __init__(self, t_p, cost, refined=True):
        self.t_p, self.cost_s, self.rest_refined = t_p, cost, refined
        self.rest_xyz, self.rest_note = (t_p, 0.1, 0.45), "rest of %.1f" % t_p


class Timeline(unittest.TestCase):
    def make(self, cost, unrefined=(), rests=None):
        made = []

        def mk(t_p, rest):
            made.append(t_p)
            if rests is not None:
                rests.append(rest)
            return P(t_p, cost, refined=round(t_p, 6) not in unrefined)
        return mk, made

    def test_a_prep_counts_from_its_request_plus_its_cost(self):
        mk, made = self.make(1.6)
        tl = live_replay.PrepTimeline(10.0, mk)
        self.assertIsNone(tl.at(11.0))
        self.assertAlmostEqual(tl.ready_at(), 11.6)
        self.assertAlmostEqual(tl.at(11.7).t_p, 10.0)
        # the next request when the first is back: 11.6, ready at 13.2
        self.assertAlmostEqual(tl.at(13.1).t_p, 10.0)
        self.assertAlmostEqual(tl.at(13.3).t_p, 11.6)

    def test_a_cheap_prep_is_renewed_every_refresh_period(self):
        mk, made = self.make(0.3)
        tl = live_replay.PrepTimeline(10.0, mk)
        step = fast_analysis.PREP_REFRESH_S
        self.assertAlmostEqual(tl.at(10.0 + 2 * step + 0.31).t_p, 10.0 + 2 * step)

    def test_an_unrefined_prep_is_never_used(self):
        mk, made = self.make(1.6, unrefined=(11.6,))
        tl = live_replay.PrepTimeline(10.0, mk)
        self.assertAlmostEqual(tl.at(13.3).t_p, 10.0)    # 11.6's came back coarse

    def test_an_unrefined_first_prep_is_never_ready(self):
        # live drops the pending ball and searches the rest anew (acc9 chips:
        # waiting for a later refined prep blocked on a spot that had none)
        mk, made = self.make(1.6, unrefined=(10.0,))
        tl = live_replay.PrepTimeline(10.0, mk)
        self.assertIsNone(tl.ready_at())
        self.assertEqual(made, [10.0])
        self.assertAlmostEqual(tl.first_back_s(), 11.6)

    def test_a_hit_before_ready_takes_the_first_prep_and_requests_no_later_one(self):
        # a prep requested after the hit would be built over the shot (and on
        # the Jetson's slower preps ran past the end of a short recording)
        mk, made = self.make(1.6)
        tl = live_replay.PrepTimeline(10.0, mk)
        self.assertAlmostEqual(tl.ready_at(), 11.6)
        self.assertAlmostEqual(tl.first().t_p, 10.0)
        self.assertEqual(made, [10.0])

    def test_later_preps_reuse_the_first_refined_rest(self):
        # live_shots: a refresh is asked with the ready prep's rest (2026-12-04)
        rests = []
        mk, made = self.make(0.3, rests=rests)
        tl = live_replay.PrepTimeline(10.0, mk)
        tl.at(13.0)
        self.assertIsNone(rests[0])
        self.assertGreater(len(rests), 2)
        for r in rests[1:]:
            self.assertEqual(r, ((10.0, 0.1, 0.45), "rest of 10.0"))

    def test_only_the_newest_preps_are_kept(self):
        # a prep holds ~16-66 MB; the replay ran on a 6.8 GB board (review M6)
        mk, made = self.make(0.3)
        tl = live_replay.PrepTimeline(10.0, mk)
        for k in range(30):
            tl.at(10.5 + k)
        self.assertLessEqual(len(tl.cache), 2)


if __name__ == "__main__":
    unittest.main()
