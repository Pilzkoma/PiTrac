#!/usr/bin/env python3
"""Tests for sim_protocol (pure: no sockets). Ported one to one from
Software/LMSourceCode/ImageProcessing/tests/shot_mode_test.cpp, plus Muni
Golf's 201 and the ready rule (docs/superpowers/specs/2026-11-30-live-shots-design.md).

    cd sp4_gspro && python -m unittest test_sim_protocol
"""

import json
import os
import tempfile
import unittest

import sim_protocol as sp

GSPRO_201 = ('{"Code":201,"Message":"GSPro Player Information",'
             '"Player":{"Handed":"LH","Club":"SW","DistanceToTarget":31.5}}')
MUNI_201 = ('{"Code":201,"Message":"Muni Golf Player Information","Player":'
            '{"Handed":"RH","Club":"PW","Surface":"Fairway","DistanceToTarget":31}}')


def info(handed="RH", club="SW", d=31.5, surface=None, ready=None, accepts=None):
    return sp.PlayerInfo(handed, club, d, surface, ready, accepts)


def parse_one(text):
    objs, _ = sp.split_objects(text)
    return [sp.parse_object(o) for o in objs]


class Rule(unittest.TestCase):
    def test_rule_table(self):
        self.assertEqual(sp.mode_for("PT", None), "putt")
        self.assertEqual(sp.mode_for("PT", 120.0), "putt")
        self.assertEqual(sp.mode_for("PT", 10.0), "putt")
        self.assertEqual(sp.mode_for("SW", 31.5), "short")
        self.assertEqual(sp.mode_for("SW", None), "short")
        self.assertEqual(sp.mode_for("PW", 43.9), "short")
        self.assertEqual(sp.mode_for("LW", 44.0), "full")
        self.assertEqual(sp.mode_for("GW", 150.0), "full")
        self.assertEqual(sp.mode_for("DR", 10.0), "short")  # changed: any club under 44 yd is short
        self.assertEqual(sp.mode_for("I7", 20.0), "short")
        self.assertEqual(sp.mode_for("H4", 43.9), "short")
        self.assertEqual(sp.mode_for("DR", 44.0), "full")
        self.assertEqual(sp.mode_for("I7", None), "full")
        self.assertEqual(sp.mode_for("", None), "full")

    def test_club_case_and_unknown(self):
        self.assertEqual(sp.mode_for("sw", 20.0), "short")
        self.assertEqual(sp.mode_for("pt", None), "putt")
        self.assertEqual(sp.mode_for("7i", 20.0), "short")  # changed
        self.assertEqual(sp.mode_for("XX", 20.0), "short")  # changed

    def test_reason_text(self):
        self.assertEqual(sp.mode_reason("SW", 31.5), "SW at 31.5 yd -> short")
        self.assertEqual(sp.mode_reason("SW", None), "SW, no distance -> short")
        self.assertEqual(sp.mode_reason("", None), "no club -> full")


class Parsing(unittest.TestCase):
    def test_parse_201(self):
        (ev,) = parse_one(GSPRO_201)
        self.assertEqual(ev["code"], 201)
        i = ev["info"]
        self.assertEqual((i.handed, i.club, i.distance_yd), ("LH", "SW", 31.5))
        self.assertIsNone(i.ball_ready)
        (ev,) = parse_one('{"Code":201,"Message":"GSPro Player Information",'
                          '"Player":{"Handed":"RH","Club":"DR"}}')
        self.assertIsNone(ev["info"].distance_yd)

    def test_glued_objects(self):
        evs = parse_one('{"Code":200,"Message":"Shot received successfully"}'
                        '{"Code":201,"Message":"GSPro Player Information",'
                        '"Player":{"Handed":"RH","Club":"PT"}}')
        self.assertEqual([e["code"] for e in evs], [200, 201])
        self.assertEqual(evs[1]["info"].club, "PT")
        objs, rest = sp.split_objects('garbage {"Code":201')
        self.assertEqual(objs, [])
        self.assertEqual(rest, '{"Code":201')

    def test_glued_two_201_the_last_wins(self):
        evs = parse_one('{"Code":201,"Player":{"Handed":"RH","Club":"SW","DistanceToTarget":20}}'
                        '{"Code":201,"Player":{"Handed":"RH","Club":"DR"}}')
        self.assertEqual([e["info"].club for e in evs], ["SW", "DR"])   # in order: the caller keeps the last
        self.assertIsNone(evs[-1]["info"].distance_yd)

    def test_bad_distance(self):
        (a,) = parse_one('{"Code":201,"Player":{"Club":"SW","DistanceToTarget":"far"}}')
        (b,) = parse_one('{"Code":201,"Player":{"Club":"SW","DistanceToTarget":-3}}')
        (c,) = parse_one('{"Code":201,"Player":{"Club":"SW","DistanceToTarget":"12.5"}}')
        self.assertIsNone(a["info"].distance_yd)
        self.assertIsNone(b["info"].distance_yd)
        self.assertEqual(c["info"].distance_yd, 12.5)

    def test_not_json_or_no_code_is_none(self):
        self.assertIsNone(sp.parse_object("{not json}"))
        self.assertIsNone(sp.parse_object('{"Message":"x"}'))
        self.assertEqual(sp.parse_object('{"Code":501,"Message":"bad"}'),
                         {"code": 501, "message": "bad"})

    def test_split_keeps_the_tail(self):
        objs, rest = sp.split_objects('{"Code":200}{"Code":2')
        self.assertEqual(objs, ['{"Code":200}'])
        self.assertEqual(rest, '{"Code":2')

    def test_split_respects_braces_in_strings(self):
        objs, rest = sp.split_objects('{"Message":"a } b {"}x')
        self.assertEqual(objs, ['{"Message":"a } b {"}'])
        self.assertEqual(rest, "")

    def test_muni_201(self):
        (ev,) = parse_one(MUNI_201)
        i = ev["info"]
        self.assertEqual((i.handed, i.club, i.distance_yd, i.surface), ("RH", "PW", 31.0, "Fairway"))
        self.assertIsNone(i.ball_ready)
        self.assertEqual(sp.mode_for(i.club, i.distance_yd), "short")

    def test_ball_ready_key(self):
        (ev,) = parse_one('{"Code":201,"Player":{"Handed":"RH","Club":"PT","BallReady":true}}')
        self.assertIs(ev["info"].ball_ready, True)
        self.assertIsNone(ev["info"].accepts_shots)

    def test_accepts_shots_key(self):
        # Golfinator since 2026-12-05: AcceptsShots after BallReady
        (ev,) = parse_one('{"Code":201,"Player":{"Handed":"RH","Club":"PT","DistanceToTarget":5.2,'
                          '"BallReady":false,"AcceptsShots":true}}')
        self.assertIs(ev["info"].ball_ready, False)
        self.assertIs(ev["info"].accepts_shots, True)
        (ev,) = parse_one('{"Code":201,"Player":{"Club":"PT","AcceptsShots":"yes"}}')
        self.assertIsNone(ev["info"].accepts_shots)


class Ready(unittest.TestCase):
    def test_ready_on_every_201_without_the_key(self):
        r = sp.ReadyRule()
        r.on_connect(0.0)
        self.assertFalse(r.ready(0.0))
        r.on_201(info(), 1.0)
        self.assertTrue(r.ready(1.0))
        r.on_shot_sent(2.0)
        self.assertFalse(r.ready(2.0))
        r.on_201(info(), 9.0)
        self.assertTrue(r.ready(9.0))

    def test_ready_only_on_ball_ready_once_the_key_was_seen(self):
        r = sp.ReadyRule()
        r.on_connect(0.0)
        r.on_201(info(ready=True), 1.0)
        self.assertTrue(r.ready(1.0))
        r.on_shot_sent(2.0)
        r.on_201(info(), 3.0)                    # a club change during the flight
        self.assertFalse(r.ready(3.0))
        r.on_201(info(ready=False), 4.0)
        self.assertFalse(r.ready(4.0))
        r.on_201(info(ready=True), 5.0)
        self.assertTrue(r.ready(5.0))

    def test_ready_after_200_fallback(self):
        r = sp.ReadyRule()
        r.on_connect(0.0)
        r.on_shot_sent(0.0)
        r.on_200(0.0)
        self.assertFalse(r.ready(7.9))
        self.assertTrue(r.ready(8.1))
        r.on_shot_sent(10.0)
        r.on_200(10.0)
        r.on_201(info(ready=False), 11.0)        # a 201 since the 200 decides instead
        self.assertFalse(r.ready(20.0))

    def test_disconnect_clears_ready_and_the_key_memory(self):
        r = sp.ReadyRule()
        r.on_connect(0.0)
        r.on_201(info(ready=True), 1.0)
        r.on_disconnect()
        self.assertFalse(r.ready(1.0))
        r.on_connect(2.0)
        r.on_201(info(), 3.0)                    # new connection: no key seen yet
        self.assertTrue(r.ready(3.0))


class ShotsDuringAnimation(unittest.TestCase):
    """The dashboard setting "Schlag waehrend der Animation"
    (docs/superpowers/specs/2026-12-05-shots-during-animation-design.md)."""

    def test_off_keeps_ball_ready(self):
        r = sp.ReadyRule()
        r.on_connect(0.0)
        r.on_201(info(ready=False, accepts=True), 1.0)   # the ball still rolls
        self.assertFalse(r.ready(1.0))
        self.assertFalse(r.ready_while_busy(1.0))
        r.on_201(info(ready=True, accepts=True), 2.0)
        self.assertTrue(r.ready(2.0))
        self.assertFalse(r.ready_while_busy(2.0))

    def test_on_ready_while_the_ball_moves(self):
        r = sp.ReadyRule(accept_while_busy=True)
        r.on_connect(0.0)
        r.on_201(info(ready=True, accepts=True), 1.0)
        self.assertTrue(r.ready(1.0))
        self.assertFalse(r.ready_while_busy(1.0))         # the next ball lies ready
        r.on_shot_sent(2.0)
        self.assertFalse(r.ready(2.0))                   # until the simulator answers again
        r.on_200(2.1)
        self.assertFalse(r.ready(20.0))                  # no 200 fallback with the key
        r.on_201(info(ready=False, accepts=True), 2.2)   # its launch
        self.assertTrue(r.ready(2.2))
        self.assertTrue(r.ready_while_busy(2.2))
        r.on_201(info(ready=True, accepts=True), 9.0)    # back at the address
        self.assertTrue(r.ready(9.0))
        self.assertFalse(r.ready_while_busy(9.0))

    def test_on_not_ready_in_the_menus(self):
        r = sp.ReadyRule(accept_while_busy=True)
        r.on_connect(0.0)
        r.on_201(info(ready=True, accepts=False), 1.0)   # main menu over a ball at its address
        self.assertFalse(r.ready(1.0))
        self.assertFalse(r.ready_while_busy(1.0))
        r.on_201(info(ready=True), 2.0)                  # a 201 without the key keeps the last value
        self.assertFalse(r.ready(2.0))

    def test_on_without_the_key_keeps_the_old_rules(self):
        # Muni, GSPro: never an AcceptsShots key
        r = sp.ReadyRule(accept_while_busy=True)
        r.on_connect(0.0)
        r.on_201(info(), 1.0)
        self.assertTrue(r.ready(1.0))
        self.assertFalse(r.ready_while_busy(1.0))
        r.on_shot_sent(2.0)
        r.on_200(2.0)
        self.assertFalse(r.ready(9.9))
        self.assertTrue(r.ready(10.1))
        self.assertFalse(r.ready_while_busy(10.1))

    def test_switching_and_reconnecting(self):
        r = sp.ReadyRule()
        r.on_connect(0.0)
        r.on_201(info(ready=False, accepts=True), 1.0)
        self.assertFalse(r.ready(1.0))
        r.accept_while_busy = True                       # switched on the dashboard
        self.assertTrue(r.ready(1.0))
        self.assertTrue(r.ready_while_busy(1.0))
        r.on_disconnect()
        r.on_connect(2.0)
        r.on_201(info(), 3.0)                            # a new connection without the key
        self.assertFalse(r.uses_accepts_shots())
        self.assertTrue(r.ready(3.0))


class StateFile(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "state.json")

    def read(self):
        with open(self.path) as fh:
            return json.load(fh)

    def test_state_file(self):
        self.assertTrue(sp.write_state(self.path, True, info(surface="Fairway"), True,
                                       "2026-11-29T12:00:00Z", 4242))
        st = self.read()
        self.assertEqual(st, {"connected": True, "handed": "RH", "club": "SW", "distance_yd": 31.5,
                              "surface": "Fairway", "mode": "short",
                              "mode_reason": "SW at 31.5 yd -> short", "ready": True,
                              "ready_while_busy": False,
                              "received_at": "2026-11-29T12:00:00Z", "pid": 4242})
        self.assertFalse(os.path.exists(self.path + ".tmp"))
        self.assertTrue(sp.write_state(self.path, False, info(), True, "2026-11-29T12:01:00Z", 4242))
        st = self.read()
        self.assertEqual((st["connected"], st["mode"], st["club"], st["ready"]), (False, "full", "SW", False))
        self.assertEqual(st["mode_reason"], "simulator disconnected -> full")
        sp.write_state(self.path, True, info(club="PW", d=None), False, "t", 1)
        self.assertIsNone(self.read()["distance_yd"])

    def test_ready_while_busy_only_when_ready_and_connected(self):
        sp.write_state(self.path, True, info(), True, "t", 1, ready_while_busy=True)
        self.assertIs(self.read()["ready_while_busy"], True)
        sp.write_state(self.path, True, info(), False, "t", 1, ready_while_busy=True)
        self.assertIs(self.read()["ready_while_busy"], False)
        sp.write_state(self.path, False, info(), True, "t", 1, ready_while_busy=True)
        self.assertIs(self.read()["ready_while_busy"], False)

    def test_no_info_yet(self):
        self.assertTrue(sp.write_state(self.path, True, None, False, "t", 1))
        st = self.read()
        self.assertEqual((st["mode"], st["club"]), ("full", None))

    def test_unwritable_state_path(self):
        self.assertFalse(sp.write_state(os.path.join(self.dir, "nope", "x.json"), True, info(),
                                        False, "t", 1))

    def test_raw_log_cap(self):
        p = os.path.join(self.dir, "player_info.log")
        for _ in range(10):
            sp.append_raw_log(p, "x" * 40, "2026-11-29T12:00:00Z", cap_bytes=200)
        self.assertTrue(os.path.exists(p + ".1"))
        self.assertLessEqual(os.path.getsize(p), 200 + 80)

    def test_raw_log_one_line_and_never_raises(self):
        p = os.path.join(self.dir, "sub", "player_info.log")
        sp.append_raw_log(p, '{"a":\n1}', "T")
        with open(p) as fh:
            self.assertEqual(fh.read(), 'T {"a": 1}\n')
        sp.append_raw_log(os.path.join(self.dir, "x\0bad", "l.log"), "x", "T")   # no exception


if __name__ == "__main__":
    unittest.main()
