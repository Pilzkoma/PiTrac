#!/usr/bin/env python3
"""Tests for sim_link against a fake simulator on 127.0.0.1 (runs on Windows
and on the Jetson; the Unix-socket server is not exercised here, its core
handle_message is).

    cd sp4_gspro && python -m unittest test_sim_link
"""

import json
import os
import socket
import sqlite3
import tempfile
import threading
import time
import unittest

import lm_settings
import shot_db
import sim_link
import sim_protocol as sp
from shot_db import ShotDB

MUNI_201 = ('{"Code":201,"Message":"Muni Golf Player Information","Player":'
            '{"Handed":"RH","Club":"PW","Surface":"Fairway","DistanceToTarget":31}}')
ROLLING_201 = ('{"Code":201,"Message":"Golfinator Player Information","Player":{"Handed":"RH",'
               '"Club":"PT","DistanceToTarget":5.2,"BallReady":false,"AcceptsShots":true}}')
BALL = {"Speed": 10.36, "VLA": 33.0, "HLA": 1.2, "TotalSpin": 1064.9, "SpinAxis": 0.0,
        "BackSpin": 1064.9, "SideSpin": 0.0}


class FakeSim:
    """A simulator: accepts one launch monitor, collects what it sends."""

    def __init__(self, auto_200=True):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.auto_200 = auto_200
        self.received = []
        self.conn = None
        self.connected = threading.Event()
        self._stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        self.srv.settimeout(0.2)
        while not self._stop:
            try:
                c, _ = self.srv.accept()
            except (socket.timeout, OSError):
                continue
            self.conn = c
            self.connected.set()
            buf = ""
            c.settimeout(0.2)
            while not self._stop:
                try:
                    data = c.recv(65536)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                buf += data.decode()
                objs, buf = sp.split_objects(buf)
                for o in objs:
                    msg = json.loads(o)
                    self.received.append(msg)
                    if self.auto_200 and not msg["ShotDataOptions"].get("IsHeartBeat"):
                        c.sendall(b'{"Code":200,"Message":"Shot received successfully"}')
            self.connected.clear()

    def send(self, text):
        self.conn.sendall(text.encode())

    def drop(self):
        self.conn.shutdown(socket.SHUT_RDWR)
        self.conn.close()

    def close(self):
        self._stop = True
        try:
            if self.conn:
                self.conn.close()
        except OSError:
            pass
        self.srv.close()

    def heartbeats(self):
        return [m for m in self.received if m["ShotDataOptions"].get("IsHeartBeat")]

    def shots(self):
        return [m for m in self.received if not m["ShotDataOptions"].get("IsHeartBeat")]


def wait_for(cond, timeout=6.0):
    t = time.time() + timeout
    while time.time() < t:
        if cond():
            return True
        time.sleep(0.02)
    return False


class LinkTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.state = os.path.join(self.dir, "state.json")
        self.log = os.path.join(self.dir, "player_info.log")
        self.sim = FakeSim()
        self.settings = os.path.join(self.dir, "settings.json")
        self.link = sim_link.SimLink("127.0.0.1", self.sim.port, state_path=self.state,
                                     raw_log=self.log, reconnect_s=0.2, heartbeat_s=0.5,
                                     settings_path=self.settings, settings_poll_s=0.1)
        self.link.start()
        self.assertTrue(self.sim.connected.wait(5))

    def tearDown(self):
        self.link.stop()
        self.sim.close()

    def read_state(self):
        try:
            with open(self.state) as fh:
                return json.load(fh)
        except (OSError, ValueError):
            return {}

    def test_connects_and_heartbeats(self):
        self.assertTrue(wait_for(lambda: self.sim.heartbeats()))
        hb = self.sim.heartbeats()[0]["ShotDataOptions"]
        self.assertTrue(hb["LaunchMonitorIsReady"])
        self.assertFalse(hb["LaunchMonitorBallDetected"])
        self.assertTrue(wait_for(lambda: self.read_state().get("connected") is True))

    def test_muni_201_makes_ready(self):
        self.sim.send(MUNI_201)
        self.assertTrue(wait_for(lambda: self.read_state().get("ready") is True))
        st = self.read_state()
        self.assertEqual((st["mode"], st["surface"], st["club"]), ("short", "Fairway", "PW"))
        with open(self.log) as fh:
            self.assertIn("Muni Golf Player Information", fh.read())

    def test_shot_round_trip(self):
        self.sim.send(MUNI_201)
        self.assertTrue(wait_for(lambda: self.read_state().get("ready") is True))
        self.assertEqual(self.link.send_shot(BALL, "PW"), 200)
        (shot,) = self.sim.shots()
        self.assertEqual(shot["BallData"]["BackSpin"], 1064.9)
        self.assertEqual(shot["BallData"]["Backspin"], 1064.9)
        self.assertEqual(shot["Units"], "Yards")
        self.assertTrue(shot["ShotDataOptions"]["ContainsBallData"])
        self.assertTrue(wait_for(lambda: self.read_state().get("ready") is False))

    def test_ball_detected_goes_out_at_once(self):
        self.assertTrue(wait_for(lambda: self.sim.heartbeats()))
        n = len(self.sim.heartbeats())
        t0 = time.time()
        self.link.set_ball_detected(True)
        self.assertTrue(wait_for(lambda: len(self.sim.heartbeats()) > n, timeout=0.4))
        self.assertLess(time.time() - t0, 0.4)
        self.assertTrue(self.sim.heartbeats()[-1]["ShotDataOptions"]["LaunchMonitorBallDetected"])

    def test_shots_during_animation_setting(self):
        # docs/superpowers/specs/2026-12-05-shots-during-animation-design.md
        self.sim.send(ROLLING_201)
        self.assertTrue(wait_for(lambda: self.read_state().get("club") == "PT"))
        self.assertIs(self.read_state()["ready"], False)       # off: waits for BallReady
        lm_settings.write_settings({"shots_during_animation": True}, self.settings)
        self.assertTrue(wait_for(lambda: self.read_state().get("ready") is True))
        self.assertIs(self.read_state()["ready_while_busy"], True)
        lm_settings.write_settings({"shots_during_animation": False}, self.settings)
        self.assertTrue(wait_for(lambda: self.read_state().get("ready") is False))
        self.assertIs(self.read_state()["ready_while_busy"], False)

    def test_disconnect_marks_state(self):
        self.sim.send(MUNI_201)
        self.assertTrue(wait_for(lambda: self.read_state().get("ready") is True))
        self.link.reconnect_s = 1.0      # long enough to see the disconnected state
        self.sim.drop()
        self.assertTrue(wait_for(lambda: self.read_state().get("connected") is False))
        st = self.read_state()
        self.assertEqual((st["ready"], st["mode"]), (False, "full"))
        self.assertTrue(self.sim.connected.wait(5))          # it reconnects
        self.assertTrue(wait_for(lambda: self.read_state().get("connected") is True))


class NoSimulator(unittest.TestCase):
    def test_send_without_connection_returns_none_fast(self):
        d = tempfile.mkdtemp()
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()                                            # nothing listens there
        link = sim_link.SimLink("127.0.0.1", port, state_path=os.path.join(d, "s.json"),
                                raw_log=os.path.join(d, "l.log"), reconnect_s=0.2,
                                settings_path=os.path.join(d, "settings.json"))
        link.start()
        try:
            t0 = time.time()
            self.assertIsNone(link.send_shot(BALL, "PW"))
            self.assertLess(time.time() - t0, 0.5)
        finally:
            link.stop()


class StubLink:
    def __init__(self, code=200):
        self.code = code
        self.sent = []
        self.ball_detected = None

    def send_shot(self, ball, club):
        self.sent.append((ball, club))
        return self.code

    def set_ball_detected(self, v):
        self.ball_detected = v


class HandleMessage(unittest.TestCase):
    def setUp(self):
        fd, self.path = tempfile.mkstemp(suffix=".db")
        os.close(fd)
        os.remove(self.path)
        self.db = ShotDB(self.path)
        p = self.db.add_player("Max")
        c = self.db.list_courses()[0]["id"]
        self.session = self.db.start_session(p, c, "Golfinator", "127.0.0.1", 921)
        self.counter = [0]

    def tearDown(self):
        self.db.close()

    def test_handle_message_logs_spin_source(self):
        link = StubLink()
        r = sim_link.handle_message(link, self.db, self.session, self.counter,
                                    {"type": "shot", "club": "PW", "ball": dict(BALL),
                                     "spin_source": "estimated", "recording": "/home/brain/shots/x"})
        self.assertEqual((r["status"], r["gspro_code"], r["shot_number"]), ("ok", 200, 1))
        (row,) = self.db.get_session_shots(self.session)
        self.assertEqual(row["spin_source"], "estimated")
        self.assertEqual(row["notes"], "/home/brain/shots/x")
        self.assertEqual(row["response_code"], 200)
        self.assertEqual(link.sent[0][1], "PW")

    def test_legacy_untyped_message_is_a_shot(self):
        r = sim_link.handle_message(StubLink(), self.db, self.session, self.counter,
                                    {"club": "7I", "ball": dict(BALL)})
        self.assertEqual(r["status"], "ok")
        self.assertEqual(len(self.db.get_session_shots(self.session)), 1)

    def test_ball_detected_message(self):
        link = StubLink()
        r = sim_link.handle_message(link, self.db, self.session, self.counter,
                                    {"type": "ball_detected", "value": True})
        self.assertEqual(r, {"status": "ok"})
        self.assertIs(link.ball_detected, True)

    def test_unknown_type_is_an_error(self):
        r = sim_link.handle_message(StubLink(), self.db, self.session, self.counter, {"type": "x"})
        self.assertEqual(r["status"], "error")

    def test_a_shot_without_simulator_is_still_logged(self):
        r = sim_link.handle_message(None, self.db, self.session, self.counter,
                                    {"type": "shot", "club": "PW", "ball": dict(BALL)})
        self.assertIsNone(r["gspro_code"])
        self.assertEqual(len(self.db.get_session_shots(self.session)), 1)


class OldDatabase(unittest.TestCase):
    def test_old_database_gets_the_column(self):
        fd, path = tempfile.mkstemp(suffix=".db")
        os.close(fd)
        os.remove(path)
        conn = sqlite3.connect(path)
        old_shots = shot_db.SCHEMA_SQL.replace("    spin_source     TEXT DEFAULT NULL,\n", "")
        conn.executescript(old_shots)
        conn.execute("INSERT INTO players (name) VALUES ('Max')")
        conn.execute("INSERT INTO sessions (player_id, target, target_ip) VALUES (1, 'x', '127.0.0.1')")
        conn.execute("INSERT INTO shots (session_id, shot_number, ball_speed) VALUES (1, 1, 50.0)")
        conn.commit()
        cols = [r[1] for r in conn.execute("PRAGMA table_info(shots)")]
        conn.close()
        self.assertNotIn("spin_source", cols)
        db = ShotDB(path)
        cols = [r[1] for r in db.conn.execute("PRAGMA table_info(shots)")]
        self.assertIn("spin_source", cols)
        self.assertEqual(db.get_session_shots(1)[0]["ball_speed"], 50.0)
        db.close()


class FailedSend(unittest.TestCase):
    """final review I5: a shot the simulator never answered is logged as not
    sent (response_code -1), not as accepted; --no-forward stays NULL."""

    def test_failed_send_is_logged_as_not_sent(self):
        fd, path = tempfile.mkstemp(suffix=".db")
        os.close(fd)
        os.remove(path)
        db = ShotDB(path)
        p = db.add_player("Max")
        sess = db.start_session(p, db.list_courses()[0]["id"], "Muni Golf", "127.0.0.1", 9210)
        r = sim_link.handle_message(StubLink(code=None), db, sess, [0],
                                    {"type": "shot", "club": "PW", "ball": dict(BALL)})
        self.assertIsNone(r["gspro_code"])
        r2 = sim_link.handle_message(None, db, sess, [1], {"type": "shot", "club": "PW", "ball": dict(BALL)})
        codes = [row["response_code"] for row in db.get_session_shots(sess)]
        self.assertEqual(codes, [-1, None])
        db.close()



class Heartbeat(unittest.TestCase):
    def test_the_heartbeat_comes_well_inside_a_simulators_status_timeout(self):
        # 2026-12-04 live: Golfinator calls a launch monitor silent after
        # 5.0 s (OpenConnect.h StatusTimeoutS); a heartbeat every 5.0 s
        # landed just past it and the "ready" sign blinked off at every one
        self.assertLessEqual(sim_link.HEARTBEAT_S, 2.0)


if __name__ == "__main__":
    unittest.main()
