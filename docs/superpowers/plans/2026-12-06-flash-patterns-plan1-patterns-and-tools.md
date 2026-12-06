# Flash patterns, plan 1: patterns, switching, recording tools, fast mark reading — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Everything of the flash-pattern design that does not need the owner at the mat: the pattern per shot mode (putts on the same edge), re-arming on a pattern change, the short-game rule by distance for every club, the coded flash train and a tool to record it, and a fast mark reader.

**Architecture:** Two new pure modules — `flash_code.py` (gap bands per club group, code generation and checks) and `flash_patterns.py` (which pattern a shot-mode state gets, its Teensy lines, camera setup and `trigger.json` record) — consumed by `live_capture`, `live_shots` and `strobe_shot`. The live `full` pattern stays switched off (`FULL_TRAIN_LIVE = False`, `full` keeps today's offset pattern) until plan 3 brings the analysis that reads it. The firmware is not changed: the train runs on the existing `RUN` command.

**Tech Stack:** Python 3.8 on the Jetson (numpy 1.17, OpenCV 4.5.4), `unittest`; C++17 Boost.Test (`shot_mode`); Teensy firmware v0.5 host tests (g++).

**Spec:** `docs/superpowers/specs/2026-12-06-flash-patterns-per-shot-design.md`

**Status:** approved by the owner 2026-12-06 and executed the same day on branch `flash-patterns` (Tasks 1-7, final review with fixes `cce6e46`); Task 8 is open (owner at the mat).

**Later plans (not here):** plan 2 — the full-swing analysis offline (copies per frame, matching copies to flashes by the code, stereo per flash, `ball_track` fit, replay judge), built on the M3/M4 recordings; plan 3 — live `full` (switch `FULL_TRAIN_LIVE` on), the slow-ball switch, measured spin live for `short` and `full`.

## Global Constraints

- No hardware change; the firmware is not reflashed in this plan (owner 2026-12-06).
- Never auto exposure; manual exposure set before streaming; gain `FIXED_GAIN` = 50 (CLAUDE.md "never auto exposure", `test_fixed_camera_state`).
- Putts: trigger mode, both edges at t = 0, one 100 µs flash 900 µs after them, 0.5 ms exposure (`EXPOSURE_UNITS` = 5), 10 ms period.
- `short`: unchanged — cam2 1000 µs after cam1, one flash each (`trigger_seq.offset_schedule()` defaults).
- `full` train: free-running, exposure 80 units (8.0 ms), pulse 30 µs, gaps by club group: `driver` (DR, W*, H*) 0.8–1.2 ms, `irons` (I*) 1.0–1.6 ms, `wedges` (PW, GW, SW, LW) and unknown 1.4–1.7 ms; throws (M3/M4 only) 4.4–6.6 ms.
- Short-game rule: `short` for any club below 44 yd (`SHORT_GAME_MAX_YD`), and for a wedge without distance; `PT` always `putt`.
- No `git stash`, no `git commit -a`; add paths one by one. Branch `flash-patterns`, cut from `fast-live` at `278b209`.
- Python tests run on the Jetson (target platform): `.superpowers/sdd/2026-08-09-stereo-triangulation-block1/run-tests <module>` — its `JET=` line still says `192.168.178.194`, change it to `brain@192.168.178.43` first (WiFi since 2026-11-07). Pure modules may also run on Windows with `python -m unittest <module>`.
- One recording-loading run at a time on the Jetson (6.8 GB).
- Deploying to the Jetson's live service is the owner's call: `~/JetsonLM` is on branch `schlag-waehrend-animation` (`fast-live` + `0720873`), work of another session.

## Review Focus

1. A pattern change while the ball is already READY must re-arm and come back to READY only on the new pattern; a shot must never be analysed with a `trigger.json` that names another pattern (Task 5 test `test_pattern_change_while_ready_rearms_and_drops_ready`).
2. An early arm (simulator still busy) followed by a 201 with a different pattern must re-arm when the simulator catches up (Task 5 test `test_caught_up_with_other_pattern_rearms`).
3. `full` armed live before plan 3 must not feed a free-running train to the trigger-mode tracker (Task 2 test `test_full_is_offset_while_live_train_is_off`).
4. A club code the code table does not know (lower case, blank, `None`, a new GSPro code) must fall to the wedge band, never raise (Task 1 test `test_unknown_and_odd_codes_are_wedges`).
5. Switching from free-running back to trigger mode must re-arm the trigger lines and restore 0.5 ms exposure before frames are accepted (Task 4 test `test_full_then_putt_restores_trigger_and_exposure`).

---

### Task 1: Flash code — bands, groups, generation, checks

**Files:**
- Create: `sp1_vision/flash_code.py`
- Test: `sp1_vision/tests/test_flash_code.py`

**Interfaces:**
- Produces:
  - `GAP_BANDS_MS: dict` = `{"driver": (0.8, 1.2), "irons": (1.0, 1.6), "wedges": (1.4, 1.7), "throw": (4.4, 6.6)}`
  - `WINDOW = 4` (gaps per identifying window, i.e. 5 consecutive copies)
  - `club_group(club) -> str` — `"driver" | "irons" | "wedges"`
  - `make_code(band_ms: tuple, seed: int = 0) -> list` — gap lengths in ms (flash start to flash start)
  - `windows_distinct(gaps: list, w: int = WINDOW, tol: float = 0.03) -> bool`
  - `merge_detectable(band_ms: tuple) -> bool` — `band_ms[1] < 2 * band_ms[0]`

- [ ] **Step 1: Write the failing tests**

```python
class ClubGroup(unittest.TestCase):
    def test_woods_hybrids_driver(self):
        for c in ("DR", "W3", "W5", "H4", "h4"):
            self.assertEqual(fc.club_group(c), "driver")
    def test_irons(self):
        for c in ("I3", "I7", "I9"):
            self.assertEqual(fc.club_group(c), "irons")
    def test_unknown_and_odd_codes_are_wedges(self):
        for c in ("PW", "GW", "SW", "LW", "", None, "XX", "PT"):
            self.assertEqual(fc.club_group(c), "wedges")

class Code(unittest.TestCase):
    def test_every_band_code_is_valid(self):
        for name, band in fc.GAP_BANDS_MS.items():
            g = fc.make_code(band)
            self.assertLessEqual(len(g), 64)                       # firmware MAX_INTERVALS
            self.assertGreaterEqual(sum(g), 40.0)                  # >= 2 x the longest flight in view
            self.assertTrue(all(band[0] - 1e-9 <= x <= band[1] + 1e-9 for x in g))
            levels = sorted(set(round(x, 6) for x in g))
            self.assertTrue(all(b / a >= 1.10 - 1e-9 for a, b in zip(levels, levels[1:])))
            self.assertTrue(fc.windows_distinct(g), name)
    def test_a_merged_gap_is_longer_than_any_single_gap(self):
        for band in fc.GAP_BANDS_MS.values():
            self.assertTrue(fc.merge_detectable(band))
    def test_windows_distinct_is_scale_free(self):
        self.assertFalse(fc.windows_distinct([1.0, 1.1, 1.0, 1.1, 1.0, 1.1] * 2))
        self.assertFalse(fc.windows_distinct([0.8, 0.8, 0.8, 0.8, 1.0, 1.0, 1.0, 1.0]))   # same up to scale
    def test_same_seed_same_code(self):
        self.assertEqual(fc.make_code((1.4, 1.7), 3), fc.make_code((1.4, 1.7), 3))
```

- [ ] **Step 2: Run to verify failure** — `python -m unittest sp1_vision.tests.test_flash_code -v` → FAIL (module missing).

- [ ] **Step 3: Implement `sp1_vision/flash_code.py`**
  - `club_group`: upper-cased code; `DR` or starting with `W`/`H` → driver; `I` + digit → irons; else wedges.
  - `windows_distinct`: all cyclic windows of `w` consecutive gaps, each divided by its own sum; two windows clash when every component differs by less than `tol`. True when no two windows clash.
  - `make_code`: levels from `band[0]` upward by ×1.10 while ≤ `band[1]` (the last level may be `band[1]` itself); a seeded `random.Random(seed)` search for a sequence of level indices, length chosen so the cycle is ≥ 40 ms and ≤ 64 gaps, accepted when `windows_distinct`. Deterministic per seed; raise `ValueError` if no code is found in a bounded number of tries.

- [ ] **Step 4: Run to verify pass** — same command → OK.

- [ ] **Step 5: Commit** — `git add sp1_vision/flash_code.py sp1_vision/tests/test_flash_code.py` and commit "flash_code: gap bands per club group, coded train, window checks".

---

### Task 2: Flash patterns — which pattern, Teensy lines, camera setup, record

**Files:**
- Create: `sp1_vision/flash_patterns.py`
- Modify: `sp1_vision/trigger_seq.py` (add `sync_schedule`)
- Test: `sp1_vision/tests/test_flash_patterns.py`, `sp1_vision/tests/test_trigger_seq.py`

**Interfaces:**
- Consumes: Task 1 (`club_group`, `GAP_BANDS_MS`, `make_code`); `trigger_seq.offset_schedule`, `trigger_seq.seq_command`.
- Produces:
  - `trigger_seq.sync_schedule(delay_us=DELAY_US, pulse_us=PULSE_US) -> list` — `[(0,"E1"),(0,"E2"),(delay_us,"F<pulse>")]`
  - `FULL_TRAIN_LIVE = False`, `PULSE_FULL_US = 30`, `EXPOSURE_TRIGGER = 5`, `EXPOSURE_FULL = 80`
  - `class Pattern` with fields `name` (`"putt"|"short"|"full"|"throw"`), `group` (`None|"driver"|"irons"|"wedges"`), `gaps_ms` (`None|list`), `trigger: bool`, `exposure_units: int`; `key() -> tuple` (`(name, group)`; equal keys ⇒ no re-arm)
  - `pattern_for(sim: dict, live: bool = True) -> Pattern`
  - `throw_pattern() -> Pattern`
  - `teensy_lines(p: Pattern, period_ms=10.0, max_ms=0) -> list` (strings, in order)
  - `record(p: Pattern, sim: dict) -> dict` (what `trigger.json` stores)

- [ ] **Step 1: Write the failing tests**

```python
def test_sync_schedule_one_flash_both_edges(self):          # test_trigger_seq.py
    self.assertEqual(tq.seq_command(tq.sync_schedule()), "SEQ,0:E1,0:E2,900:F100")

class PatternFor(unittest.TestCase):
    def test_putt_is_sync_trigger(self):
        p = fp.pattern_for({"mode": "putt", "club": "PT"})
        self.assertEqual((p.name, p.trigger, p.exposure_units), ("putt", True, 5))
    def test_short_is_offset_trigger(self):
        self.assertEqual(fp.pattern_for({"mode": "short", "club": "SW"}).name, "short")
    def test_full_is_offset_while_live_train_is_off(self):
        self.assertEqual(fp.pattern_for({"mode": "full", "club": "DR"}, live=True).name, "short")
    def test_full_offline_is_the_train_by_club(self):
        p = fp.pattern_for({"mode": "full", "club": "I7"}, live=False)
        self.assertEqual((p.name, p.group, p.trigger, p.exposure_units), ("full", "irons", False, 80))
        self.assertTrue(all(1.0 - 1e-9 <= g <= 1.6 + 1e-9 for g in p.gaps_ms))
    def test_missing_mode_is_full(self):
        self.assertEqual(fp.pattern_for({}, live=False).name, "full")
    def test_same_group_same_key(self):
        a = fp.pattern_for({"mode": "full", "club": "W3"}, live=False)
        b = fp.pattern_for({"mode": "full", "club": "DR"}, live=False)
        self.assertEqual(a.key(), b.key())

class TeensyLines(unittest.TestCase):
    def test_putt(self):
        self.assertEqual(fp.teensy_lines(fp.pattern_for({"mode": "putt"})),
                         ["SEQ,0:E1,0:E2,900:F100", "SEQ_RUN,10000,0"])
    def test_short(self):
        self.assertEqual(fp.teensy_lines(fp.pattern_for({"mode": "short"})),
                         ["SEQ,0:E1,900:F100,1000:E2,1900:F100", "SEQ_RUN,10000,0"])
    def test_full_train_off_times_are_gap_minus_pulse(self):
        p = fp.pattern_for({"mode": "full", "club": "SW"}, live=False)
        lines = fp.teensy_lines(p, max_ms=5000)
        offs = [float(x) for x in lines[0].split(",")[1:]]
        self.assertEqual(lines[0].split(",")[0], "PULSES_FAST")
        for off, gap in zip(offs, p.gaps_ms):
            self.assertAlmostEqual(off, gap - 0.030, places=3)
        self.assertEqual(lines[1:], ["ON_BITS,1", "BAUD,33333", "MODE,FAST", "RUN,5000"])

class Record(unittest.TestCase):
    def test_putt_record_has_both_flashes_at_900(self):
        r = fp.record(fp.pattern_for({"mode": "putt"}), {"mode": "putt"})
        self.assertEqual((r["pattern"], r["cam_flash_us"], r["offset_us"]), ("putt", {"1": 900, "2": 900}, 0))
    def test_full_record_has_the_train(self):
        p = fp.pattern_for({"mode": "full", "club": "DR"}, live=False)
        r = fp.record(p, {})
        self.assertEqual((r["pattern"], r["group"], r["pulse_us"], r["exposure_units"]), ("full", "driver", 30, 80))
        self.assertEqual(r["gaps_ms"], p.gaps_ms)
```

- [ ] **Step 2: Run to verify failure** — `python -m unittest sp1_vision.tests.test_flash_patterns sp1_vision.tests.test_trigger_seq -v` → FAIL.

- [ ] **Step 3: Implement** `sync_schedule` in `trigger_seq.py` and `sp1_vision/flash_patterns.py`. `record` for trigger patterns returns the same keys as `strobe_shot.trigger_info(...)` (period, delay, pulse, exposure, `offset_us` 0 or 1000, `cam_edge_us`, `cam_flash_us`, `gain`, `shot_mode`) plus `pattern` and `group` (`None`) — built here, not by importing `strobe_shot` (Task 6 imports this module; `gain` from `calibration_capture.FIXED_GAIN`); for `full`/`throw`: `pattern`, `group`, `gaps_ms`, `pulse_us`, `exposure_units`, `gain`, `shot_mode`, `free_running: true`. `make_code` seed 0 per band (one fixed code per group). Firmware host check: add to `Hardware/teensy_strobe/host_test/test_seq_schedule.cpp` a CHECK that `"0:E1,0:E2,900:F100"` parses with 3 events; run `g++ -std=c++11 -Wall -Wextra -o /tmp/tseq Hardware/teensy_strobe/host_test/test_seq_schedule.cpp && /tmp/tseq` on the Jetson → `ALL OK`.

- [ ] **Step 4: Run to verify pass** — the unittest command → OK; host test → ALL OK.

- [ ] **Step 5: Commit** — the four files by path; "flash_patterns: pattern per shot mode, putts on the same edge, train lines and record".

---

### Task 3: Short-game rule by distance for every club

**Files:**
- Modify: `sp4_gspro/sim_protocol.py:102-108` (`mode_for`), `Software/LMSourceCode/ImageProcessing/shot_mode.cpp:103-107` (`ModeFor`)
- Test: `sp4_gspro/test_sim_protocol.py`, `Software/LMSourceCode/ImageProcessing/tests/shot_mode_test.cpp`

**Interfaces:**
- Produces: `mode_for(club, distance_yd) -> "putt"|"short"|"full"` / `ModeFor(club, distance_yd) -> Mode` with the new rule (Global Constraints).

- [ ] **Step 1: Write the failing tests** (both languages, same cases)

```python
self.assertEqual(sp.mode_for("I7", 20.0), "short")
self.assertEqual(sp.mode_for("H4", 43.9), "short")
self.assertEqual(sp.mode_for("DR", 44.0), "full")
self.assertEqual(sp.mode_for("I7", None), "full")      # non-wedge, no distance: full
self.assertEqual(sp.mode_for("SW", None), "short")     # unchanged
self.assertEqual(sp.mode_for("PT", 10.0), "putt")      # unchanged
```
and the matching `BOOST_CHECK(ModeFor("I7", 20.0) == Mode::kShort)` etc. in `shot_mode_test.cpp`; `ModeReason` texts unchanged in form.

- [ ] **Step 2: Run to verify failure** — `python -m unittest sp4_gspro.test_sim_protocol -v` (Windows is fine) → FAIL; on the Jetson `ninja -C build_jetson && meson test -C build_jetson shot_mode` → FAIL.

- [ ] **Step 3: Implement** the rule in both: putt; else distance known and `< SHORT_GAME_MAX_YD` → short; else wedge and no distance → short; else full.

- [ ] **Step 4: Run to verify pass** — both commands → OK / `1/1 shot_mode OK`.

- [ ] **Step 5: Commit** — the four files by path; "Short game by distance for every club (Python and C++)".

---

### Task 4: `LiveCameras.arm` sets the pattern

**Files:**
- Modify: `sp1_vision/live_capture.py` (`LiveCameras.open`, `arm`, `disarm`)
- Test: `sp1_vision/tests/test_live_capture.py`

**Interfaces:**
- Consumes: Task 2 (`pattern_for`, `teensy_lines`, `record`, `Pattern`).
- Produces: `LiveCameras.arm(mode_state) -> dict` (unchanged signature; the dict is `flash_patterns.record(...)`, so it now carries `pattern`); `LiveCameras.pattern` (the armed `Pattern` or `None`).

- [ ] **Step 1: Write the failing tests** (mock hardware as `OpenTurnsTriggerModeOff` does; record Teensy lines and camera calls in order)

```python
def test_putt_arms_sync_seq(self):        # lines after KEEP: the putt lines of Task 2
def test_short_arms_offset_seq(self):
def test_record_names_the_pattern(self):  # arm({"mode": "putt"})["pattern"] == "putt"
def test_full_then_putt_restores_trigger_and_exposure(self):
    # with flash_patterns.FULL_TRAIN_LIVE patched True: arm(full) -> set_trigger_mode(False),
    # exposure 80, TRIG_DISARM before RUN; disarm; arm(putt) -> TRIG_ARM, set_trigger_mode(True),
    # exposure 5, and _accept_from moved past ARM_SETTLE_S after the switch
```

- [ ] **Step 2: Run to verify failure** — `run-tests sp1_vision.tests.test_live_capture -v` → FAIL.

- [ ] **Step 3: Implement**: `arm` picks `pattern_for(mode_state)`; when its `trigger`/`exposure_units` differ from the cameras' current state, switch them (`sc.set_trigger_mode`, `set_manual_exposure`, `TRIG_ARM`/`TRIG_DISARM`) before sending `teensy_lines(p)`; `_accept_from` = now + `ARM_SETTLE_S` after the last switch; `open()` keeps setting trigger mode and 0.5 ms as today (the default state). `disarm` unchanged (STOP, KEEP 0).

- [ ] **Step 4: Run to verify pass** — same → OK; also `run-tests sp1_vision.tests.test_fixed_camera_state` → OK.

- [ ] **Step 5: Commit** — the two files; "live_capture: arm sets the pattern per shot mode".

---

### Task 5: Re-arm on a pattern change

**Files:**
- Modify: `sp1_vision/live_shots.py` (`_poll_sim`, `_sim_caught_up`)
- Test: `sp1_vision/tests/test_live_shots.py` (replace `test_mode_change_while_ready_keeps_the_strobe_and_the_ball`)

**Interfaces:**
- Consumes: Task 2 `pattern_for(...).key()`, Task 4 `arm`. `FakeCams.arm` returns `{"shot_mode": sim, "pattern": <name>}` in the tests.

- [ ] **Step 1: Write the failing tests**

```python
def test_pattern_change_while_ready_rearms_and_drops_ready(self):
    # READY in putt; sim -> mode short: cams.calls == ["disarm", "arm"], state ARMED,
    # ball reset, info["pattern"] == "short"
def test_same_pattern_keeps_the_strobe_and_the_ball(self):
    # READY in short (SW); sim -> short with club GW: cams.calls == [], state READY, ball kept
def test_caught_up_with_other_pattern_rearms(self):
    # early arm in putt (s.early True), sim ready again with mode short -> disarm, arm, ARMED
def test_mode_change_while_analysing_is_ignored(self):   # existing, must stay green
```

- [ ] **Step 2: Run to verify failure** — `run-tests sp1_vision.tests.test_live_shots -v` → FAIL (the new tests).

- [ ] **Step 3: Implement**: in `_poll_sim` (states ARMED/READY, simulator ready) compare `pattern_for(self.sim).key()` with the armed key `(self.info.get("pattern", "short"), self.info.get("group"))` — an info without `pattern` is today's offset pattern; update the test helper `service()` to build `s.info` with `flash_patterns.record(flash_patterns.pattern_for(s.sim), s.sim)` so the other tests do not re-arm on their first poll; on a difference disarm and enter ARMED so `_enter` arms on the new pattern (in ARMED already: disarm and arm directly, reset the ball); `self.mode` and `self.info` follow. Same check after `_sim_caught_up`. A shot is analysed only with the `info` of the pattern it was armed on.

- [ ] **Step 4: Run to verify pass** — same → OK; whole live suite `run-tests sp1_vision.tests.test_live_shots sp1_vision.tests.test_live_replay sp1_vision.tests.test_live_capture` → OK.

- [ ] **Step 5: Commit** — the two files; "live_shots: re-arm when the flash pattern changes".

---

### Task 6: Recording the train offline (`strobe_shot --pattern`)

**Files:**
- Modify: `sp1_vision/strobe_shot.py` (argument parsing, recording start, `trigger.json`)
- Test: `sp1_vision/tests/test_strobe_shot.py`

**Interfaces:**
- Consumes: Task 2 (`pattern_for(..., live=False)`, `throw_pattern()`, `teensy_lines`, `record`).
- Produces: `python3 -m sp1_vision.strobe_shot --pattern full --club DR --seconds S --out DIR` and `--pattern throw`; writes `trigger.json` = `record(p, sim)`; frames free-running at 8 ms; `RUN,<max_ms>` (no keepalive needed, capped).

- [ ] **Step 1: Write the failing tests**: argument parsing (`--pattern` choices `full`, `throw`; `--club` default unknown ⇒ wedges); the start sequence with mocked Teensy/cameras: trigger mode off, exposure 80, `TRIG_DISARM`, then the `teensy_lines(p, max_ms=…)`; `trigger.json` has `pattern` and `gaps_ms`; `--pattern` together with `--trigger` is refused.

- [ ] **Step 2: Run to verify failure** — `run-tests sp1_vision.tests.test_strobe_shot -v` → FAIL.

- [ ] **Step 3: Implement** in `strobe_shot.main`, reusing its ring/recording path (raw MJPEG while capturing, decode afterwards).

- [ ] **Step 4: Run to verify pass** — same → OK. Dry run on the Jetson without a ball: `python3 -m sp1_vision.strobe_shot --pattern throw --seconds 2 --out /tmp/throw_dry` → two cameras' frames, `trigger.json` with the train, the strobe stops by itself.

- [ ] **Step 5: Commit** — the two files; "strobe_shot: record the coded train free-running (--pattern full|throw)".

---

### Task 7: Fast mark reading

**Files:**
- Modify: `sp1_vision/ball_unwrap.py` (`unwrap`), `sp1_vision/ball_orientation.py` (`identify` and helpers as needed)
- Create: `sp1_vision/tests/fixtures/m1_marks/` (copies of `sp1_vision/strobe_runs/2026-12-06_m1_short_pulse/frames/p030_raw_cam{1,2}.png`, `p100_raw_cam{1,2}.png`, and `golden.json`), `sp1_vision/tests/test_orientation_speed.py`, `sp1_vision/bench_orientation.py`

**Interfaces:**
- Produces: `unwrap(gray, K, dist, centre_cam_m) -> Unwrapped` and `orient_image(...)` with unchanged signatures and results; `python3 -m sp1_vision.bench_orientation` prints ms per image for `orient_image` and, as a measure without a gate, `spin_fit`'s fit over 20 poses (the golden pose turned by a known rate at 1.5 ms steps) — the design's "time the whole spin chain".

- [ ] **Step 1: Record the golden results before any change**: on the Jetson, with today's code, run `orient_image` on the four fixture images with the ball centre `(-0.06358375, 0.10333521, 0.43795466)` m (cam1; cam2 via `rig.r @ c + rig.t_m`) and store per image: refusal reason or matched `(blob, site)` list, `R`, `rms_deg`, and the unwrapped image's SHA of `valid`. Commit fixtures + `golden.json`.

- [ ] **Step 2: Write the failing tests**

```python
def test_results_match_golden(self):        # per image: same refusal reason, or same matched sites,
                                            # rotation within 0.05 deg, rms within 0.05 deg
def test_unwrap_matches_reference(self):    # new unwrap vs a reference copy of today's unwrap kept in
                                            # the test: valid masks equal, |image diff| <= 1 grey on valid
def test_speed(self):                       # skipped off the Jetson (platform.machine() != "aarch64"):
                                            # median orient_image over 10 runs <= 60 ms per image
```

- [ ] **Step 3: Run to verify failure** — `run-tests sp1_vision.tests.test_orientation_speed -v` → `test_speed` FAIL (~400 ms), the others PASS.

- [ ] **Step 4: Implement** the speed-up, keeping the golden results: the profile (M1 results, item 5) puts 0.18 s in `cv2.projectPoints` of the full 249 × 249 grid, 0.14 s in `identify` (pose triads, `numpy.cross` in Python loops), 0.07 s in `dark_mask`. Approach left to the implementer within the tests (e.g. project only the valid disc, a coarser grid with interpolated maps, a per-camera distortion lookup built once, vectorised triads, native code in `sp1_vision/native/` as for the cone fit).

- [ ] **Step 5: Run to verify pass** — same → OK on the Jetson; the existing suites `run-tests sp1_vision.tests.test_ball_unwrap sp1_vision.tests.test_ball_orientation sp1_vision.tests.test_orientation_real sp1_vision.tests.test_spin_fit` → OK.

- [ ] **Step 6: Commit** — the files by path; "Mark reading ~Nx faster, results unchanged (golden M1 frames)" with the measured factor.

---

### Task 8 (owner at the mat): Phase 0 measurements M2–M4 and putt/chip re-acceptance

Not code; listed so the plan's order is visible. Needs Tasks 2, 4, 5, 6 deployed to the Jetson (the owner decides how, see Global Constraints).

- [ ] **M2 — beam height:** ball held at 0, 10, 20, 30, 40 cm above the mat along the flight line, `m1b`-style patch rise per height (`sp1_vision/strobe_runs/2026-12-06_m1_short_pulse/m1b_patch.py` with the positions changed). Gate: a 25–30° launch stays in the beam for ≥ 6 flashes.
- [ ] **M3 — thrown ball:** `python3 -m sp1_vision.strobe_shot --pattern throw --seconds 8 --out sp1_vision/strobe_runs/<date>_m3_throws/NN`, throws across the view onto a blanket (~10–15 m/s). Recordings for plan 2.
- [ ] **M4 — thrown marked ball:** as M3 with a marked ball.
- [ ] **Putts and chips on the new patterns:** live, then `python3 -m sp1_vision.live_replay RECDIR --fast --mode putt|short`. Acceptance (design): putts ≥ 13/17, chips ≥ 9/10 as on 2026-12-04.
- [ ] **Re-arm time** (added after the final review): READY → READY after a pattern change (putt ↔ short in the simulator with the ball lying), target ≤ 1 s (design). Hardware already checked 2026-12-06 on the branch: `live_capture --check 5 --mode putt|short` 100 fps per camera, both cameras see their flash.

---

## Carried to plans 2 and 3 (from the execution reviews, 2026-12-06)

- The `full` record has no `cam_flash_us` / `period_us`: `shot_times.flash_times_s`, `strobe_spin` and `live_replay` raise KeyError on a `--pattern` recording until plan 2's reader exists.
- With `FULL_TRAIN_LIVE` on: the first frame after a free-running → trigger switch may carry the 8 ms exposure (check with interleaved dark shots); `pattern_for` runs `make_code`'s search on every poll (cache the code per band); `live_shots` keeps `self.mode` from the simulator while `arm` may pick another pattern.
- `sim_not_ready` / `disconnected` during an unseeded candidate still disarm or close the cameras mid-tracking (same class as the fixed re-arm case).
- `fit_spin` over 20 poses takes 280–340 ms on the Jetson (next bottleneck, ~1.3 s per full swing); evenly spaced poses alias the rate, irregular gaps recover it.
- The firmware truncates each off-time to whole µs: true gaps sit up to 1 µs under `gaps_ms`.
- Distance ≤ 0 counts as "known, under 44 yd" (short) in both languages: decide whether it means "no distance".
- Code identification: tolerance ruled relative 3 % (absolute 0.03 admits no code for driver/irons/wedges); WINDOW = 4 with a missing flash only as `merge_detectable` — plan 2 tests identification on real throws and may tighten the code.
- The 316-input old-vs-new comparison of the mark-reading speed-up is not committed; commit one or add refusal cases to the golden before live spin relies on refusals.
