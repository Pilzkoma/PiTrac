# Live Shots (putts and chips into the simulator) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** While the simulator is ready, the Jetson strobes, recognises the ball at rest, detects the shot, analyses it with the part-4 method and sends it to Golfinator / Muni Golf within 2 s of impact, with measured or estimated (marked) spin.

**Architecture:** Two Python services. `sp4_gspro/sim_link.py` (from `shot_receiver.py`) holds the simulator connection: 201 parsing, the shot-mode rule ported from `shot_mode.cpp`, the ready rule, heartbeats, the state file, the Unix-socket shot inbox and the database. `sp1_vision/live_shots.py` holds cameras, Teensy and LED: a state machine (offline / idle / armed / ready / analysing) over a ring buffer of raw JPEGs, `live_detect` for ball-ready and impact (refactored out of `strobe_event` so offline and live cannot diverge), `live_analysis` (the `strobe_spin` pipeline on a short window, parallel where it pays), `shot_message` for the GSPro ball data. `live_replay` drives the same code over stored recordings for acceptance 1 and the timing.

**Tech Stack:** Python 3.8 / numpy 1.17 / OpenCV 4.5.4 on the Jetson, Python 3.14 / OpenCV 5 on Windows, unittest, `multiprocessing` (stdlib); Teensy 4.0 firmware (arduino-cli, host tests with g++); Golfinator (UE 5.8 C++, its own test runner).

**Spec:** `docs/superpowers/specs/2026-11-30-live-shots-design.md` (parents: `2026-11-29-shot-mode-design.md`, `2026-11-22-trajectory-spin-design.md`)

## Global Constraints

- Python 3.8 syntax, numpy 1.17.4, OpenCV 4.5.4; no new libraries (stdlib `multiprocessing`, `pyserial` already used).
- Cameras never on auto exposure: open only through `strobe_capture.open_cameras` (manual + `FIXED_GAIN` 50 before the stream); `test_fixed_camera_state` must stay green.
- One recording pattern for every mode: `strobe_shot.trigger_run_commands(10.0, 900, 100, max_ms, 1000)` (offset 1000 µs, flash 900 µs after each edge, 100 µs), exposure 5 units (0.5 ms), gamma `strobe_capture.MEASURE_GAMMA` (72).
- Part-4 constants stay frozen (`ball_track`, `spin_fit`, `strobe_spin` gates). The live window may grow, the acceptance tolerances may not.
- Ready rule: 201 with `BallReady: true` → ready; on a connection that never sent a `BallReady` key, every 201 → ready; `READY_AFTER_S = 8.0` after a 200 with no 201 since → ready; shot sent or disconnect → not ready.
- Shot-mode rule unchanged: `PT` → putt; `PW/GW/SW/LW` below 44 yd or without distance → short; else full; no player info → full.
- Spin sent: rolling track → 0 (`none`); flight with spin → measured (`measured`); flight without → `EST_RPM_PER_MPS = 230` × speed, axis 0, clipped at `EST_MAX_RPM = 10000` (`estimated`). `HLA = direction_deg + HLA_OFFSET_DEG` (0.0). Both `BackSpin` and `Backspin` keys sent.
- Ports: Golfinator / GSPro 921, Muni 9210 (`--port`, service env file).
- Strobe: firmware v0.5 keepalive `KEEPALIVE_MS = 2000`; run `max_ms = 0` (unlimited) only with keepalive on; duty guard ≤ 25 % unchanged.
- Latency budget: impact → shot written to the socket ≤ 2.0 s on the Jetson for every shot.
- Recordings: `~/shots/YYYY-MM-DD/HHMMSS_<mode>/` with `raw/cam1|cam2/t<sec>.jpg`, `trigger.json`, `result.json`, `timing.json`, written after sending; newest `MAX_SHOT_RECORDINGS = 2000` kept.
- UI text German, code/comments/docs English, as the repo does.
- `git add` explicit paths only - never `git commit -a` / `git stash` in the Windows checkout (373 mode-only changes, owner's edited files).
- Jetson test copy: `~/live-shots` (a clone of `~/JetsonLM`, branch pushed into it from Windows: `GIT_SSH_COMMAND="ssh -i ~/.ssh/jetsonlm_key" git push ssh://brain@192.168.178.43/home/brain/live-shots HEAD:refs/heads/live-shots` then `git -C ~/live-shots checkout -f live-shots`). Recordings in `~/recordings/`.

## Review Focus

- **The simulator drops while a shot is being analysed or sent:** the send returns no code within `TCP_TIMEOUT`, the shot is stored and marked "nicht gesendet", the live service goes to idle and waits for ready; nothing blocks, nothing is resent later. Tests in Task 3 (`test_send_without_connection_returns_none_fast`) and Task 9 (`test_failed_send_goes_idle`).
- **A 201 / mode change arrives while armed or analysing:** no re-arm and no mode switch mid-shot; the shot keeps the mode it was armed with (trigger.json records that). Test in Task 9 (`test_mode_change_while_analysing_is_ignored`).
- **The ball nudged or picked up from ball-ready:** impact fires, the analysis finds no track or rejects it, nothing is sent, the service returns to armed (the simulator is still ready). Test in Task 9 (`test_refused_result_returns_to_armed`) and Task 5 (`test_brief_cover_is_no_impact`).
- **Capture falls behind while the analysis runs:** the ring buffer never blocks the capture threads; dropped frames reach `shot_times.period_grid` as gaps, not shifted times. Test in Task 8 (`test_window_copy_does_not_block_append`).
- **The live service dies while armed:** the Teensy stops the strobe within `KEEPALIVE_MS`; a restart reopens the cameras manual. Tests in Task 1 (`expired_after_window`) and the kill check in Task 8.

---

### Task 1: Firmware v0.5 - host keepalive

**Files:**
- Create: `Hardware/teensy_strobe/keepalive.h`
- Create: `Hardware/teensy_strobe/host_test/test_keepalive.cpp`
- Modify: `Hardware/teensy_strobe/teensy_strobe.ino` (commands, `loop()`, the three run starters, BOOT line, header comment)
- Modify: `sp1_vision/strobe_capture.py` (`Teensy.feed`, a lock round `cmd`)
- Test: `sp1_vision/tests/test_strobe_shot.py` (max_ms 0 accepted by `trigger_run_commands`)

**Interfaces:**
- Produces (firmware): `KEEP,<window_ms>` → `OK` (0 = off, refused above 60000 with `ERR keepalive window`); `K` → feeds, **no reply**; `RUN` / `TRIG_RUN` / `SEQ_RUN` accept `max_ms = 0` = until `STOP` or keepalive lapse, refused with `ERR max_ms 0 needs KEEP` when keepalive is off; a lapse stops the run exactly as `STOP` does (no unsolicited serial output); `STATUS` appends `,KEEP=<window>,KSTOPS=<n>`.
- Produces (header, pure, wrap-safe on `millis()`): `struct Keepalive { uint32_t window_ms; uint32_t last_ms; };` `void keepalive_set(Keepalive&, uint32_t window_ms, uint32_t now_ms)`, `void keepalive_feed(Keepalive&, uint32_t now_ms)`, `bool keepalive_expired(const Keepalive&, uint32_t now_ms)` (false when off), `bool run_max_allowed(uint32_t max_ms, const Keepalive&, uint32_t cap_ms)`.
- Produces (Python): `Teensy.feed()` writes `K\n` under the same `threading.Lock` as `cmd`.

- [ ] **Step 1: Write the failing host test** `test_keepalive.cpp` with cases `off_never_expires`, `expired_after_window` (set 2000 at t=0, not expired at 1999, expired at 2001), `feed_restarts_window`, `wraps_at_2_pow_32` (set at 0xFFFFFF00, feed, expired 2000 ms later across the wrap), `max_ms_zero_needs_keepalive` (`run_max_allowed(0, off, 600000)` false, with window true; `600001` false; `60000` true).
- [ ] **Step 2: Run** `g++ -std=c++11 -Wall -Wextra -o /tmp/tkeep Hardware/teensy_strobe/host_test/test_keepalive.cpp && /tmp/tkeep` - expect a compile error (no header).
- [ ] **Step 3: Implement** `keepalive.h`; wire it into the `.ino` (commands above, check in `loop()` while `State::RUNNING`, `run_max_allowed` in `startRun` / `startTrigRun` / `startSeqRun`), BOOT line `v0.5 (camera trigger, TRIG_RUN, SEQ, KEEP)`. Python: `Teensy.feed`, lock.
- [ ] **Step 4: Run** the host test and `test_seq_schedule` (both PASS); compile the sketch with the bundled arduino-cli (`--fqbn teensy:avr:teensy40`, path in CLAUDE.md); `python -m unittest sp1_vision.tests.test_strobe_shot` PASS.
- [ ] **Step 5: Flash and check on the Jetson** (`Hardware/teensy_strobe/flash_teensy.sh`): BOOT says v0.5; `KEEP,1000`, `TRIG_ARM`, a SEQ line, `SEQ_RUN,10000,0` → OK; no `K` for 1.5 s → `STATUS` shows `STATE=READY` (or `ARMED`) and `KSTOPS=1`; `SEQ_RUN,10000,0` with keepalive off → `ERR max_ms 0 needs KEEP`.
- [ ] **Step 6: Commit** `teensy_strobe v0.5: host keepalive; runs without a cap only while the host feeds`.

### Task 2: Simulator protocol in Python (the rule, the ready rule, the state file)

**Files:**
- Create: `sp4_gspro/sim_protocol.py`
- Create: `sp4_gspro/test_sim_protocol.py`
- Modify: `sp1_vision/shot_mode.py` (keys `surface`, `ready`; writer-gone text no longer names pitrac_lm), `sp1_vision/tests/test_shot_mode.py`

**Interfaces:**
- Produces:
  - `SHORT_GAME_MAX_YD = 44.0`, `READY_AFTER_S = 8.0`, `RAW_LOG_CAP_BYTES = 1 << 20`.
  - `split_objects(text) -> (list_of_str, rest_str)`: complete top-level `{...}` objects in order (strings/escapes respected, as `shot_mode.cpp`'s `SplitObjects`) and the incomplete tail to keep buffering.
  - `PlayerInfo = namedtuple("PlayerInfo", "handed club distance_yd surface ball_ready")`; `ball_ready` True / False / None (key absent).
  - `parse_object(obj_text) -> dict | None`: `{"code": 201, "info": PlayerInfo}`, `{"code": 200}`, `{"code": n, "message": str}`; None for non-JSON or no numeric Code. Distance: number or numeric string ≥ 0 and finite, else None (as `Distance` in the C++).
  - `mode_for(club, distance_yd) -> "putt" | "short" | "full"`; `mode_reason(club, distance_yd) -> str` with the C++ texts (`"no club -> full"`, `"SW, no distance -> short"`, `"SW at 31.5 yd -> short"`).
  - `class ReadyRule` with `on_connect(now)`, `on_201(info, now)`, `on_200(now)`, `on_shot_sent(now)`, `on_disconnect()`, `ready(now) -> bool` (the Global Constraints rule; the "never sent a BallReady key" memory is per connection and reset by `on_connect`).
  - `write_state(path, connected, info, ready, received_at_iso, pid) -> bool`: atomic (tmp + rename), keys `connected, handed, club, distance_yd, surface, mode, mode_reason, ready, received_at, pid`; disconnected → mode `full`, reason `"simulator disconnected -> full"`, ready false.
  - `append_raw_log(path, received, at_iso, cap_bytes=RAW_LOG_CAP_BYTES)`: one line `<at_iso> <received with newlines as spaces>`, rotates to `<path>.1` past the cap, never raises.
  - `shot_mode.read_shot_mode()` returns `surface` and `ready` (False whenever the result is not `source == "simulator"`).

- [ ] **Step 1: Write the failing tests** in `test_sim_protocol.py`, ported one to one from `Software/LMSourceCode/ImageProcessing/tests/shot_mode_test.cpp` (`test_rule_table`, `test_club_case_and_unknown`, `test_reason_text`, `test_parse_201`, `test_glued_objects`, `test_glued_two_201_the_last_wins` - here: both events returned in order, the caller keeps the last; `test_bad_distance`, `test_state_file`, `test_unwritable_state_path`, `test_raw_log_cap`), plus: `test_split_keeps_the_tail` (`'{"Code":200}{"Code":2'` → one object, rest `'{"Code":2'`); `test_muni_201` (the literal `{"Code":201,"Message":"Muni Golf Player Information","Player":{"Handed":"RH","Club":"PW","Surface":"Fairway","DistanceToTarget":31}}` → club PW, distance 31.0, surface Fairway, ball_ready None, mode short); `test_ready_on_every_201_without_the_key`; `test_ready_only_on_ball_ready_once_the_key_was_seen` (201 BallReady true → ready; shot sent → not; 201 without key → still not); `test_ready_after_200_fallback` (200 at t=0, no 201: not ready at 7.9, ready at 8.1; a 201 in between decides instead); `test_disconnect_clears_ready_and_the_key_memory`. In `test_shot_mode.py`: `test_ready_and_surface_are_read`, `test_not_ready_when_disconnected`.
- [ ] **Step 2: Run** `cd sp4_gspro && python -m unittest test_sim_protocol` - expect ImportError; `python -m unittest sp1_vision.tests.test_shot_mode` - the two new tests fail.
- [ ] **Step 3: Implement** `sim_protocol.py` and the `shot_mode.py` additions.
- [ ] **Step 4: Run** both - PASS.
- [ ] **Step 5: Commit** `sim_protocol: the 201 rule, the ready rule and the state file in Python`.

### Task 3: sim_link - the simulator connection service

**Files:**
- Move: `sp4_gspro/shot_receiver.py` → `sp4_gspro/sim_link.py` (`git mv`, then rework)
- Create: `sp4_gspro/test_sim_link.py`
- Modify: `sp4_gspro/shot_db.py` (column `spin_source TEXT`, added by `ALTER TABLE` on open when missing, `SCHEMA_VERSION` +1; `log_shot(..., spin_source=None)`), `sp4_gspro/jetson-lm-receiver.service` (ExecStart `sim_link.py`, `EnvironmentFile=-/home/brain/.jetsonlm/sim.env` with `SIM_IP` default 192.168.178.20, `SIM_PORT` default 921), `sp4_gspro/setup_services.sh` (writes a default `sim.env` if absent)

**Interfaces:**
- Consumes: Task 2.
- Produces:
  - `class SimLink(ip, port, state_path="/tmp/jetson_lm_shot_mode.json", raw_log=<~/.jetsonlm/player_info.log>, now=time.monotonic)` (the path `shot_mode.DEFAULT_PATH` reads; `sp4_gspro` imports its siblings locally, as `shot_receiver` did): `start()` (a thread: connect, retry every `RECONNECT_S = 2.0`; reader feeding `split_objects` → `parse_object` → `ReadyRule` + state file + raw log for 201s; heartbeat every `HEARTBEAT_S = 5.0` with `LaunchMonitorIsReady: true`, `LaunchMonitorBallDetected: <flag>`, `IsHeartBeat: true`; a 1 s tick rewrites the state file when `ready(now)` changes), `stop()`, `set_ball_detected(bool)` (sends a heartbeat at once on change), `send_shot(ball_data, club) -> int | None` (writes the payload, waits for the next 200 / other Code from the reader up to `TCP_TIMEOUT = 5.0`, calls `on_shot_sent`; returns None at once when not connected).
  - Shot payload as today's `GSProConnection.send_shot`, plus `BallData["Backspin"] = BallData["BackSpin"]`.
  - `handle_message(link, db, session_id, counter, msg) -> dict` (the socket handler's core, testable without a socket): `{"type": "shot", "club", "ball", "spin_source", "recording"}` or untyped (legacy pitrac_lm) → forwards, logs (carry via `compute_flight`, `spin_source`, `notes` = recording path), replies `{"status": "ok", "shot_id", "shot_number", "gspro_code"}`; `{"type": "ball_detected", "value": bool}` → `{"status": "ok"}`; anything else → `{"status": "error", "message"}`.
  - CLI: `--ip --port (default 921) --socket --player --db --no-forward`.

- [ ] **Step 1: Write the failing tests** with a fake simulator (`socketserver` on 127.0.0.1, ephemeral port; runs on Windows): `test_connects_and_heartbeats` (a heartbeat with `IsHeartBeat: true` arrives within 6 s); `test_muni_201_makes_ready` (server sends the Muni 201 → state file `ready: true`, `mode: short`, `surface: Fairway`, raw log has the line); `test_shot_round_trip` (server answers 200 → `send_shot` returns 200; the payload has `BackSpin` and `Backspin`; state `ready: false` after); `test_ball_detected_goes_out_at_once`; `test_send_without_connection_returns_none_fast` (no server: returns None in < 0.5 s); `test_disconnect_marks_state` (server closes → `connected: false`, `ready: false`, `mode: full`); `test_handle_message_logs_spin_source` (temp DB: row has `spin_source = "estimated"`); `test_legacy_untyped_message_is_a_shot`; `test_old_database_gets_the_column` (DB created with the old schema string, reopened: column present, old rows kept).
- [ ] **Step 2: Run** `cd sp4_gspro && python -m unittest test_sim_link` - FAIL.
- [ ] **Step 3: Implement.** The Unix-socket server keeps today's loop shape, calling `handle_message`; the GSPro connection class is replaced by `SimLink`.
- [ ] **Step 4: Run** `test_sim_link`, `test_sim_protocol`, `test_dashboard_api` (Jetson: needs Flask) - PASS.
- [ ] **Step 5: Commit** `sim_link: a persistent simulator connection, ready rule, ball-detected heartbeat, spin_source in the database`.

### Task 4: shot_message - from an analysis result to GSPro ball data

**Files:**
- Create: `sp1_vision/shot_message.py`
- Test: `sp1_vision/tests/test_shot_message.py`

**Interfaces:**
- Consumes: `strobe_spin.analyse_shot`'s result dict (`status`, `track.model`, `launch` with `speed_mps`, `launch_deg`, `direction_deg`, `components` with `total_rpm`, `backspin_rpm`, `sidespin_rpm`, `axis_tilt_deg`).
- Produces: `MPS_TO_MPH = 2.2369363`, `EST_RPM_PER_MPS = 230.0`, `EST_MAX_RPM = 10000.0`, `HLA_OFFSET_DEG = 0.0`; `sendable(res) -> (bool, reason_str)` (True for status `spin`, `no spin: ...`, `rolling: ...`; False for `rejected: ...`, `no track: ...`, missing); `ball_data(res) -> (dict, spin_source)` with keys `Speed` (mph), `VLA`, `HLA`, `TotalSpin`, `SpinAxis`, `BackSpin`, `SideSpin`, values rounded to 2 decimals; `shot_request(res, club, recording=None) -> dict` = `{"type": "shot", "club", "ball", "spin_source", "recording"}`.

- [ ] **Step 1: Write the failing tests** - `test_measured_chip` (launch 4.63 m/s, 33°, +1.2°; components total 1188, back 1180, side −137, tilt −6.6 → Speed 10.36, VLA 33.0, HLA 1.2, TotalSpin 1188, BackSpin 1180, SideSpin −137, SpinAxis −6.6, source `measured`); `test_estimated_when_no_spin` (status `no spin: no pair pins the rate`, flight, 4.63 m/s → BackSpin = TotalSpin = 1064.9, SpinAxis 0, SideSpin 0, `estimated`); `test_estimate_is_clipped` (50 m/s → 10000); `test_rolling_sends_no_spin` (model rolling → all spin 0, `none`); `test_rejected_is_not_sendable` and `test_no_track_is_not_sendable`; `test_hla_offset_is_added` (patch `HLA_OFFSET_DEG = -0.8`).
- [ ] **Step 2: Run** `python -m unittest sp1_vision.tests.test_shot_message` - ImportError.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** - PASS.
- [ ] **Step 5: Commit** `shot_message: measured, estimated or no spin into GSPro ball data`.

### Task 5: live_detect - ball ready and impact, shared with strobe_event

**Files:**
- Create: `sp1_vision/live_detect.py`
- Modify: `sp1_vision/strobe_event.py` (`find_rest_balls` and `find_impacts` built on the new pieces; results unchanged)
- Test: `sp1_vision/tests/test_live_detect.py`; `sp1_vision/tests/test_strobe_event.py` must stay green unchanged

**Interfaces:**
- Produces:
  - `strobe_event.rest_sample(rig, buf1, buf2) -> (objects, ambiguous)` - the body of one `find_rest_balls` iteration (brighten, `find_ball_pair`, ambiguous → `find_ball_objects`).
  - `live_detect.RestWatch(still_samples=strobe_event.REST_STILL_SAMPLES)`: `add(t, objects, ambiguous) -> BallPair | None` - the rest ball once the newest `still_samples` samples (after `strobe_event.resolve_rest`) hold one object at the same spot (`strobe_event._same_spot`); `reset()`.
  - `live_detect.ImpactWatch(ball, first_buf)` - raises `ValueError("rest ball too dim")` when `ball_view`'s base ≤ 10 (find_impacts' skip); `feed(t, buf) -> float | None` - the impact time (`gone_since`) once the spot has been gone for `GONE_HOLD_S`, else None; the exact `find_impacts` test (`GONE_FRACTION`, `LOOK_GONE`). `find_impacts` loops over `ImpactWatch`.

- [ ] **Step 1: Write the failing tests** - synthetic frames (dark field, a bright disc r = 44 px drawn with `cv2.circle`, encoded with `cv2.imencode('.jpg')`): `test_disc_leaving_is_an_impact` (disc gone from t = 1.00 for 0.3 s at 100 fps → impact 1.00 ± 0.01); `test_brief_cover_is_no_impact` (gone for 0.10 s, then back → None); `test_dim_ball_is_refused`; `test_rest_watch_needs_still_samples` (two samples at one spot → None, third → the ball; a sample 3 radii away resets the run); `test_rest_watch_resolves_ambiguous_like_resolve_rest`.
- [ ] **Step 2: Run** `python -m unittest sp1_vision.tests.test_live_detect` - ImportError.
- [ ] **Step 3: Implement** and refactor `strobe_event` onto it.
- [ ] **Step 4: Run** `test_live_detect`, `test_strobe_event`, `test_strobe_spin` - PASS. On the Jetson: `python3 -m sp1_vision.strobe_event ~/recordings/2026-11-29_chips` prints the same 26 impacts as before the refactor (list in `/tmp` before/after, `diff` empty).
- [ ] **Step 5: Commit** `live_detect: rest watch and impact watch, strobe_event built on them`.

### Task 6: live_analysis and live_replay - the short window, acceptance 1, the baseline timing

**Files:**
- Create: `sp1_vision/live_analysis.py`, `sp1_vision/live_replay.py`
- Modify: `sp1_vision/strobe_spin.py` (`shot_window(got, info, t_imp, flight_s=strobe_event.FLIGHT_S)`)
- Test: `sp1_vision/tests/test_live_analysis.py`
- Create: `sp1_vision/strobe_runs/2026-11-30_live_replay/results.txt` (date of the run)

**Interfaces:**
- Consumes: Tasks 4-5; `strobe_spin.shot_window`, `analyse_shot`, `result_json`; `rest_ball.rest_position`.
- Produces:
  - `LIVE_FLIGHT_S = {"putt": 0.40, "short": 0.25, "full": 0.25}`.
  - `analyse_window(rig, mmap, floor, info, got, t_imp, rest_xyz, rest_refined, mode, pool=None) -> res`: `strobe_spin.analyse_shot` on `shot_window(..., flight_s=LIVE_FLIGHT_S[mode])`, `max_rpm=None`; adds `res["timing"] = {stage: s}` for `window`, `analyse` (later tasks split it finer), `res["grid_base_s"]`, `res["t_impact_recording_s"]`.
  - `live_replay.replay(rec_dir, mode=None) -> list of dict` and CLI `python3 -m sp1_vision.live_replay RECDIR [--mode putt|short|full] [--compare]`: walks the recording as the live service will - `RestWatch` every `strobe_event.REST_STEP_S`, an `ImpactWatch` from the stable rest ball on every cam1 frame, at the impact `rest_ball.rest_position` (counted as pre-impact work), `analyse_window`, then resumes after the window; mode from `trigger.json`'s `shot_mode` unless `--mode`. Per shot it prints t_imp, status, speed, launch, direction, spin and its source (`shot_message.ball_data`), and the latency = `LIVE_FLIGHT_S[mode]` + 0.02 s (frame arrival) + compute. `--compare` runs `strobe_spin`'s offline analysis of the same impact (`analyse_recorded_shot` on the full 0.6 s window, from `spin_shotK.json` when present with `t_impact_recording_s` within 0.05 s) and prints the differences with PASS/FAIL per the acceptance-1 limits: same verdict (sendable or not), speed 1 %, launch angle and direction 0.5°, spin 3 % where both measure one.

- [ ] **Step 1: Write the failing test** - `test_short_window_matches_the_full_window` (reuse `test_strobe_spin`'s rendered offset chip setup: 4.5 m/s, 30°, 2500 rpm; `analyse_window` with mode `short` vs `analyse_shot` on the full window: speed within 1 %, angle and direction within 0.5°, backspin within 3 %); `test_putt_window_is_longer` (`shot_window` with `LIVE_FLIGHT_S["putt"]` keeps frames up to t_imp + 0.40 and none after).
- [ ] **Step 2: Run** `python -m unittest sp1_vision.tests.test_live_analysis` - ImportError.
- [ ] **Step 3: Implement** `live_analysis`, the `shot_window` parameter, `live_replay`.
- [ ] **Step 4: Run** the tests and `test_strobe_spin` - PASS.
- [ ] **Step 5: Acceptance 1 on the Jetson** (`~/live-shots`): `python3 -m sp1_vision.live_replay ~/recordings/2026-11-29_chips --compare`, the same on `2026-11-29_putts_fast` and `2026-11-27c_putts`. Write every shot's line and the per-stage timing to `results.txt`. A FAIL from the window: lengthen that mode's `LIVE_FLIGHT_S` in 0.05 s steps and rerun; tolerance never changes. If a mode needs more than 0.6 s, stop and report.
- [ ] **Step 6: Commit** `live_analysis + live_replay: the short window, acceptance 1, baseline timing`.

### Task 7: Speed - compute after the window ≤ 1.5 s

**Files:**
- Modify: `sp1_vision/live_analysis.py`, `sp1_vision/ball_track.py` (`_consensus`), `sp1_vision/strobe_spin.py` (hooks for a worker pool in `observations`, `_cone_rays`, `_orient`), `sp1_vision/strobe_event.py` (`PositiveReference` per camera in a worker)
- Test: `sp1_vision/tests/test_ball_track.py`, `sp1_vision/tests/test_live_analysis.py`
- Modify: `sp1_vision/strobe_runs/2026-11-30_live_replay/results.txt`

**Interfaces:**
- Produces: `live_analysis.make_pool(workers=LIVE_WORKERS)` (`LIVE_WORKERS = 4`; `multiprocessing.get_context("fork")` on Linux, initializer loads rig, mark map, floor once per worker; on Windows a pool of 1 / serial path so tests run); `analyse_window(..., pool=pool)` uses it; `res["timing"]` gains `reference`, `positives`, `associate`, `cones`, `orient`, `spin`.
- Budget: compute (everything after the window closes) ≤ 1.5 s for every shot of acceptance 1 on the Jetson.

- [ ] **Step 1: Write the failing tests** - `test_consensus_vectorised_is_identical` (`ball_track.associate` on the existing synthetic association fixtures of `test_ball_track`: kept obs, model and params identical with the new `_consensus` and with the old one kept as `_consensus_reference` for this test); `test_pool_and_serial_agree` (rendered chip: `analyse_window` with `pool=make_pool(2)` vs `pool=None` - identical result JSON except `timing`).
- [ ] **Step 2: Run** - FAIL.
- [ ] **Step 3: Implement, measuring after each lever** with `live_replay --compare` on `2026-11-29_chips` (acceptance 1 must stay PASS after every lever): (1) `_consensus` vectorised over all hypotheses at once (numpy broadcasting instead of the per-pair Python loop; same RNG draws); (2) the two `PositiveReference`s built in parallel; (3) positives + candidates per frame in the pool; (4) cone fits per image in the pool; (5) `orient_image` per image in the pool. Stop when the budget is met; record each lever's gain in `results.txt`.
- [ ] **Step 4: Run** all `sp1_vision` tests (Windows and Jetson) - PASS; replay on all three recordings: acceptance 1 PASS, max compute ≤ 1.5 s. If the five levers do not reach it, stop and report the per-stage table (project 3 - C++ hot spots - then comes first; not decided here).
- [ ] **Step 5: Commit** `live analysis within the latency budget: vectorised consensus, worker pool`.

### Task 8: live_capture - ring buffer, cameras, strobe

**Files:**
- Create: `sp1_vision/live_capture.py`
- Test: `sp1_vision/tests/test_live_capture.py`

**Interfaces:**
- Consumes: `strobe_capture.open_cameras`, `set_trigger_mode`, `set_gamma`, `Teensy` (+ Task 1 `feed`), `release_dashboard`; `calibration_capture.set_manual_exposure`; `strobe_shot.trigger_run_commands`, `trigger_info`.
- Produces:
  - `RING_S = 3.0`; `class RingBuffer(seconds=RING_S)`: `append(cam, t, buf)`, `window(cam, t0, t1) -> list of (t, buf)` (a copy; holds the lock only to slice), `newest(cam) -> float | None`, `wait_until(t, timeout) -> bool` (both cameras have a frame at or after t), `as_got(t0, t1) -> {1: [...], 2: [...]}` (the `strobe_shot.load_raw` shape).
  - `class LiveCameras(ring)`: `open()` (release the dashboard, `open_cameras`, gamma 72, exposure 5, trigger mode on, one reader thread per camera appending `(time.monotonic(), buf.copy())`); `arm(mode_state) -> info` (`TRIG_ARM`, `KEEP,2000`, the pattern with `max_ms = 0`, starts the feeder thread `K` every 0.5 s; returns `trigger_info(10.0, 900, 100, 5, 1000, mode_state)`; frames arriving before arm time + `ARM_SETTLE_S = 0.05` are dropped); `disarm()` (`STOP`, `KEEP,0`, feeder stopped); `close()` (disarm, trigger mode off so blocked reads return, gamma back to 100, release - manual stays).
  - CLI checks (Jetson): `python3 -m sp1_vision.live_capture --check 5` (arms 5 s: frames per camera ≈ 500, max arrival gap, Teensy `STATUS`), `--kill-test` (arms, stops feeding, reports the strobe stopped within 2 s).

- [ ] **Step 1: Write the failing tests** - `test_ring_drops_old_frames` (append 4 s at 100 fps: oldest kept ≥ newest − 3.0); `test_window_is_a_copy` (append after `window()` does not change the returned list); `test_window_copy_does_not_block_append` (a thread appending 1000 frames while another calls `window` in a loop: all appends land, no exception, no append waits > 50 ms); `test_wait_until` (returns True when both cameras pass t, False on timeout); `test_as_got_shape` (feeds `strobe_spin.shot_window` without error).
- [ ] **Step 2: Run** `python -m unittest sp1_vision.tests.test_live_capture` - ImportError.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** the tests (Windows) - PASS; `test_fixed_camera_state` PASS; on the Jetson `--check 5` (both cameras ≈ 500 frames, no gap > 25 ms) and `--kill-test` (stopped ≤ 2 s) - record the output in the task's commit message.
- [ ] **Step 5: Commit** `live_capture: ring buffer, cameras in trigger mode, strobe with keepalive`.

### Task 9: live_shots - the service

**Files:**
- Create: `sp1_vision/live_shots.py`, `sp4_gspro/jetson-lm-live.service`
- Modify: `sp4_gspro/setup_services.sh` (installs and enables the live unit, `After=jetson-lm-receiver.service`)
- Test: `sp1_vision/tests/test_live_shots.py`

**Interfaces:**
- Consumes: Tasks 2-8; `shot_mode.read_shot_mode` (`connected`, `ready`, `mode`, `club`); `strobe_shot.status_led`, `save_raw`; `strobe_spin.result_json`; `rest_ball.refine_rest`, `frames_before`.
- Produces:
  - States `OFFLINE, IDLE, ARMED, READY, ANALYSING`; `transition(state, event) -> state` (pure). Events: `connected`, `disconnected`, `sim_ready`, `sim_not_ready`, `rest_stable`, `rest_lost`, `impact`, `sent`, `send_failed`, `refused`. Table: OFFLINE+connected→IDLE; any+disconnected→OFFLINE; IDLE+sim_ready→ARMED; ARMED/READY+sim_not_ready→IDLE; ARMED+rest_stable→READY; READY+rest_lost→ARMED; READY+impact→ANALYSING; ANALYSING+sent→IDLE; ANALYSING+send_failed→IDLE; ANALYSING+refused→ARMED; ANALYSING ignores sim_ready / sim_not_ready / rest_* ; every other pair keeps the state.
  - Side effects per state (the loop, not `transition`): cameras open from IDLE, released in OFFLINE; strobe armed in ARMED/READY with the mode read on entering ARMED (a mode change re-arms only in ARMED/READY); LED `on` / `slow` (READY) / `fast` (ANALYSING); `ball_detected` true only in READY. `RestWatch` sampled every `REST_SAMPLE_S = 0.5` in a worker; on `rest_stable` `refine_rest` on frames of the last second in a worker (a shot before it finishes uses the Hough rest, `rest_refined False`); `ImpactWatch` on every cam1 frame in READY; at an impact `wait_until(t_imp + LIVE_FLIGHT_S[mode] + 0.02)`, `disarm()`, `analyse_window`, `shot_message`, send over the socket, then the recording.
  - `send_request(socket_path, msg, timeout_s=8.0) -> dict | None` - one newline-JSON request to `sim_link`'s socket, its reply, or None (no link, timeout); used for the shot and for `ball_detected`.
  - `write_recording(root, when, mode, got, info, res, timing) -> path` (layout in Global Constraints; `got` = ring window from t_imp − 1.0 to the window's end) and `prune_recordings(root, keep=MAX_SHOT_RECORDINGS)`.
  - Live state file `/tmp/jetson_lm_live.json`: `{"state", "pid", "mode", "cameras_held", "last_shot": {"at", "status", "speed_mph", "spin_source", "latency_s", "sent"}}`, atomic write.
  - CLI `python3 -m sp1_vision.live_shots [--socket PATH] [--shots-root DIR]`.

- [ ] **Step 1: Write the failing tests** - `test_transition_table` (every row above); `test_refused_result_returns_to_armed`; `test_failed_send_goes_idle`; `test_mode_change_while_analysing_is_ignored` (sim_ready / mode events in ANALYSING keep ANALYSING); `test_recording_round_trip` (`write_recording` into a temp dir, then `strobe_shot.load_raw` and `shot_times.load_trigger_info` read it back; `result.json` parses); `test_prune_keeps_newest` (5 folders, keep 3 → the 3 newest by name remain); `test_live_state_file_is_atomic` (written via tmp + rename; readable JSON).
- [ ] **Step 2: Run** `python -m unittest sp1_vision.tests.test_live_shots` - ImportError.
- [ ] **Step 3: Implement** `live_shots.py` and the unit file (`User=brain`, `WorkingDirectory=/home/brain/JetsonLM`, `ExecStart=/usr/bin/python3 -m sp1_vision.live_shots`, `Restart=always`, `RestartSec=3`).
- [ ] **Step 4: Run** all `sp1_vision` tests - PASS. On the Jetson from `~/live-shots`, with `sim_link` running against Golfinator: a dry run - ball down → LED slow; ball removed by hand → LED steady, nothing sent; one putt → it arrives (smoke test, not acceptance).
- [ ] **Step 5: Commit** `live_shots: the live service - arm on ready, ball ready, impact, analyse, send, record`.

### Task 10: Dashboard - live state, estimated spin, cameras held

**Files:**
- Modify: `sp4_gspro/dashboard.py`, `sp4_gspro/dashboard_stats.py` (spin_source in shot rows), `sp4_gspro/calibration_page.py`, `sp4_gspro/setup_page.py`
- Test: `sp4_gspro/test_dashboard_api.py`, `sp4_gspro/test_setup_page.py`

**Interfaces:**
- Consumes: Task 3 (`spin_source` column), Task 9 (live state file).
- Produces: `GET /api/live` → the live state file, or `{"state": "offline"}` when missing or its pid is gone; a pill on the stats page: `aus` / `wartet auf Simulator` / `scharf – Ball hinlegen` / `Ball erkannt` / `misst …`, plus the last shot's latency; shot rows carry `spin_source`, an estimated spin shows `≈` before the number with the tooltip `geschätzt`; setup and calibration capture routes answer 409 `{"error": "Kameras belegt – Live-Betrieb läuft"}` while the live state says `cameras_held` and its pid lives.

- [ ] **Step 1: Write the failing tests** - `test_live_offline_without_file`, `test_live_state_from_file`, `test_live_dead_pid_is_offline`, `test_estimated_spin_is_marked` (row with `spin_source = "estimated"` → JSON field and the `≈` in the rendered page), `test_setup_refuses_while_live_holds_cameras` (409 and the German message).
- [ ] **Step 2: Run** (Jetson, Flask) `cd sp4_gspro && python3 -m unittest test_dashboard_api test_setup_page` - FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** - PASS.
- [ ] **Step 5: Commit** `dashboard: live state, estimated spins marked, cameras held during play`.

### Task 11: Golfinator - BallReady and the putt speed floor

**Files (repo `E:\UnrealProjects\Golfinator`, branch `live-ready` from `main`):**
- Modify: `Source/Golfinator/Public/Receiver/OpenConnect.h` / `Private/Receiver/OpenConnect.cpp` (`PlayerInfoJson(bool bLeftHanded, const FString& Club, TOptional<double> DistanceYd, bool bBallReady = false)` appends `,"BallReady":true` when set; `MinSpeedMph = 0.5`, the validation text "außerhalb 0,5–250")
- Modify: `Source/Golfinator/Public/Receiver/ShotReceiverSubsystem.h` / `.cpp` (`SetPlayerInfo(..., bool bBallReady = false)` - a BallReady 201 is always sent, never deduplicated against the previous one)
- Modify: `Source/Golfinator/Private/Game/GolfinatorPlayerController.cpp` (`SendPlayerInfo(bool bBallReady = false)`; called with true at the transition where the next shot can be taken - after the previous ball has come to rest and the new lie is set up, and after a zone load / re-address; find that state transition in the controller's shot flow)
- Test: `Source/Golfinator/Private/Tests/OpenConnectTests.cpp`, `ReceiverServerTests.cpp`; `Tools\jetsonlm\test_openconnect.py` if it checks the 201 text

- [ ] **Step 1: Write the failing tests** - `PlayerInfoJson` with `bBallReady` true contains `"BallReady":true`, without it the 201 is byte-identical to today's; a 0.6 mph shot validates, 0.4 mph is refused with the new text; a flow test: after a shot comes to rest, the receiver's last sent 201 carries `BallReady` (the existing flow tests show how a shot is played headless).
- [ ] **Step 2: Run** `Tools\run-ue-tests.ps1 -Filter Golfinator.OpenConnect` (editor closed) - FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** the OpenConnect, receiver and flow filters, and `Tools\jetsonlm` Python tests - PASS.
- [ ] **Step 5: Commit** in the Golfinator repo `Open Connect 201: BallReady when the next shot is set up (JetsonLM live shots); 0.5 mph floor`.

### Task 12: Live acceptance and the record

**Files:**
- Create: `sp1_vision/strobe_runs/2026-1x-xx_live/results.txt` (date of the session)
- Modify: `sp1_vision/strobe_runs/README.md`, `CLAUDE.md` (Current task: the live chain, how to run, what is open: projects 2 and 3), `docs/superpowers/specs/2026-11-30-live-shots-design.md` (findings that changed a call, e.g. Muni's club codes)

- [ ] **Step 1: Deploy** the branch to the Jetson's `~/JetsonLM` (side-branch push, fast-forward as in the SSH memory; tell the owner the dashboard and services now run the branch; rollback is `git checkout main` + restart), run `setup_services.sh`, restart `jetson-lm-receiver`, `jetson-lm-live`, `jetson-lm-dashboard`.
- [ ] **Step 2: Acceptance 5** - `systemctl kill jetson-lm-live` while armed: strobe stops ≤ 2 s (Teensy `STATUS`), restart rearms with the cameras on manual (`v4l2-ctl -C exposure_auto` = 1 on both).
- [ ] **Step 3: Acceptance 3** - 5 minutes armed with the owner putting the ball down, nudging it, picking it up, waggling, walking past: zero shots in the database / simulator.
- [ ] **Step 4: Acceptance 4** - Golfinator: 10 putts, 10 chips; all arrive, LED and "Ball erkannt" follow the ball, estimated spins marked, a recording per shot; latency per shot from `timing.json` ≤ 2.0 s.
- [ ] **Step 5: Acceptance 4b** - Muni Golf (`SIM_PORT=9210` in `~/.jetsonlm/sim.env`, restart the link): 5 putts, 5 chips arrive; arming follows Muni's 201s; `player_info.log` shows Muni's club codes - any code the rule does not know goes into results.txt and to the owner, not into the rule by guess.
- [ ] **Step 6:** results.txt (per shot: mode, status, sent, speed, launch, direction, spin and source, latency; the phantom session; Muni's codes), README and CLAUDE.md updated; commit `live shots: acceptance with Golfinator and Muni Golf`.
