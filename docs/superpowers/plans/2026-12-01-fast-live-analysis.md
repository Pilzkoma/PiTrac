# Fast Live Analysis Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A live shot is sent ≤ 0.5 s (chips, target) and ≤ 2.0 s (every shot) after the impact, with the reference analysis's verdicts and values, by tracking the ball in both cameras through small crops while it flies.

**Architecture:** `sp1_vision/fast_track.py` holds the crop difference image (`CropReference`, `crop_candidates`) and the stereo `Tracker`, which decides per period which circle in each camera is the ball (both cameras together, gated against the path so far, each image at its own instant) and when tracking ends. `sp1_vision/fast_analysis.py` turns tracked circles into cone rays (as they are accepted) and, at the end, into a track (`ball_track.fit_tracked`, a direct fit replacing the consensus association), launch and the unchanged shot gate; it also builds the pre-impact work (reference + refined rest). `live_replay --fast` runs that path over recordings as live would (frames released at arrival, its own pre-impact work, candidates from the first gone frame) and judges it against the reference; `live_shots` uses it live.

**Tech Stack:** Python 3.8 / numpy 1.17 / OpenCV 4.5.4 on the Jetson, Python 3.14 / OpenCV 5 on Windows, unittest, stdlib `multiprocessing` / `threading`.

**Spec:** `docs/superpowers/specs/2026-12-01-fast-live-analysis-design.md` (parent: `2026-11-30-live-shots-design.md`; previous plan `2026-11-30-live-shots.md`)

## Global Constraints

- Python 3.8 syntax, numpy 1.17.4, OpenCV 4.5.4; no new libraries.
- Unchanged and reused, never copied or loosened: `sphere_fit.refine_ball_cone`, `strobe_spin.trajectory`, `strobe_spin.launch_track`, `ball_track.launch`, `strobe_spin.shot_rejection`, `shot_message`, the frozen part-4 constants. The reference (`strobe_spin.analyse_shot`, `live_replay --compare`) is the yardstick and is not changed to fit.
- Acceptance limits: speed within 1 %, launch angle and direction within 0.5°; spin not compared. Tracker gates, crops and windows may change to pass; these limits may not.
- Budgets (Jetson): sendable chip ≤ 0.5 s target, every sendable shot ≤ 2.0 s; early rejections ≤ 0.5 s after the candidate; a track followed to the cap and refused by the gate ≤ cap + 0.3 s.
- Tracking caps after the impact candidate: putt **0.6 s**, short / full **0.25 s**. Start windows ("a ball must have left the rest spot by then"): putt **0.15 s**, short / full **0.06 s**.
- Flights are sent with the estimated spin (`shot_message`: components None → `estimated`); rolling → 0.
- Impact candidate = the first gone frame (`ImpactWatch`'s presence / look test, no `GONE_HOLD_S`); a candidate with no ball leaving sends nothing and keeps the ball ready; the next candidate needs the spot present again.
- "Ball ready" (LED slow, `ball_detected`) only after the first pre-impact work (reference + refined rest) is done; the fast path never sends on the coarse rest.
- Cameras never on auto exposure (`test_fixed_camera_state` stays green); capture, firmware, flash pattern unchanged.
- UI text German, code/comments/docs English.
- `git add` explicit paths only — never `git commit -a` / `git stash` in the Windows checkout.
- Branch `fast-live` from `live-shots`. Jetson test copy `~/live-shots`: `GIT_SSH_COMMAND="ssh -i ~/.ssh/jetsonlm_key" git push ssh://brain@192.168.178.43/home/brain/live-shots HEAD:refs/heads/fast-live` then `git -C ~/live-shots checkout -f fast-live`; run from `~/live-shots` (relative calibration paths). Recordings in `~/recordings/`.
- Tests: `python -m unittest sp1_vision.tests.<module>` (Windows: `python`; Jetson: `python3`). Known pre-existing failures (not this plan's): 19 Windows-only platform failures, `test_noise_image_is_refused_quickly` under load, 4 in `test_real_frames`.

## Review Focus

- **The club head beside the ball in the first frames** (a bright moving blob next to the rest spot, not ball-sized for its range or seen in one camera only): the tracker must not seed on it. Test in Task 3 (`test_club_blob_beside_the_ball_is_not_seeded`).
- **A frame missing in one camera during tracking** (`i2` None for a period): the tracker continues on the other camera for that period and its prediction steps by period index, not by frame count. Test in Task 3 (`test_a_missing_cam2_frame_is_skipped`).
- **The ball leaving the image or the IR beam mid-track:** tracking ends on loss and the fit uses what was tracked; no crash on crops clipped at the border. Test in Task 3 (`test_ball_leaving_the_image_ends_tracking`).
- **A one-frame flicker of the spot** (shadow, foot): no shot, the ball stays ready, and a real shot right after is still found. Test in Task 7 (`test_a_flicker_keeps_the_ball_ready_and_the_next_shot_is_found`).
- **A hit right after the ball is placed** (before the pre-impact work exists): "ready" is not signalled yet, so no candidate is taken; once ready, shots work. Test in Task 7 (`test_ready_waits_for_the_first_prep`).

---

### Task 1: Close live-shots Task 6, open the branch

**Files:**
- Modify: `sp1_vision/live_analysis.py` (`LIVE_FLIGHT_S["putt"]` 0.40 → 0.60)
- Modify: `sp1_vision/tests/test_live_analysis.py` (`test_putt_window_is_longer` asserts 0.60)
- Create: `sp1_vision/strobe_runs/2026-12-01_live_replay/results.txt`

- [ ] **Step 1:** Change the test to `assertEqual(live_analysis.flight_s("putt"), 0.60)`; run `python -m unittest sp1_vision.tests.test_live_analysis` → FAIL.
- [ ] **Step 2:** Set the constant; run again → PASS.
- [ ] **Step 3:** Write `results.txt` from the Jetson outputs `/tmp/replay_2026-11-29_chips.txt` (14/14 PASS at 0.25 s), `/tmp/replay_2026-11-29_putts_fast.txt` (14/14 at 0.40 s), `/tmp/replay_2026-11-27c_putts.txt` (4/7 at 0.40 s), `/tmp/replay_27c_w0.5.txt` (4/4), `/tmp/replay_27c_w0.6.txt` (6/6) — per-shot lines copied, the window ruling (0.6 s: the smallest window passing every sendable slow putt; 0.5 s detected a different impact set), the per-stage cost table from the previous plan's Task 7 stop, and the 2026-12-01 crop spike table from the spec.
- [ ] **Step 4: Commit** on `live-shots`: `git add sp1_vision/live_analysis.py sp1_vision/tests/test_live_analysis.py sp1_vision/strobe_runs/2026-12-01_live_replay/results.txt`, message `live_analysis: putt window 0.6 s; live replay results`. Append to the live-shots ledger (`.superpowers/sdd/2026-11-30-live-shots/progress.md`): `Task 6: complete (...)` and `Task 6: Ruling: putt window 0.60 s — smallest passing on 2026-11-27c — a longer putt latency if wrong`; `Task 12: deferred to the fast-live plan (spec 2026-12-01)`.
- [ ] **Step 5:** `git checkout -b fast-live`.

### Task 2: Crop difference image and candidates

**Files:**
- Create: `sp1_vision/fast_track.py`
- Test: `sp1_vision/tests/test_fast_track.py`

**Interfaces:**
- Produces: `class CropReference(frames)` — `frames` = `[(t, jpeg_buf)]` as `strobe_event.PositiveReference` takes them; the same two-image model (`a`, `b` medians of the darker / brighter half). `CropReference.positive(img, box) -> np.ndarray uint8` with `img` the decoded gray frame and `box = (x0, y0, x1, y1)`: the coefficients fitted on the box only, clipped at 0, scaled by `220 / max(percentile 99.9, strobe_event.POSITIVE_MIN_TOP)` as `PositiveReference.positive` does.
- Produces: `crop_candidates(ref, img, box, low, high) -> [(u, v, r)]` in full-frame pixels (`frame_analysis.ball_candidates` on the crop positive, offset by `x0, y0`); `[]` for a box narrower than `2 * low` in either direction.
- Produces: `clip_box(u, v, half, shape) -> (x0, y0, x1, y1) | None` (clipped to the image; None when empty).

- [ ] **Step 1: Write the failing tests** — `test_disc_found_in_crop_at_full_frame_coords`: reference = 8 frames of a static background (grey 15 with a fixed bright rectangle, JPEG-encoded) with the ball rendered at rest (`render_ball` at a rest position), frame = same background with the ball moved 80 px right; `crop_candidates` on a 200 px box round the moved ball returns one candidate within 1 px and 1 px radius of the rendered centre / radius. `test_static_scene_gives_no_candidate`: the rest frame itself → `[]`. `test_crop_over_border_is_clipped`: `clip_box(5, 5, 100, (800, 1280)) == (0, 0, 105, 105)`; `clip_box(-300, 5, 100, (800, 1280)) is None`.
- [ ] **Step 2:** Run `python -m unittest sp1_vision.tests.test_fast_track` → FAIL (no module).
- [ ] **Step 3:** Implement the three in `fast_track.py`.
- [ ] **Step 4:** Run → PASS.
- [ ] **Step 5: Commit** `fast_track: crop reference and candidates`.

### Task 3: The stereo tracker

**Files:**
- Modify: `sp1_vision/fast_track.py`
- Test: `sp1_vision/tests/test_fast_track.py`

**Interfaces:**
- Consumes: Task 2; `ball_pair` constraints (`_in_measurement_volume(xyz, in_flight=True)`, `triangulate.triangulate_point`, `triangulate.reprojection_error`, `_radius_error`, `MAX_RADIUS_RATIO_ERROR`, `MAX_RADIUS_ERROR`), `rest_ball._project`, `rest_ball._expected_radius`, `shot_times.frame_time_s`.
- Produces: `CAP_S = {"putt": 0.60, "short": 0.25, "full": 0.25}`, `START_S = {"putt": 0.15, "short": 0.06, "full": 0.06}`, `LOST_AFTER = 3` (periods without the ball after `MIN_TRACKED = 3` accepted periods).
- Produces: `class Tracker(rig, rest_xyz, info, mode, t_cand)` — `t_cand` the candidate in grid time (`shot_times` base); state `"seeking" | "tracking" | "done"`.
  - `boxes(k) -> {1: box | None, 2: box | None}`: the crops for period `k`. Seeking: round the rest ball's pixel position, half-size covering what the mode's top speed (`putt` 3 m/s, `short`/`full` 30 m/s) reaches by that period's instant, capped at the image; tracking: round the predicted path projected at each camera's own instant (`frame_time_s(k, cam, info)`), margin from the prediction's uncertainty, at least `2.5 × r`.
  - `update(k, cands) -> [(cam, k, t, (u, v, r))]` with `cands = {1: [...] | None, 2: [...] | None}` (None = no frame that period): the circles accepted this period, also appended to `.circles`.
  - `.verdict`: None while not done; `("track", circles)`; `("no shot", reason)` with reason one of `"no ball left the rest spot"`, `"lost before %d images" % strobe_spin.MIN_TRACK_OBS`.
  - `.ended_by`: `"lost" | "cap" | "left the image" | "start window"`.
- Rules the tests pin (the spec's "what must hold"): a pair counts only when consistent in space and with the path; the two images of a period are compared with the path each at its own instant (seeding: the stereo reprojection gate widened by the motion the mode's top speed allows between the two flash times); the first accepted point is at least a ball radius from the rest ball and farther than the previous; once tracking, one camera's circle may be accepted alone if it lies on the projected path within the gate; seeking past `START_S[mode]` → no shot; tracking ends on `LOST_AFTER`, both predictions outside the images, or `CAP_S[mode]`.

- [ ] **Step 1: Write the failing tests** with a renderer helper in the test file: frames per period from `render_ball` for both cameras at their own flash times (`strobe_shot.trigger_info(10, 900, 100, 5, 1000)`, offset trigger) on background 15, reference = the rest scene; the test feeds `crop_candidates` on `tracker.boxes(k)` into `update`.
  - `test_offset_chip_is_tracked_every_period`: the chip of `test_strobe_spin.test_rendered_offset_chip` (rest X −0.15, Z 0.42 on the roll plane, 4.5 m/s, 30°), 12 periods: every period from the first one past one ball radius has both cameras accepted, each within 1.5 px of the rendered centre; verdict `"track"`.
  - `test_slow_putt_seeds_within_the_putt_start_window`: rolling 0.40 m/s on the roll plane, mode putt, verdict `"track"`; the same frames in mode short → `("no shot", "no ball left the rest spot")`.
  - `test_club_blob_beside_the_ball_is_not_seeded`: the chip plus, in periods 0–3, a bright disc of 1.6× the ball's radius moving with the chip 60 px behind it in both cameras, and a ball-sized disc in camera 1 only 90 px above the rest spot: no accepted circle off the rendered ball.
  - `test_a_missing_cam2_frame_is_skipped`: the chip with `cands[2] = None` in period 5: period 6 is still accepted in both cameras on the true centre.
  - `test_ball_leaving_the_image_ends_tracking`: a chip whose path leaves camera 1's image top after 6 periods and camera 2's after 7: tracking ends with `ended_by == "left the image"` (or `"lost"`), verdict `"track"`, no exception for boxes at the border.
  - `test_no_ball_leaving_is_no_shot_after_the_start_window`: rest scene only, mode short: verdict `("no shot", "no ball left the rest spot")` by the first period past 0.06 s.
  - `test_cap_ends_tracking`: a putt rolling slowly for 1 s in mode putt ends with `ended_by == "cap"` at the first period past 0.60 s.
- [ ] **Step 2:** Run → FAIL.
- [ ] **Step 3:** Implement `Tracker`.
- [ ] **Step 4:** Run `python -m unittest sp1_vision.tests.test_fast_track` → PASS.
- [ ] **Step 5: Commit** `fast_track: stereo tracker`.

### Task 4: Direct fit and the fast result

**Files:**
- Modify: `sp1_vision/ball_track.py` (add `fit_tracked`; nothing else changes)
- Create: `sp1_vision/fast_analysis.py`
- Test: `sp1_vision/tests/test_ball_track.py`, `sp1_vision/tests/test_fast_analysis.py`

**Interfaces:**
- Produces: `ball_track.fit_tracked(obs, rest_xyz, t_imp, floor) -> (Track, kept_obs, info)` — `associate`'s result shape without the consensus: floor through the rest ball, model by `choose_model` on the obs' path points (fitted positions of a provisional flight fit), fit (`fit_track` / `fit_rolling` with `free_rolling`, `_size_weight` as `associate`), the flight landing cut exactly as `associate` applies it; `info = {"model", "cameras", "landed_at", "n_hyp": 0}`; ValueError below `MIN_KEPT`.
- Produces: `fast_analysis.cone_ray(rig, cam, gray, circle, t, k) -> ball_track.Obs | None` (`refine_ball_cone`, `obs_from_pixel` at the cone centre, `ref = (cam, k, circle)`).
- Produces: `fast_analysis.finish(rays, n_refused, rest_xyz, rest_refined, t_imp, floor, tracker_verdict) -> dict`: `{"status", "track", "launch", "components": None, "n_track_rays", "across_rms_mm", "images", "tracker": {...}, "timing": {stage: s}}`. Order: verdict `"no shot"` → `status "rejected: <reason>"`; else `fit_tracked`, `strobe_spin.trajectory` (images built from the rays as `_cone_rays` builds them, `n_refused` counted as "cone refused"), `launch` from `strobe_spin.launch_track` with `chord=rest_refined`, `strobe_spin.shot_rejection(len(passing), launch, t_imp, rms, n_flagged, len(rays) + n_refused)` → `"rejected: ..."`; rolling → `"rolling: no spin for a rolling ball"`; flight → `"no spin: estimated (fast path)"`. `shot_message.sendable` accepts the last two as they are.
- Produces: `fast_analysis.result_json(res) -> dict` (plain JSON; `write_recording` uses it for fast results).

- [ ] **Step 1: Write the failing tests** — `test_ball_track.FitTracked.test_matches_associate_on_clean_rays`: clean chip rays built as `test_strobe_spin.RenderedShots.chip_rays(0.0)` builds them (a module-level helper in the new test, same construction) → same model and launch speed within 0.1 %, angle within 0.05° as `associate`. `test_fast_analysis`: `test_rendered_chip_is_sent_with_estimated_spin` (Task 3's chip tracked → `finish` → sendable, speed within 2 % and angle within 1° of the truth, `shot_message.ball_data(res)[1] == "estimated"`); `test_rendered_putt_is_rolling` (status starts `"rolling:"`); `test_no_shot_verdict_is_rejected_without_fitting` (`finish([], 0, ..., ("no shot", "no ball left the rest spot"))` → `"rejected: no ball left the rest spot"`, `track` None); `test_result_json_is_plain` (`json.dumps(result_json(res))` works for all three).
- [ ] **Step 2:** Run both modules → FAIL.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** Run `python -m unittest sp1_vision.tests.test_ball_track sp1_vision.tests.test_fast_analysis sp1_vision.tests.test_strobe_spin` → PASS.
- [ ] **Step 5: Commit** `fast_analysis: direct fit of tracked rays, the fast result`.

### Task 5: Pre-impact work

**Files:**
- Modify: `sp1_vision/rest_ball.py` (`rest_position(..., max_frames=MAX_FRAMES)` passed to `frames_before`)
- Modify: `sp1_vision/fast_analysis.py`
- Modify: `sp1_vision/live_detect.py` (`ImpactWatch.gone(buf) -> bool`, the per-frame test `feed` uses; `feed` unchanged)
- Test: `sp1_vision/tests/test_rest_ball.py`, `sp1_vision/tests/test_fast_analysis.py`, `sp1_vision/tests/test_live_detect.py`

**Interfaces:**
- Produces: `fast_analysis.PREP_FRAMES` (frames per camera for the live refinement; start at `rest_ball.MAX_FRAMES` = 40, lowered in Task 6 only if the Jetson cannot do it within `PREP_BUDGET_S = 1.0`), `PREP_REFRESH_S = 1.0`.
- Produces: `fast_analysis.prepare(rig, got, t_p, seed_xyz) -> Prep` with `Prep(t_p, ref1, ref2, rest_xyz, rest_note, rest_refined, cost_s)`; `ref1/ref2 = CropReference` of the frames in `[t_p − strobe_event.REF_FROM_S + REF_TO_S, t_p)` per camera (the reference window's length, ending at `t_p`); rest from `rest_ball.rest_position(rig, got, t_p + rest_ball.WINDOW_S[1], seed_xyz, max_frames=PREP_FRAMES)` (frames before `t_p`). Picklable (it crosses from a worker).
- Produces: `ImpactWatch.gone(buf) -> bool` (presence below `GONE_FRACTION` × base or look below `LOOK_GONE`).

- [ ] **Step 1: Write the failing tests** — `test_rest_ball.test_max_frames_limits_the_frames_used` (`rest_position(..., max_frames=5)` passes at most 5 frames per camera to `refine_rest`, via mock); `test_fast_analysis.test_prepare_uses_only_frames_before_t_p` (frames after `t_p` carry a bright square; the reference's median shows none; `rest_refined` True on a rendered still ball); `test_prep_pickles` (`pickle.loads(pickle.dumps(prep))` keeps `rest_xyz`); `test_live_detect.test_gone_matches_feed` (on a sequence, `gone` is True exactly on the frames `feed` counts as gone).
- [ ] **Step 2:** Run → FAIL.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** Run the three modules → PASS.
- [ ] **Step 5: Commit** `fast_analysis: pre-impact reference and rest; ImpactWatch.gone`.

### Task 6: live_replay --fast and acceptance 1

**Files:**
- Modify: `sp1_vision/live_replay.py`
- Create: `sp1_vision/strobe_runs/2026-12-01_fast_live/results.txt`
- Test: `sp1_vision/tests/test_live_analysis.py` (replay helpers; the module already tests `live_replay`)

**Interfaces:**
- Produces: `fast_shot(rig, floor, info, got, prep, t_cand, mode) -> (res, timing)` — the live loop over recorded frames: periods from `shot_times.period_grid` over the frames from `t_cand − strobe_spin.FLIGHT_FROM_S` on, per period decode + `crop_candidates` on `tracker.boxes(k)` + `update` + `cone_ray` for accepted circles, until the tracker is done, then `finish`. Simulated clock: each period's work starts at `max(clock, last frame arrival + FRAME_LATENCY_S)`; `timing = {"latency_s": clock_at_finish − t_cand, "lag_s": max(clock − arrival) over periods, stage sums}`.
- Produces: `fast_replay(rec_dir, mode=None, compare=False, out=print) -> [shot dicts]` — ready as today (`RestWatch` every `REST_STEP_S`), then `Prep` at the refresh instants (every `PREP_REFRESH_S` from the moment the rest is stable, the newest one at or before the candidate is used; prep cost excluded from latency), candidates from the first `ImpactWatch.gone` frame after the spot was present; a "no shot" before seeding keeps watching (next candidate needs `gone` False first). With `compare`: the reference impacts from today's `replay` loop; matching within 20 ms; verdict per reference impact by `judge` minus the spin clause; an unmatched fast candidate fails only if sendable. Summary line `acceptance fast: N of M PASS; chip latency max/median, all sendable max, early rejections max`.
- Produces: CLI `python3 -m sp1_vision.live_replay RECDIR --fast [--compare] [--mode]`.

- [ ] **Step 1: Write the failing tests** — `test_match_candidates_within_20_ms` (pure helper `match_impacts(ref_times, fast_times, tol=0.02) -> {ref_i: fast_j}`; 3 ref, 4 fast with one extra → 3 matches, the extra unmatched); `test_judge_fast_ignores_spin` (two sendable results differing only in components → PASS); `test_simulated_clock` (pure helper `advance(clock, arrival, work_s, latency_s) -> clock`).
- [ ] **Step 2:** Run → FAIL.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** Run `python -m unittest sp1_vision.tests.test_live_analysis` → PASS. Commit `live_replay --fast: the live path over recordings, judged against the reference`.
- [ ] **Step 5: Acceptance 1 on the Jetson** (push, checkout as in Global Constraints): `python3 -m sp1_vision.live_replay ~/recordings/2026-11-29_chips --fast --compare`, then `2026-11-29_putts_fast`, `2026-11-27c_putts`, each to `/tmp/fast_<name>.txt` in the background. Expected: every reference impact PASS; chip latency ≤ 0.5 s (target) and every sendable ≤ 2.0 s; early rejections ≤ 0.5 s. Also report the prep cost (≤ `PREP_BUDGET_S`, else lower `PREP_FRAMES` and rerun — the comparison then shows the accuracy cost). A FAIL is tuned in the tracker's gates / crops (re-running Task 3's tests) — never in the limits; if no tuning passes, stop and report.
- [ ] **Step 6:** `results.txt` (per shot: verdicts, values against the reference, latency, lag, stages; prep cost; what was tuned and why). Commit with the tuning.

### Task 7: The live service on the fast path

**Files:**
- Modify: `sp1_vision/live_shots.py`
- Test: `sp1_vision/tests/test_live_shots.py`

**Interfaces:**
- Consumes: Tasks 3–5.
- Changes: a worker job `_w_prepare(got, t_p, seed_xyz) -> Prep` (worker gets `rig` as today); entering READY needs the first `Prep` — after `rest_stable` the service stays ARMED (LED on, no `ball_detected`) until it arrives, then `rest_stable` → READY; while READY a new `Prep` is requested every `PREP_REFRESH_S`. In READY each new cam1 frame goes through `impact_watch.gone`; the first gone frame after a present one starts a `Tracker` (`t_cand` = that frame's time) — a sub-state of READY: no LED change. Each loop pass processes the periods whose frames have arrived (a period is complete when both cameras' frames are there or the next period's cam1 frame is): decode, `crop_candidates` for the two cameras in a 2-thread pool, `update`, `cone_ray` for accepted circles. Tracker seeded (first accepted period) → `impact` → ANALYSING (LED fast, `ball_detected` False). Tracker `("no shot", ...)` before seeding → stay READY, nothing sent, cameras armed. Tracker done after seeding → disarm, `finish`, send, record (`fast_analysis.result_json`), events as today (`sent` / `send_failed` / `refused`). `live_analysis` is no longer called by the service.
- Timing in `timing.json`: `latency_s` (send − `t_cand`), `lag_s`, stages, `prep_age_s`.

- [ ] **Step 1: Write the failing tests** with the existing fakes (`FakeRing` gains `window`, `newest`; a `FakeTracker` scripted per period):
  - `test_ready_waits_for_the_first_prep`: `rest_stable` with no Prep → state ARMED, no `ball_detected`; Prep arrives → READY, `ball_detected` True.
  - `test_a_flicker_keeps_the_ball_ready_and_the_next_shot_is_found`: gone for one frame → tracker → "no shot" → state READY, nothing sent, cams not disarmed; spot present, then gone again → a second tracker starts; scripted to seed and track → one shot sent.
  - `test_seeding_enters_analysing`: first accepted period → ANALYSING, `ball_detected` False.
  - `test_finished_track_is_sent_and_recorded`: `finish` returns a sendable flight → one request with `spin_source "estimated"`, recording written with `result.json` status and `timing.json` `latency_s`, state IDLE.
  - `test_rejected_track_returns_to_armed`: `finish` → `"rejected: ..."` → nothing sent, ARMED.
  - Keep green: `test_mode_change_while_ready_keeps_the_strobe_and_the_ball`, `test_a_ball_back_at_its_spot_is_refused_without_analysis` (now via the tracker's still-there check: `still_there` on the newest frame when the tracker ends unseeded), `test_an_analysis_error_is_refused_and_recorded`, `test_failed_send_is_marked`, `test_sigterm_runs_the_cleanup`. `test_the_rest_is_refined_at_the_impact_as_the_replay_does` is replaced by `test_the_shot_uses_the_newest_prep_before_the_candidate`.
- [ ] **Step 2:** Run `python -m unittest sp1_vision.tests.test_live_shots` → FAIL.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** Run `test_live_shots`, `test_live_capture`, `test_fast_track`, `test_fast_analysis`, `test_live_analysis`, `test_fixed_camera_state` → PASS (Windows and Jetson).
- [ ] **Step 5: Smoke on the Jetson** with the fake Muni of the previous plan (offline → idle → armed → ready after Prep → stop); `--kill-test` from `live_capture` still stops the strobe ≤ 2.1 s. Commit `live_shots: the fast path - prep before ready, tracking during the flight`.

### Task 8: Live acceptance and the record (with the owner)

**Files:**
- Create: `sp1_vision/strobe_runs/2026-12-0X_fast_live_acceptance/results.txt`
- Modify: `CLAUDE.md`, `sp1_vision/strobe_runs/README.md`

- [ ] **Step 1:** Deploy `fast-live` to the Jetson's `~/JetsonLM` (owner present: side-branch push, fast-forward), `sudo bash sp4_gspro/setup_services.sh`, restart services; Golfinator from branch `live-ready`.
- [ ] **Step 2: Kill while armed** → strobe off ≤ 2.1 s, cameras manual after restart.
- [ ] **Step 3: 5 minutes of handling the ball** (place, nudge, pick up, feet, club at address) → zero shots sent.
- [ ] **Step 4: Golfinator, 10 putts and 10 chips** → all arrive; latency per shot from `timing.json` (chips ≤ 0.5 s target, all ≤ 2.0 s); note any shot missed while the club covered the ball at address (spec: becomes its own fix).
- [ ] **Step 5: Muni Golf** (`SIM_PORT=9210` in `~/.jetsonlm/sim.env`) → a few shots arrive; Muni's club codes from `~/.jetsonlm/player_info.log`.
- [ ] **Step 6:** results.txt; CLAUDE.md "Current task" and the strobe_runs README updated (fast path, latencies, what is open: measured spin, full swings); commit. Mark the live-shots ledger's Task 12 complete by reference.
