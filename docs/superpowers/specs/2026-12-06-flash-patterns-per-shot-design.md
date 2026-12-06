# Flash patterns per shot: measured spin, speed and launch for every club — design

Date: 2026-12-06. Owner decisions in this conversation; calls left to me are
marked *(my call)*. Part 2 of the flash patterns announced in
`2026-11-29-shot-mode-design.md` ("Part 2, the flash patterns per mode, is
next"). Builds on the live chain of `2026-11-30-live-shots-design.md` and
`2026-12-01-fast-live-analysis-design.md` (branches `live-shots`,
`fast-live`, not merged).

## Intent

The owner: "i want the best possible way to determine the spin numbers and
the speed and launch angle numbers", and "i want wedges to be not guessed
too". Drivers are included from the start ("driver auch direkt mit. macht
ja keinen sinn das doppelt zu machen").

Why now: a faster iron shot was seen but not counted (2026-12-05). At
~10–11 m/s the ball showed in only ~3 frames per camera, under the
tracker's minimum of `strobe_spin.MIN_TRACK_OBS` images; at full-swing
speeds today's capture (0.5 ms exposure every 10 ms = 5 % of the time per
camera) cannot see a driver at all. Chip spin is estimated today
(`shot_message.EST_RPM_PER_MPS` = 230), and a full wedge spins 8,500–12,000
rpm, which today's frames cannot resolve.

Success, in the owner's terms: every club from putter to driver gives
measured ball speed, launch angle and direction; every shot with a marked
ball gives measured spin (rate and axis), wedges included; nothing is
guessed where a measurement is physically possible with this hardware.

## Measured facts this design rests on

All from `sp1_vision/strobe_runs/2026-12-06_trigger_exposure/results.txt`
unless noted.

1. **Trigger mode serialises exposure and readout:** a camera follows every
   edge only if period ≥ exposure + ~9.5 ms (2 ms → 11.5 ms, 4 ms → 14 ms,
   8 ms → 17.5 ms). Too short a period makes it take exactly every second
   edge. Today's 0.5 ms at 10 ms sits at the limit. So in trigger mode one
   camera exposes at most ~half the time, with gaps ≥ 9.5 ms.
2. **Free-running overlaps them:** 121.3 fps at 0.5, 4.0, 8.0 and 8.3 ms
   exposure, both cameras. At 8.0 ms each camera exposes ~97 % of its
   8.24 ms frame (gap ~0.24 ms). The cameras are in phase neither with each
   other nor with the Teensy.
3. **The flash is the shutter** (CLAUDE.md, 2026-11-12): a ball image's
   instant is its flash, the same for both cameras whatever their frame
   phase. Flash times come from the Teensy schedule, exact to a few µs.
4. Short flashes on a static ball, 0.5 ms exposure, gamma 72: ball minus
   surround +17 / +34 / +50 / +75 / +123 grey at 10 / 20 / 30 / 50 / 100 µs
   (CLAUDE.md, 2026-11-13). Not yet measured at 8 ms exposure.
5. Room light: at 1 ms exposure the room is black and the flashed ball
   white; 8 ms free-running caught every flash and measured putts
   (CLAUDE.md, strobe-lit captures, 2026-11-10..12). 8 ms is 16× today's
   0.5 ms of ambient.
6. Chips leave the IR beam vertically before they leave the image
   (~100 mm below the image top, CLAUDE.md 2026-11-13).
7. Dimples do not give spin on this hardware; marked balls do (CLAUDE.md,
   Known issues 1). Unmarked balls keep the estimate.
8. **M1 done the same night** (`sp1_vision/strobe_runs/2026-12-06_m1_short_pulse/results.txt`):
   free-running at 8 ms, room lights on, static marked ball: +11.6 / +25 /
   +38 / +63 / +120 grey at 10 / 20 / 30 / 50 / 100 µs, both cameras alike,
   patch noise ~0.2. **Gate passed at 30 µs.** Marks visible from 20 µs,
   clean from 30 µs; with the centre fixed the mark reader gives full poses
   at 30 µs in both cameras (0.15° from the 100 µs pose); refusals occur at
   other widths too (50 µs), i.e. the limb misclassification, not the light.
   4 ms free-running catches only about half the flashes per camera. The
   whole-frame ball search (`find_ball`) is unusable on ambient-lit 8 ms
   frames (110–165 circles); crops round the expected ball are needed, as
   the live path does. Mark reading costs 0.34–0.44 s per image in Python
   (40 % one `projectPoints` of the unwrap grid).

Typical shot values (web sources, secondary: TrackMan 2024 tour averages as
quoted by topshelfgolf.com and golfgaim.com; wedge figures from SkyTrak,
FlushLab, Cerogolf, Today's Golfer 2026 test; amateur iron figures are
estimates, TrackMan publishes amateur averages for the driver only; no
measured chip or pitch figures were found):

| club | ball speed tour / amateur | spin rpm | in view* | turn per ms |
|---|---|---|---|---|
| driver | 76 / 59 m/s | 2,500–3,300 | 8–10 ms | 15–20° |
| woods, hybrid, long iron | 65–72 / ~55–60 | 3,700–4,800 | 8–11 ms | 22–29° |
| 7-iron | 55 / 45–49 | ~7,100 | 11–13 ms | 43° |
| pitching wedge | 47 / ~40 | ~9,300 | 13–15 ms | 56° |
| full gap/sand/lob wedge | ~37 | 8,500–12,000 | ~16 ms | 51–72° |
| pitch 30–70 yd | ~15–25 (my estimate) | 4,000–8,000 | 25–40 ms | 24–48° |
| chip | 4–5 (our chips) | no source | > 100 ms | — |

\*over ~0.6 m of visible path; wedges probably less (fact 6).

Two physical conditions follow for spin from marks, both per pair of ball
images: **unambiguous** — the ball turns less than 180° between them (≤ 2.5
ms at 12,000 rpm; *(my call)* design to ≤ 120° so most marks show in both);
**separated** — within one frame, two copies of the ball must not overlap,
gap ≥ diameter / speed (42.7 mm: 1.2 ms at 37 m/s, 0.56 ms at 76 m/s, 9–10 ms
at 4–5 m/s).

## Goals

- One capture pattern per shot type, chosen from the shot mode (and club)
  the simulator sends, each the best this hardware allows for that type.
- Full swings, driver to lob wedge: enough ball images in **both** cameras
  for a stereo point per flash, at any speed up to ~80 m/s.
- Measured spin for every shot with a marked ball where marks can be read,
  full wedges at 12,000 rpm included.
- Speed, launch angle and direction from one trajectory fit through every
  ball image, at exact flash times (`ball_track`, as today).
- Live within the existing requirement: shot in the simulator ≤ 2.0 s after
  the hit (goal 0.5 s), as in the fast-live design.

## Non-goals

- **Any hardware change** (owner: "no hardware change! we are fine like this
  for now"). No lens filter ("i really dont want to recalibrate again
  soon"), no self-built LED array. If hardware ever changes, only new
  cameras or ready-made IR arrays. The IR research of the same day
  (`Hardware/ir_upgrade_research_2026-12-06.md`) is a record, not a plan.
- Spin without marks (dimples failed; unmarked balls keep the estimate).
- Club data (club speed, path, face) — ball only.
- Garage daylight (open item; the 8 ms exposure makes it harder, and the
  filter that would help is ruled out for now).
- Changing the simulator link, the shot-mode file or the dashboard beyond
  showing the pattern.

## Anti-goals (a failure even if it works)

- A wrong shot sent to the simulator. A dropped shot is better than a
  wrong one (live-shots rule, unchanged).
- Putts or chips worse than the live acceptance of 2026-12-04 (chips 9/10,
  putts 13/17).
- Auto exposure anywhere (CLAUDE.md "never auto exposure"; fixed gain 50).
- Spin reported as measured when it was estimated, or the reverse.

## Approaches considered

1. **Same edge, one flash, 0.5 ms (trigger).** True stereo per image, least
   room light. Spin pairs only 10 ms apart: ambiguous above 3,000 rpm; 6
   images need ≥ 30 ms in view (≤ ~20 m/s).
2. **Offset 1 ms, one flash each (trigger; today's live pattern).** 1 ms
   pairs give unambiguous spin to ~9,000 rpm (54°) and beyond; proven live.
   Same image limit as 1.
3. **Same edge, flash train in a 4 ms exposure, 14 ms period (trigger).**
   Stereo per flash, 8× room light; gaps of 10 ms: from ~45–48 m/s a ball can
   pass unseen. Rules out tour irons and drivers.
4. **Alternating long windows (trigger, cam2 half a period late, 9.5 ms
   each, 19 ms period).** No ball passes unseen, but each flash is seen by
   one camera only; depth then rests on the joint fit and the rest-ball
   anchor; 19× room light.
5. **Free-running, 8 ms exposure, flash train with irregular gaps.** Both
   cameras expose ~97 % of the time, so practically every flash is in both
   images: stereo per flash, no passing unseen, the most images for every
   club, spin pairs as short as the gaps. New: several copies per frame and
   matching each copy to its flash. 16× room light.

**Picked (owner, "do it like this"):** putts → 1, chips and pitches (shot
mode `short`) → 2, full swings → 5. Approach 3 stays as the fallback if 5
fails on room light; 4 is dropped because 5 dominates it. The owner first
proposed "same edge everywhere"; the measurement (fact 1) and the spin
requirement (wedges) changed that, and the owner accepted the split.

## Design

### Pattern per shot type

| shot mode | camera mode | exposure | flashes | why |
|---|---|---|---|---|
| `putt` | trigger, both edges at t = 0, 10 ms period | 0.5 ms | one 100 µs flash per period, ~0.9 ms after the edge | best depth, spin follows from the roll |
| `short` | trigger, cam2 1 ms after cam1 (unchanged) | 0.5 ms | one per camera (unchanged) | 1 ms spin pairs; slow balls cannot use copies |
| `full` | free-running, 121 fps | 8.0 ms | continuous train, irregular gaps, short pulses | stereo per flash at any speed, spin pairs ≤ 2.5 ms |

The putt change is a parameter: `offset_us` 0 instead of 1000 in the SEQ
schedule (`trigger_seq.offset_schedule`). The firmware accepts both edges
at the same instant ("ties keep the order", `seq_schedule.h`). With
simultaneous images the tracker's motion shift between the two instants is
zero; the existing code path handles it.

The pattern is chosen when the live service arms (`LiveCameras.arm(sim)`
already receives the shot-mode state) and recorded in `trigger.json`
(a `pattern` field, plus the train for `full`). No measurement mixes
patterns.

**Re-arming** (builder check). Today a mode change does *not* re-arm
(`live_shots._poll_sim`: "one pattern for every mode: no re-arm, the ready
ball stays ready"), and after a shot the service may arm early while the
simulator is still busy (`search_early`), i.e. with the previous shot's mode.
New rule *(my call)*: re-arm whenever the **pattern** changes (putt /
short / full, or the club group within `full`), including when the simulator
catches up after an early arm (`_sim_caught_up`) with a different pattern.
A re-arm with a ball already ready drops READY until the rest ball is found
again on the new pattern (camera mode switch, settling frames, new rest
reference); the player sees a short "not ready". The builder measures how
long; target ≤ 1 s. A shot is never recorded on a pattern other than the one
its `trigger.json` names.

### The full-swing train

- **Pulse width: 30 µs** (M1: +38 grey at 8 ms with room light, marks read).
  The shortest that gives enough contrast at 8 ms exposure; target was 20–30 µs (smear 1.5–2.3 mm at 75 m/s; marks
  are ~3 mm wide). If M1 shows today's arrays too weak at ≤ 30 µs, the pulse
  is lengthened and the smear accepted for speed/launch while spin is
  limited to slower clubs (no hardware change).
- **Gaps by club** *(my call; the builder tunes the numbers)*, from the two
  spin conditions and the club table:
  - driver, woods, hybrids: 0.8–1.2 ms (separated from ~55 m/s; ≥ 7 flashes
    in 8 ms);
  - irons 3–9: 1.0–1.6 ms;
  - wedges (PW, GW, SW, LW) and **unknown club**: 1.4–1.7 ms (separated from
    ~30 m/s; ≤ 120° at 12,000 rpm).
  The club comes from the GSPro 201 `Player.Club` code, which
  `shot_mode.cpp` already writes to `/tmp/jetson_lm_shot_mode.json` as
  `club` and `shot_mode.read_shot_mode()` already reads. Without a
  simulator, or with an unknown code: the wedge set.
- **The code:** gaps take a few levels within the club's band, ≥ 10 % apart,
  arranged so that every window of 3 consecutive gaps is unique within the
  cycle, also when one flash is missing (two gaps merged). Gap *ratios* do
  not depend on the ball's speed (constant velocity over ≤ 20 ms: drag
  changes a driver's speed by ~0.3 %, my estimate), so the spacing of the
  copies identifies their flashes without knowing frame timing. Cycle ≤ 64
  intervals (firmware `MAX_INTERVALS`), long against the ≤ 20 ms flight.
  The builder generates the codes by search and tests uniqueness in a unit
  test.
- **Firmware:** `RUN` already repeats an interval list cyclically with a
  fixed pulse width (`PULSES_FAST` / `MODE` / `ON_BITS` / `BAUD`), under the
  keepalive and `MAX_RUN_DUTY` (25 %; a 30 µs pulse every ~1.5 ms is ~2 %).
  The builder decides between reusing it and a clearer command (e.g.
  `PULSE_US`, intervals in µs); either way host-tested like `seq_schedule`.
  Trigger lines disarmed in `full` (cameras free-running).

### Analysis of a full swing

A batch over the few frames after impact (≤ ~3 frames per camera hold the
flight), not the period-by-period tracker:

1. Rest ball and impact as today, on free-running frames (the rest ball now
   gets several flashes per frame; the rest search must work on both kinds
   of frame).
2. Per camera and frame: every ball copy in the positive image against the
   frame before impact (crop round the expected path; Hough/contour; cone
   fit centre as today).
3. Order the copies along the path away from the rest ball; match them to
   flashes by the gap code (ratios of consecutive spacings), across the
   frame boundary; a camera's frame gap (~3 % of flashes) or an occlusion
   leaves one copy missing, which the code tolerates.
4. Pair the two cameras flash by flash (same flash ⇒ same instant), check
   by epipolar row and radius-for-range, triangulate.
5. One `ball_track` fit through all rays at their flash times, as today
   (launch values at closest approach to the rest ball); a wrong flash
   assignment shows as a residual blow-up and is rejected.
6. Spin: orientation per copy (`orientation_check` machinery on each copy
   crop, both cameras), `spin_fit` over all poses at their flash times, live
   (see "Measured spin live"). Unmarked or unreadable: the estimate, flagged
   as such.

### Slow balls in `full` (builder check, owner: "we can test slow balls in full swing mode but slow putts get smeired we tried that")

`sim_protocol.mode_for` sends every non-wedge club, and wedges from 44 yd,
to `full`: a 7-iron chip, a bump-and-run, a half swing or a topped ball get
the train. At 5–15 m/s the copies overlap into one smear (the owner saw this
with slow balls under free-running multi-flash; 2026-11-12 chips at 4 ms
were "an elongated double image"). Two measures *(my calls)*, both tested
before they count:
1. **Mode by distance for every club:** `short` for any club below
   `SHORT_GAME_MAX_YD` (today wedges only), so a 7-iron chip from 20 yd gets
   pattern 2.
2. **Slow departure → sparse train:** a slow ball stays in view ≥ 40 ms
   while frames arrive 11–20 ms late, so the host can react where it cannot
   for fast balls. When the first frames after impact show a slow ball
   (a merged smear, or a departure speed below the separation limit of the
   current gaps), the host switches the Teensy to one flash per frame
   period, cameras still free-running. Speed and launch are then measured
   from single images; spin pairs are ~8 ms apart, unambiguous up to
   ~3,600 rpm, estimated (and flagged) above. A fast ball never needs the
   switch: its flight is over before any reaction.
Acceptance: slow balls hit in `full` (chips, half swings, rolled balls)
measured like pattern 1 shots, or the measure is dropped and those balls
are not sent (never sent wrong).

### Measured spin live (owner: "i want to try the measured spin live")

Live spin from marks for `short` and `full`, in the same latency budget as
the rest of the shot (≤ 2.0 s requirement, 0.5 s goal). The owner on the
budget: "if calculation takes long i wonder why cause other lms can measure
it fast". Agreed: the work per shot is small (per copy a few marks matched
against 20 known sites in `ball_mark_map.json`, then one fit over ≤ ~20
poses). Today's mark reading (`ball_orientation`, `orientation_check`,
`spin_fit`) was built offline for accuracy and had never been timed, as
the first live analysis was 13–60 s before the fast-live restructuring and
compiled hot paths (`2026-12-01-fast-live-analysis-design.md`). First
timing (M1, fact 8): `orient_image` 0.34–0.44 s per image — `unwrap` 0.23 s
(of which `cv2.projectPoints` of the sphere grid 0.18 s), `identify` 0.14 s
(pose triads, `numpy.cross` in loops), `dark_mask` 0.07 s. ~20 poses would
be ~8 s; the 2 s budget needs ~10–20×. So:
- Phase 1 times the whole spin chain per stage (with `spin_fit`) on recorded
  shots and makes the mark reading fast first (precomputed or smaller
  projection grid, vectorised hypotheses, native code where it pays).
- Whatever stage is slow gets the fast-live treatment (crops only, work
  while the ball flies, native code in `sp1_vision/native/` where it pays).
- Live, spin is part of the shot, not a later message. The estimate is used
  only when there is nothing to measure (unmarked ball, marks unreadable,
  too few poses), flagged as estimated. A hard time cap stays as a safety
  net so a stuck analysis can never hold a shot, but it is not the plan.
- Marked vs unmarked: a pose counts only if its marks match the map
  (the factory print is dark at 850 nm too); too few matching poses ⇒
  estimate. A measured value must never be an estimate in disguise.

### Pitches in `short`

Pattern 2 gives 6 images only up to ~20 m/s; a 40-yd pitch is near that
(estimate). If the tests show pitches losing images, `short` may get a
speed split later; not in this design.

## Constraints

- Hardware exactly as in CLAUDE.md, no change (see Non-goals).
- Fixed gain 50, manual exposure set before streaming, never auto.
- Continuous reads into the ring buffer (no stale-frame issue); free-running
  adds 21 % frames (121 vs 100 fps) to decode — CPU budget on the Jetson
  to be checked.
- One recording-loading run at a time on the Jetson (6.8 GB).
- **Full swings cannot be hit indoors for now** (no garage, nothing to
  catch the ball; CLAUDE.md). Indoor validation: throws across the view
  onto a blanket (~10–15 m/s), chips, slow irons. Fast balls (drivers)
  stay unvalidated until a net or garage exists.

## Tests and acceptance

**Phase 0 — measurements, owner at the mat (one evening):**
- M1: static ball, free-running 8 ms, pulses 10/20/30/50 µs, room lights on
  and off: ball minus surround and background noise per pulse → pulse width.
  **Done 2026-12-06 with room lights on (fact 8): passed, 30 µs.** Lights
  off not run (not needed: lights on is the harder case).
- M2: beam vertical coverage: ball at heights 0–40 cm along the path → the
  usable flight window for 25–30° launch.
- M3: thrown ball with a slow code variant (gaps suited to 10–15 m/s):
  copies per frame, matching to flashes, stereo per flash.
- M4: thrown marked ball: marks legible on copies, orientation per copy.
Gates *(my calls)*:
- M1 passes when a pulse ≤ 30 µs gives ball minus surround ≥ +30 grey with
  the room lights on (+34 at 20 µs was "clearly" visible at 0.5 ms). On a
  fail: the shortest pulse that passes (speed/launch kept, spin limited to
  slower clubs). If it passes only at ≤ 4 ms exposure, `full` falls back to
  approach 3.
- M2 passes when a 25–30° launch stays in the beam for ≥ 6 flashes. On a
  fail wedges get fewer images; re-aiming the existing arrays (it does not
  touch the cameras) only if the owner agrees.

**Order:** what does not depend on Phase 0 goes ahead at once: putts on the
same edge, pattern switching and re-arming in `live_capture` / `live_shots`,
the firmware train with host tests, the code generator, copy detection
developed on M3 recordings.

**Phase 1 — offline:** recording support for the full pattern
(`strobe_shot`), the analysis above as a tool and in the replay judge.
Acceptance on indoor throws/chips/slow irons: ≥ 6 stereo images in ≥ 90 %
of shots in view; every accepted shot's flash assignment self-consistent;
launch values judged as in part 4 (2 % speed, 1° launch, 1.5° direction)
against per-flash triangulated centres; marked throws: spin rate from the
first and second half of the copies within 5 % *(my call)*.

Phase 1 also times the spin chain per stage on the Jetson (recorded marked
chips and throws) and tests slow balls in `full`.

**Phase 2 — live:** pattern switching in `live_capture`, the full-mode
analysis in the fast path, putts on the same-edge pattern, the slow-ball
switch, measured spin for `short` and `full`. Acceptance: putts ≥ 13/17 and
chips ≥ 9/10 as on 2026-12-04, full-mode shots sent ≤ 2.0 s with spin
included, marked chips with measured spin, nothing sent during ball
handling, no shot lost that was in view.

## Left to the builder

Code construction and levels; whether to extend `RUN` or add a command;
copy detection method; how the batch analysis reuses `fast_track` /
`fast_analysis`; CPU budget measures; the exact recording format beyond the
`pattern` field; order of work inside each phase.

## Open

- Whether GSPro's 201 carries the club code reliably (Golfinator does).
