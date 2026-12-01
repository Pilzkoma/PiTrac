# Fast live analysis: the shot in the simulator within a second — design

Date: 2026-12-01. Owner decisions in this conversation; calls left to me are
marked *(my call)*. Follows `2026-11-30-live-shots-design.md` (branch
`live-shots`, not merged), whose live chain works end to end but sends a shot
**13–60 s** after the hit on the Jetson.

## Intent

The owner, on seeing those numbers: "eine minute auf den shot zu warten ist
ein no go. das ruiniert jede simulator experience!" The live chain exists;
this project makes it fast enough to play, without giving up what the
measurement does better than PiTrac (stereo depth, a fit through many
points, outlier rejection).

Why it is slow today, measured: the live analysis is `strobe_spin`'s offline
method on a shorter window. It decodes every frame of the window, builds a
full-frame difference image, searches every whole frame for circles, and
then picks the ball out of all candidates with a consensus search of 600
two-ray hypotheses × 121 launch times × 2 models — a fixed ~5 s on the
Jetson however few candidates there are. All of it starts only after the
window has ended. A rejected impact (ball put down, feet, club) runs the same
search through clutter and costs up to minutes.

For comparison, PiTrac (Pi 5, one multi-exposure image per shot, C++): ~5 s in
May 2024, "below 100 ms for full processing" per a collaborator in April 2026
(GitHub PiTracLM/PiTrac issue #1).

## The spike that decided the approach (2026-12-01)

Throwaway script (`spike_track.py`, scratch, not committed) on
`~/recordings/2026-11-29_chips` (14 detected impacts: 10 chips sent live, 4
rejections), on the Jetson:

| | live today (0.25 s window) | crops, association unchanged | tracked hits only, 60 hypotheses |
|---|---|---|---|
| compute after the impact, chips | 13–28 s | 5.3–7.9 s | 1.0–1.5 s |
| compute, rejections | 15–88 s | 6–52 s | 1.0–5.5 s |
| same verdict as live | – | 14 / 14 | 12 / 14 |
| values against live | – | speed ≤ 0.7 %, VLA ≤ 0.3°, HLA ≤ 0.4° (one 1.3°) | similar, one HLA 1.3° |

What it showed:
- Searching only a crop round the predicted ball position costs ~0.5 s for a
  whole chip (decode 0.10–0.15 s, positive 0.25 s, Hough 0.12 s) — and live
  that work happens while the ball flies.
- The chip leaves the IR beam 100–140 ms after the impact; the tracker notices
  and the window ends there instead of at a fixed 0.25 s.
- Association is the remaining cost (0.35 s with 60 hypotheses, ~5 s with
  600), then cone centres 0.2–0.4 s; trajectory 0.04 s, launch 0.01 s.
- The weakness: the spike tracked each camera on its own; in 2 of 14 chips one
  camera's tracker locked onto something else (club or a static object), and
  with only its hits those chips were lost.
- Building the difference reference (1.1 s) and refining the rest ball
  (3–7 s on the Jetson, `rest_ball.rest_position`) need only frames from
  before the impact. Today the live service runs the rest refinement **after**
  the impact (final review I8), i.e. inside the latency.

## Success, in the owner's numbers

- Hit to the shot sent: **≤ 2 s acceptable, ≤ 0.5 s the goal** (from the
  live-shots design, unchanged).
- Measurement unchanged: the fast analysis must reproduce the reference
  analysis within acceptance 1's limits.

## Goals

1. Chips: impact → shot request on the socket **≤ 0.5 s** on the Jetson
   (target), **≤ 2.0 s for every sendable shot** (requirement).
2. Putts: the same requirement; the target is the observation time a putt
   needs plus ≤ 0.3 s. Very slow putts (0.4 m/s) need ~0.5–0.6 s of travel for
   speed within 1 % (2026-12-01 putt-window replays: 0.4 s failed 3 of 7 by
   1.4–5 %, 0.6 s passed) — physics, not compute.
3. Rejections (no shot) decided **≤ 0.5 s** after the impact candidate, so
   the unit is ready again at once and never blind for minutes.
4. Same verdicts and values as the reference analysis (acceptance below).

## Non-goals

- **Measured spin.** Flights are sent with the estimated spin
  (`shot_message`, 230 rpm per m/s), marked "≈" on the dashboard. Owner
  2026-11-30: "1 ist okay wenn wir die spin auswertung nochmal angehen und
  verbessern" — the spin analysis is its own later project (it must also get
  more chips measured: 3 of 10 today). The recording keeps everything needed
  to measure it offline.
- Full swings (separate topic; the ball leaves the view in a few frames, and
  the crop tracker's first-frame search would have to cover that).
- C++ or GPU, unless measurement shows a stage cannot meet the budget in
  Python (stage 3 below).
- Changing capture, firmware, flash pattern or calibration.

## Anti-goals (a failure even if it technically works)

- Faster but measuring differently: a shot whose speed or angles move outside
  acceptance 1's limits against the reference is a failure, however fast.
- A phantom shot sent (ball put down, nudged, covered by a foot or the club
  at address).
- The reference analysis (`strobe_spin`, `live_replay --compare`) bent to
  fit the fast one. It stays the yardstick.

## Approaches

Laid out to the owner on 2026-12-01; **A chosen** ("a").

- **A. Track the ball in both cameras together, frame pair by frame pair,
  while it flies** (chosen). A circle counts only when both images agree on
  one place in space that fits the path so far; the next position is
  predicted from the path and projected into both images to set the crops;
  at the end a direct fit of the tracked rays replaces the hypothesis search.
  Expected 0.3–0.5 s for chips. Cost: new tracker code, hardest in the first
  frames where club and ball are close.
- **B. Adopt the spike as it is** (each camera tracked alone, crop candidates
  into the existing association with fewer hypotheses). Least new code,
  ~1–1.5 s, but the association stays the bottleneck and 0.5 s is out of
  reach; whether all chips survive in that combination is untested.
- **C. Port the existing analysis to C++/GPU.** Dropped: it would still
  search every whole frame and wait for the window to end; the spike showed
  that is where the time goes, not the language.

Built in stages so the first already meets ≤ 2 s *(owner agreed)*:
1. Stereo tracker and direct fit, run on recordings, judged against all
   replays (chips, fast putts, slow putts).
2. Into the live service, frame pair by frame pair during the flight, with
   early rejection and the pre-impact work moved before the impact.
3. Only where measurement demands it: single stages in C++.

## Architecture

### What stays

Everything downstream of "which circles are the ball" is the reference's own
code and stays unchanged: `sphere_fit.refine_ball_cone` (cone centres),
`strobe_spin.trajectory` (fit, leave-one-out peel, R20/R21),
`strobe_spin.launch_track` + `ball_track.launch` (launch read at the start,
rolling chord), `strobe_spin.shot_rejection` (the shot gate),
`shot_message` (what is sent), the frozen part-4 constants. Capture, ring
buffer, sim link, state machine, recordings, dashboard: unchanged except
where named below.

### The stereo tracker (new) — what must hold, not how

Input: the frame pairs from the impact candidate on, in arrival order, one
period at a time; the rest ball (refined position, its pixel position and
expected radius in each camera); the difference reference; the shot mode.
Output per period: the circle in each camera that is the ball (or none), and
a verdict when tracking ends: a track (its circles), or "no shot" with a
reason.

- **Both cameras decide together.** A candidate pair is the ball only if it
  is consistent in space (the `ball_pair` constraints: in the measurement
  volume for a ball in flight, reprojection, both radii matching the range)
  and with the path so far. Neither camera's tracker may run off on its own:
  that is exactly the spike's 2-of-14 failure.
- **The two images of a period are not simultaneous.** Each camera's image
  instant is `shot_times.frame_time_s(k, cam, info)` (offset trigger: cam2's
  flash ~1 ms after cam1's). A ball at 5 m/s moves ~5 mm between them, a fast
  one much more, so triangulating the two circles as one instant is biased.
  Gating must allow for that (compare each image with the predicted path at
  its own instant, or widen the stereo gate by the expected motion); the fit
  at the end uses per-camera rays at their own instants as the reference
  does.
- **Crops from the prediction.** Before the ball is found, the search covers
  the region round the rest ball the ball can reach by then at the mode's
  plausible top speed; once found, the crop follows the predicted path with a
  margin from its uncertainty. The difference image and Hough run on the crop
  only (the spike's `CropRef`: the two-image reference model fitted in the
  crop). Hough parameters as `frame_analysis.ball_candidates`.
- **The first point must have left the rest spot** (at least a ball radius,
  moving away). Club and feet near the ball at impact are the main source of
  wrong first points; the stereo size check is the main defence.
- **Tracking ends** when the ball is lost (a few periods without a consistent
  pair after it was tracked), leaves both images, or the mode's cap is
  reached: putt **0.6 s**, short / full **0.25 s** after the impact (the
  live-shots windows, putt raised to the value the 2026-11-27c replays
  passed). *(my call: caps, not a speed-settled criterion; simpler to prove,
  and a chip ends on loss at ~0.12 s anyway.)*
- **No shot, early**: no consistent ball leaving the rest spot within the
  mode's start window after the impact candidate — **putt 0.15 s, short /
  full 0.06 s** *(my call, builder check: a 0.4 m/s putt needs ~53 ms just to
  move one ball radius, so one window for all modes would reject the slowest
  putts)* — or the ball back at its rest spot (`ImpactWatch.still_there`), or
  the track lost before `strobe_spin.MIN_TRACK_OBS` images. The builder may
  lower the "left the rest spot" distance for putts if the slow putts need
  it; the stereo checks stay.

### Direct fit (replaces `ball_track.associate` on the live path)

The tracked circles become rays (cone centres, refined as each circle is
accepted — during the flight), the model is chosen from the tracked points
(`ball_track.choose_model`, flight vs rolling, and the landing cut the
association applies to flights), and `strobe_spin.trajectory` fits them.
The association's job — finding the ball among clutter — is done by the
tracker. *(my call: if the direct fit turns out to need a residual outlier
search, a small consensus over the tracked rays only is allowed; the spike's
60-hypothesis association over tracked hits cost 0.35 s.)*

### Live service changes

- **Start on the first "gone" frame.** `ImpactWatch` today reports the
  impact after the spot has been gone for `GONE_HOLD_S` = 0.15 s. The tracker
  starts at the first gone frame instead (that frame's time is the impact
  candidate, the same instant `find_impacts` reports as `gone_since`); the
  ball leaving is its own confirmation. A gone spot with no ball leaving is
  not a shot: nothing is sent, the cameras stay armed, and the service goes
  on watching the rest spot; the next candidate needs the spot to show the
  ball again and then go. *(my call, builder check: a shot struck while the
  spot stays covered is not searched for — continuous searching would cost a
  core for a case the setup makes unlikely: the unit sits beside the ball,
  so the club at address is next to the ball in the images, not over it.
  Acceptance 2 shows whether it happens; if it does, it becomes its own
  fix.)* `rest_lost` keeps its meaning (the parent design's "ball gone →
  armed" when the ball is really gone).
- **Pre-impact work before the impact, and "ball ready" waits for it.**
  Once the rest ball is stable, a worker refines it (`rest_ball` cone fits)
  and builds the difference reference; "ball ready" (LED, `ball_detected`)
  is signalled only when the first refinement is done, and while the ball
  stays ready the worker keeps both current (reference about once per
  second; the refinement when the rest ball has moved or is older than a few
  seconds). The shot uses the newest pair finished before the impact.
  *(my call, builder check: today the refinement takes 3–7 s on the Jetson
  with up to 40 frames per camera, run after the impact. It must finish
  within ~1 s of the rest ball being stable so the player does not wait
  noticeably — the stable-rest rule already takes ~1.5 s. If 40 frames
  cannot, the fast path uses fewer; acceptance 1 then shows whether that
  costs accuracy, because the reference keeps its own refinement, see
  Replay. Sending on the coarse rest is not allowed: without the refined
  rest the rolling chord is off, and putt direction moved by degrees on
  2026-11-27c.)*
  `still_there` and a rest ball that moved since the last refinement keep
  their meaning: a moved ball means "not ready" again (existing
  `rest_lost`).
- **Frame pairs processed as they arrive** during the flight, not after the
  window. The cameras are disarmed after tracking ends, as today after the
  window.
- **Sent, then recorded.** The shot request goes out as soon as the fit and
  the gate are done; the recording (as today, now with the tracker's circles
  and per-stage timing) is written afterwards.

### Replay

`live_replay` gets the fast path (*my call: a `--fast` switch, the current
path kept until the fast one is accepted*). Its latency is measured as live
would see it: frames are released at their recorded arrival times
(+ `FRAME_LATENCY_S`), processing is timed, and latency = when the shot
request would be written − the impact (ball leaving the spot). Acceptance
compares with the reference analysis on its full 0.6 s window, as today.

*(my calls, builder check:)*
- The fast path runs as live would: its own pre-impact rest refinement and
  reference (built from frames before the candidate the way the live worker
  would have them), its own candidates from the first gone frame. The
  reference keeps its own rest, refined at its impact as `live_replay` does
  today — so an error caused by the fast path's older or cheaper rest shows
  up in the comparison instead of being shared.
- Matching: reference impacts come from today's replay loop (`RestWatch`,
  `ImpactWatch` with the hold). Each is matched to the fast candidate whose
  time is within 20 ms of it (both are the first gone frame). Fast
  candidates with no reference impact (flickers, a passing foot — the fast
  path sees them because it does not wait 0.15 s) are fine if they are not
  sendable; a sendable one is a phantom and fails.

## Acceptance

1. **Replays** on the Jetson, `live_replay --fast --compare`, recordings
   `2026-11-29_chips`, `2026-11-29_putts_fast`, `2026-11-27c_putts`:
   - same verdict as the reference for every reference impact (sendable or
     not), matched as in Replay; no sendable fast candidate without a
     reference impact;
   - for sendable shots speed within 1 %, launch angle and direction within
     0.5° (acceptance 1's limits); spin is not compared (always estimated
     for flights, 0 for rolling);
   - latency per sendable chip ≤ 0.5 s target, every sendable shot ≤ 2.0 s;
     early rejections (nothing left the spot, ball back at the spot, track
     lost early) decided ≤ 0.5 s after the candidate; a track followed to the
     cap and then refused by the shot gate is decided like a shot (cap +
     ≤ 0.3 s) *(my call, builder check)*.
2. **Live, Golfinator** (the live-shots plan's pending Task 12, run with the
   fast path): 10 putts, 10 chips; all arrive, latency per shot from
   `timing.json` within goal 1/2; 5 minutes of handling the ball, zero shots
   sent; kill while armed leaves cameras and strobe safe.
3. **Muni Golf**: a few shots arrive (as live-shots acceptance 4b).

## Branches *(my call)*

New branch `fast-live` from `live-shots`. The live-shots plan's Task 6
bookkeeping (replay results file) is finished first; its Task 12 (live
acceptance) is done with the fast path, since accepting a 60 s latency live
is pointless. Both branches are merged together after acceptance 2, with the
owner's approval.

## What is left to the builder

- The tracker's internals: prediction model, crop sizes, gates and their
  values (within the constraints above), how a seed point is formed before
  there is a path.
- Module layout (e.g. a tracker module, a fast-analysis module, the live
  service and replay wiring), and where the per-frame work runs (main
  process or worker; the main loop must keep up with 100 fps per camera).
- How the reference and rest refinement are kept current in the worker pool.
- The recording's extra fields.

## Projects after this one

1. Measured spin, fast and for more chips (orientation per image during the
   flight is the obvious shape).
2. Full swings: first-frame search over the whole possible path, several
   flashes per frame.
3. C++ for any stage measurement shows over budget.
