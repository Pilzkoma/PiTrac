# Live shots: putts and chips into the simulator — design

Date: 2026-11-30. Owner decisions in this conversation; calls left to me are
marked *(my call)*. Part 2 of the flash patterns (parent:
`2026-11-29-shot-mode-design.md`), cut to what makes putts and chips playable.

## Intent

Until now every measurement has been offline: `strobe_shot` records a window,
`strobe_spin` analyses the folder afterwards and prints a table. The owner wants
to **play**: hit a putt or a chip and see it in the simulator (Golfinator now,
GSPro later). Part 2 is not finished by this, but it pauses here: "ich würde
Teil 2 nicht fertig nennen aber vorerst unterbrechen, wenn chips und putts im
simulator ankamen." Full swings are a topic of their own (no garage, nothing to
hit into).

This is the first **live chain**: armed → ball ready → shot detected →
analysed → sent → armed again. The flash pattern per shot mode is the small
part of it; the pattern needed exists already (and after the builder check one
pattern serves putts and chips, see "Live service").

## Success, in the owner's numbers

- Hit to the shot showing in the simulator: **≤ 2 s acceptable, ≤ 0.5 s the
  goal**, "alles drüber ist zu langsam".
- Putts and chips arrive; chips with spin.

Measured today on the Jetson (2026-11-30, `2026-11-29_chips`, shot 12, cProfile):
one chip costs **~17–23 s** (window positive images 4.2 s, rest ball 2.1 s,
trajectory association 6.1 s, orientation of 14 images 3.4 s, cone centres of
97 images 2.6 s, Hough candidates 1.7 s). Almost everything scales with the
frames processed: 62 full frames per camera (0.6 s) where a chip leaves the IR
beam after ~0.1 s.

Quality measured on the same recording: of 11 real chips, 3 got a spin
(905 / 1188 / 1066 rpm at 4.1 / 4.6 / 5.0 m/s), 7 "no pair pins the rate",
1 rejected on centres; 15 of 26 detected "impacts" were the ball being put down
or handled, each costing up to 150 s before rejection.

## Goals

1. A live service on the Jetson that, while the simulator is ready, keeps the
   strobe running in the shot mode's pattern, recognises the ball at rest, detects
   the shot, analyses it and sends it — **≤ 2 s from impact to the shot message
   leaving the Jetson**, for putts and chips.
2. Chips: measured spin when the analysis gives one; otherwise an **estimated
   spin**, marked as estimated in the database and on the dashboard (owner: "1 ist
   okay wenn wir die spin auswertung nochmal angehen").
3. Ball ready visible: power LED slow blink, and the simulator told
   (`LaunchMonitorBallDetected` in the heartbeat).
4. Every analysed shot stored as a short recording (≈1 s around the impact, both
   cameras, raw JPEGs + `trigger.json` + the result JSON), so projects 2 and 3
   below can work on real play.

## Non-goals

- Full swings measured. In `full` mode the unit arms as for `short` *(my call)*;
  a shot whose analysis passes its gates is sent, otherwise nothing is sent and
  the dashboard says "nicht gemessen". No multi-flash pattern.
- Improving the spin share (project 2, next) and speed beyond 2 s (project 3,
  after). This design only must not block them.
- Putt spin: not measured, not used (owner 2026-11-29). Putts are sent with
  spin 0 *(my call: the simulator rolls putts itself)*.
- The dashboard's setup and calibration pages during a session: they show
  "Kameras belegt" instead of competing for the cameras.
- `pitrac_lm` in the live path. It does not run while playing (below).

## Anti-goals (a failure even if it technically works)

- **A shot that was never hit arrives in the simulator** — the ball being put
  down, nudged, picked up, a club waggle, a foot. Worse than a missed shot.
- A frame lost during analysis that silently shifts a time (CLAUDE.md "the
  driver holds a frame back"; Review Focus of part 4 "a dropped frame").
- The cameras ever on auto exposure (CLAUDE.md "Capture: never auto exposure").
- The strobe left running when the host dies (LED protection).
- A shot that cannot be sent blocks the next one.

## Approaches

Considered (owner picked C, "a weil ich jetzt schon erfolg sehen will und dann
verbessern wir wo es nur geht die performance"):

- **A. The existing Python chain, live and fast.** Ring buffer in memory, rest
  ball computed while the ball waits, analysis only on the frames that matter, in
  crops, the association vectorised, orientation on the 6 cores. Keeps everything
  accepted in parts 3–4. ≤ 2 s realistic; 0.5 s unlikely at first (waiting for
  the ball to leave the view is already 0.15–0.2 s).
- **B. Port the analysis to C++ in `pitrac_lm` with CUDA OpenCV.** 0.5 s
  reachable, `pitrac_lm` already holds the simulator connection; but ball_track,
  spin_fit, mark detection and the cone fit are rewritten and re-accepted —
  weeks before the first chip arrives.
- **C. A now, B later for whatever is still slow.** ← chosen.
- Rejected: send speed and angles first and spin later — the simulator takes one
  message per shot.

## Architecture

Two processes on the Jetson, both systemd services:

```
 Golfinator / GSPro  <──TCP 921──>  sim link (sp4_gspro, Python)
                                      │  state file: connected, ready, mode, handed
                                      │  Unix socket: shots in, replies out,
                                      │               ball-detected flag in
                                      ▼
                                   live shots (sp1_vision, Python)
                                      │  cameras (V4L2, trigger mode, manual exposure)
                                      │  Teensy (serial: SEQ / TRIG_RUN / STOP)
                                      │  LED (jetsonlm-led)
                                      ▼
                                   ~/shots/<date>/<time>/   SQLite (shot_db)
```

### Sim link (the simulator connection moves to Python) *(my call)*

`pitrac_lm` has no mode that holds only the simulator connection: every mode
opens cameras, and the live service needs both. So the connection moves to
Python, built from `sp4_gspro/shot_receiver.py`, which already forwards shots
over TCP and logs to SQLite for the dashboard:

- **Persistent connection** to the simulator with a reader thread (today the
  receiver connects on send and reads one reply). Reconnects every 2 s like
  `pitrac_lm`'s heartbeat timer; heartbeats with `LaunchMonitorIsReady` and
  `LaunchMonitorBallDetected` (the flag set by the live service).
- **Code 201** parsed as `shot_mode.cpp` does (the C++ Boost tests are the
  reference: glued messages, last 201 wins, missing fields), the same rule
  (`PT` → putt; `PW/GW/SW/LW` under 44 yd or no distance → short; else full; no
  player info → full), raw 201s still logged to `~/.jetsonlm/player_info.log`.
- **State file** `/tmp/jetson_lm_shot_mode.json`, same format and fallbacks as
  today plus `ready` (below), so `sp1_vision/shot_mode.read_shot_mode()`, the
  dashboard pill and `trigger.json` keep working; the writer's pid check stays.
- **Shots in** over the existing Unix socket protocol (`/tmp/jetson_lm.sock`,
  newline JSON, reply with status and simulator code); the live service is the
  client `pitrac_lm` was meant to be.
- `pitrac_lm` stays in the tree, not started by any service while playing. Its
  `shot_mode.cpp` stays as the tested reference.

### "Simulator ready" (owner: armed only when the simulator is ready)

The simulator sends nothing about its state today, only 200 (shot received) and
201 (player info). Owner's rule: "scharf, wenn auch die sim software ready ist.
liegt dort also der ball ist sie scharf".

- **Golfinator** gets a small change, built and tested as part of this plan
  (repo `E:\UnrealProjects\Golfinator`, as the shot-mode branch was): when a ball
  is placed for the next shot it sends a 201 whose `Player` object carries
  **`"BallReady": true`**, even when nothing else changed *(my call)*. Golfinator
  already sends 201 on connect and on every player-info change, including a club
  change while its ball is still in flight; those carry no `BallReady` and do
  not arm. The link sets `ready = true` on a 201 with `BallReady`, and
  `ready = false` when it sends a shot or the connection drops.
- **Muni Golf** (owner 2026-11-30: installed, free; GSPro costs money - it is
  the second acceptance target). Found in its binary
  (`MuniGolf-Win64-Shipping.exe`, `UOpenConnectServerSubsystem`): an Open
  Connect **server**, port `OpenConnectPort` (default **9210**, shown in the
  game), one active client (a second connection waits as "pending"). It sends
  `{"Code":201,"Message":"Muni Golf Player Information","Player":{"Handed",
  "Club","Surface","DistanceToTarget":<int yd>}}` on connect and from
  `UGolfClubManagerComponent::OnActivePlayerSetup`, i.e. **whenever the next
  shot is set up** (ball location, distance to pin, shot number), with
  identical 201s suppressed within a few seconds; it answers shots with
  `{"Code":200,"Message":"Shot received successfully"}`; it **ignores** shots
  with speed 0, shots while its own `ShotInProgress` is true and shots of a
  holed player; it parses `IsHeartBeat`, `LaunchMonitorIsReady`,
  `LaunchMonitorBallDetected`. Its own senders write `"Backspin"` where
  GSPro's documentation writes `"BackSpin"`; the link sends both keys
  *(my call: which one Muni reads is unknown, an extra key is harmless)*.
  Its club codes are unverified: the raw 201 log of the first session shows
  them; `Surface` is logged and kept in the state file.
- **The ready rule, all simulators** *(my call)*: `ready = true` on a 201 with
  `BallReady: true`; on a connection that has never sent a `BallReady` key
  (Muni, GSPro), on **every** 201 - for Muni that is exactly "next shot set
  up"; and as a last fallback, `READY_AFTER_S` after a 200 when no 201
  followed (start value 8 s; GSPro until its log shows more, OpenShotGolf).
  `ready = false` when a shot is sent or the connection drops.
- Ports: Golfinator and GSPro 921, Muni 9210; the link takes `--port`.
- Golfinator refuses shots under `MinSpeedMph = 1.0` (0.45 m/s,
  `OpenConnect.h`); slow putts here launched at 0.39–0.62 m/s (2026-11-27c).
  Lowered to 0.5 mph in the same Golfinator change *(my call: the Jetson's own
  gate is 0.3 m/s = 0.67 mph; a refused shot counts as not arrived)*.

### Live service, state machine

| state | strobe / trigger | LED | leaves when |
|---|---|---|---|
| **offline** (no simulator) | off, cameras released | on | link `connected` → **idle** |
| **idle** (simulator not ready) | off, cameras open, manual exposure | on | `ready` → **armed** |
| **armed** (no ball) | running in the mode's pattern | on | rest ball stable in both cameras → **ball ready** |
| **ball ready** | running | slow blink, `BallDetected` true | impact → **analysing**; ball gone without impact → **armed** |
| **analysing** | stopped once the flight window is captured | fast blink | result sent (or refused) → **idle** |

- Cameras stay open from **idle** on, so arming costs no camera start (the
  modules USB-autosuspend when closed, CLAUDE.md). On **offline** they are
  released.
- **One pattern for every mode** *(my call, after the builder check)*: the
  offset schedule of part 3 (`strobe_shot --trigger --offset-us 1000`: cam2's
  edge 1 ms after cam1's, each camera its own flash 0.9 ms after its edge),
  0.5 ms exposure, gain 50, gamma 72 as `strobe_shot --trigger`. The putt
  references (`2026-11-27c_putts`) were recorded this way and pass part 4, so
  the acceptance covers what runs; a mode change needs no re-arm; a lofted ball
  in putt mode can still get a spin. A simultaneous putt pattern was considered
  and dropped: it buys nothing the ray fit needs. In this project the mode
  therefore changes what is **sent** (below), not how the unit records; per-mode
  patterns come with full swings.
- **Ball ready**: the rest ball found and stable over ≥ `READY_STABLE_S`
  (start 0.5 s) in both cameras, then refined by `rest_ball.rest_position` (cone
  fits) in the background while the ball waits, so the launch's start point costs
  nothing after the hit. Re-refined if the ball moves.
- **Shot detection only from ball ready.** Putting the ball down, nudging it,
  picking it up happen in **armed** or end **ball ready** without a launch; the
  analysis's own gates (launch speed, centre share, a track from the rest ball)
  remain as the second line. A ball that disappears without a track is "ball gone"
  → **armed**, never a shot.
- **Analysing**: the flight window is captured, the strobe stops, the analysis
  runs, the shot is sent, the recording stored, then **idle** until the simulator
  is ready again.

### Strobe safety *(my call)*

`RUN` / `TRIG_RUN` / `SEQ_RUN` stop after `max_ms` (cap 10 min) to protect the
LEDs when the host dies. A ball may lie ready longer than that. Firmware v0.5
adds a **host keepalive** instead of relying on the cap for live use: while a run
was started with keepalive, the Teensy stops if no `KEEP` line arrives within
`KEEPALIVE_MS` (start 2000). The duty guard (≤ 25 %) and all other guards stay;
putt pattern 1 %, offset pattern 2 % duty. Host test in
`Hardware/teensy_strobe/host_test/` as for v0.4.

### Fast analysis (approach A) — what must hold, not how

The live analysis is `strobe_spin.analyse_shot`'s method (association over cone
rays, flight/rolling model choice, launch from the rest ball, spin over
corroborated poses, `spin_fit` refusals, part-4 constants frozen) applied to a
**live window**:

- Frames from a ring buffer in memory (raw JPEGs, ≥ 2 s per camera; ~12 MB/s for
  both), decoded only when needed. Capture never stalls while analysing (the
  capture threads keep reading; analysis in worker processes, *builder's call*
  how — the GIL makes threads alone unlikely to hold 2 × 100 fps).
- The window after impact ends when the ball has left the view or the beam, or
  at most `LIVE_FLIGHT_S` (today offline `FLIGHT_S` = 0.6 s). Start values
  0.25 s for flights and 0.4 s for rolling balls *(my call: the rolling fit's
  slide/roll switch and free-of-plane fit need periods)*. The reference for
  acceptance 1 is `strobe_spin` unchanged, with its 0.6 s window. **If a shorter
  window misses the tolerance, the window grows, not the tolerance**, as long as
  acceptance 2 holds; if both cannot hold, stop and report.
- Work on crops around the expected path instead of full frames where the result
  does not change (positives, candidates, cone fits). The positive reference comes
  from the ball-ready frames.
- Orientation (chips only) in parallel; association vectorised.
- The order and how are the builder's; the acceptance below is the judge.

### What is sent

GSPro Open Connect v1 ball data as `shot_receiver` sends today (mph, degrees,
rpm): `Speed`, `VLA` (launch angle), `HLA` (direction), `TotalSpin`, `SpinAxis`,
`BackSpin`, `SideSpin`; `Units: Yards`.

Spin follows the **fitted model**, not the mode *(my call)*:

- **Rolling track** (any mode: putts, a bump-and-run that comes back rolling):
  spin 0, `spin_source = none`. The ball is on the ground; the simulator rolls
  it.
- **Flight track with a measured spin**: from `spin_components` (total, axis
  tilt, backspin, sidespin), `measured`.
- **Flight track without one** (any mode, a lofted ball in putt mode included):
  backspin `EST_RPM_PER_MPS` × ball speed, axis 0, `estimated`. Start value 230
  rpm per m/s, the mean of the three measured chips above *(my call: our own
  chips rather than a textbook curve; refit when project 2 has more)*. Clipped
  to `EST_MAX_RPM` = 10000, below Golfinator's 15000 limit (matters only for
  fast throws or a full swing).
- `spin_source` = `measured` / `estimated` / `none` stored with the shot in
  `shot_db` and shown on the dashboard (the stats page marks estimated spins).
- Direction: `HLA` = `ball_track.launch`'s `direction_deg` + `HLA_OFFSET_DEG`.
  `direction_deg` is already "right of the direction of travel, seen from behind
  the ball", so handedness changes nothing. Its zero is camera 1's X axis on the
  floor: the unit is assumed square to the target line, as the setup page
  assumes. `HLA_OFFSET_DEG` starts at 0 *(my call: the tape measured −0.78° on
  2026-11-27c, inside the putt scatter; no yaw alignment step in this project)*.
  Check against Golfinator with one deliberate push each way.

### Recordings

Each analysed shot (sent or refused) → `~/shots/YYYY-MM-DD/HHMMSS_<mode>/`:
`raw/cam1|cam2/t<time>.jpg` as `strobe_shot.save_raw`, `trigger.json` as
`strobe_shot.trigger_info` (with mode and gain), `result.json` as
`strobe_spin.result_json`, plus the timing of each stage. Written after the shot
is sent, never before. So `strobe_spin` can re-analyse any played shot offline.
Disk housekeeping: keep the newest `MAX_SHOT_RECORDINGS` (start 2000, ~30 GB at
15 MB) *(my call)*.

## Acceptance

1. **Same answers as offline.** The live analysis run on the stored recordings
   `2026-11-29_chips`, `2026-11-29_putts_fast` and `2026-11-27c_putts` (fed frame
   by frame as if live): every shot `strobe_spin` sends a result for gets the
   same verdict; speed within 1 %, launch angle and direction within 0.5°, spin
   within 3 % where both measure one. Shots `strobe_spin` rejects are not sent.
2. **Time.** On the Jetson, impact (the first frame the ball has left the rest
   sphere) to the shot message written to the socket: **≤ 2 s for every shot** in
   acceptance 1 and in the live session below; median and max reported per stage.
3. **No phantom shots.** A 5-minute armed session of putting the ball down,
   nudging it, picking it up, waggling, walking past: **zero shots sent**.
4. **Live with Golfinator.** The owner plays 10 putts and 10 chips: all 20
   arrive in Golfinator; LED and "ball detected" follow the ball; estimated spins
   are marked on the dashboard; each shot has its recording.
4b. **Live with Muni Golf** (port 9210): 5 putts and 5 chips arrive; the unit
   arms on Muni's 201 for each new shot; the raw log shows Muni's club codes,
   and the shot-mode rule is checked against them (a code it does not know
   is reported, not guessed).
5. Strobe: killing the live service while armed stops the strobe within
   `KEEPALIVE_MS` (firmware host test + one live check).

## What is left to the builder

- Module and process layout of the live service, the ring buffer, the worker
  pool, how capture and analysis share frames.
- How the analysis is made fast (crops, early stop, vectorising, parallelism)
  as long as acceptance 1 holds.
- The impact trigger on the ball-ready ROI (what counts as the ball leaving the
  rest sphere), as long as acceptance 3 holds.
- Socket messages for the ball-detected flag and the link's state file fields
  beyond `ready`.
- The dashboard's display of the live state and of estimated spins; the
  "Kameras belegt" message.
- systemd units (the live service replaces nothing; `jetson-lm-receiver` becomes
  the sim link), and the order they start in.

## Projects after this one

2. **More chips with measured spin.** Why 7 of 11 chips had no 1 ms pair with
   corroborated poses in both cameras; on the recordings this project stores.
3. **Speed toward 0.5 s.** Profile the live chain; move the measured hot spots
   (likely orientation and the cone fit) to C++/CUDA where it pays.
4. Full swings (own topic): ball placed toward or beyond the camera facing away
   from the target (owner: so it is in view longer), multi-flash patterns, longer
   exposure.
