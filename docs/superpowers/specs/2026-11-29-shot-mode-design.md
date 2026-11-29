# Shot mode from the simulator (part 1 of the flash patterns) — design

Date: 2026-11-29. Owner decisions in this conversation; calls left to me are
marked *(my call)*.

## Intent

The launch monitor will use a different flash pattern per kind of shot
(part 2, not this document): a single flash per frame for putts and for
short-game shots, several flashes per frame for full swings, where at
40-70 m/s one flash per 10 ms frame leaves only 0-2 ball images in view.
The launch monitor cannot tell the kind of shot from the ball before it is
hit, so it takes it from the simulator, which knows the selected club and
where the ball lies. Part 1 carries that information from the simulator to
the launch monitor, turns it into a **shot mode** and makes it visible; it
changes no capture yet.

## Goals

- The launch monitor process that holds the simulator connection keeps the
  simulator's latest player information
  (handedness, club, distance to the target) and derives the shot mode
  `putt`, `short` or `full` from it by one rule (below).
- Golfinator sends that information with the real club and the distance.
- The dashboard shows the current mode and what it came from; the
  recording tools store it with each recording.
- Every player-information message from the simulator is logged raw, so one
  session against real GSPro shows which fields it really sends.

## Non-goals

- No flash pattern, firmware, capture or analysis change (part 2).
- No use of the club for anything else (shot records keep the club they
  have today).
- No change to how shots are sent to the simulator.

## Anti-goals

- A wrong or missing message must never stop shots from being forwarded;
  the mode then falls back by the rule, it never blocks.
- No second, competing rule inside Golfinator: Golfinator sends facts
  (club, distance); the launch monitor decides (owner: approach A).

## The rule (owner, 2026-11-29: "c")

| club from the simulator | distance to target | mode |
|---|---|---|
| `PT` | any | `putt` |
| `PW`, `GW`, `SW`, `LW` | below 44 yd (~40 m), or not sent | `short` |
| `PW`, `GW`, `SW`, `LW` | 44 yd or more | `full` |
| any other code | any | `full` |
| no player information at all | — | `full` |

Long range in Golfinator: always `full` (owner). With approach A that
follows from the distance Golfinator sends there (below); a 35 m wedge shot
is played on the chipping range (owner).

## Protocol

GSPro Open Connect v1, the launch monitor is the TCP client of the
simulator (port 921). The simulator answers each shot with Code 200 and
sends Code 201 "GSPro Player Information" on connect and whenever the
player information changes; replies can arrive glued together without a
separator (seen with GSPro by others; Golfinator spaces its replies,
`ReplySpacingS`).

Code 201 as Golfinator sends it after this change:

```json
{"Code": 201, "Message": "GSPro Player Information",
 "Player": {"Handed": "RH", "Club": "SW", "DistanceToTarget": 31.5}}
```

- `Handed`: `RH` / `LH`, as today.
- `Club`: GSPro's club codes: `DR`, `W2`..`W9`, `H2`..`H9`, `I1`..`I9`,
  `PW`, `GW`, `SW`, `LW`, `PT` (official doc: `Club` with e.g. `DR`;
  connectors in the wild key putting on `PT`).
- `DistanceToTarget`: **yards** *(my call: GSPro's own unit and the unit our
  shots are sent in, `"Units": "Yards"`; GSPro's field is undocumented and
  its unit unverified, the raw log settles it)*. Omitted when there is no
  target.

## Golfinator side (repo `E:\UnrealProjects\Golfinator`)

Today `Receiver/OpenConnect.cpp` `PlayerInfoJson(bLeftHanded, bPutter)`
sends only `PT` or `DR`, set from `GolfinatorPlayerController.cpp` through
`UShotReceiverSubsystem::SetPlayerInfo`.

- **The mode rests on the club's type alone** (`EClubType`, set per club in
  Golfinator: Wood, Hybrid, Iron, Wedge, Putter): a putter is `PT`, a wedge
  one of `PW`/`GW`/`SW`/`LW`, everything else neither, and that is all the
  rule reads. Name and loft only pick the label inside a type (`I7` or
  `I6`, `SW` or `LW`) for the log and for GSPro-style compatibility; they
  cannot move a club between modes (owner, 2026-11-29: "um 100 % sicher zu
  sein").
- **Club code** from the selected `FGolfClub` (type, name, loft):
  - Putter → `PT`.
  - Wedge → by loft *(my call, own clubs can be created)*: below 48° `PW`,
    48-52.9° `GW`, 53-56.9° `SW`, 57° and more `LW`.
  - Wood → `DR` when its loft is 12° or less, else `W` + the number in its
    name, else from the loft (≤ 16.5° `W3`, ≤ 19.5° `W5`, ≤ 22.5° `W7`,
    else `W9`) *(my call)*.
  - Hybrid → `H` + the number in its name, else from the loft (each 3° from
    18° = `H3` on) *(my call)*.
  - Iron → `I` + the number in its name, else from the loft (each 4° from
    21° = `I4` on) *(my call)*.
- **Distance to target**, yards:
  - Chipping range: from the ball to the current target hole.
  - Putting: from the ball to the hole.
  - Long range: the distance to the range target the player aims at if the
    range has one, else a fixed 150 yd *(my call)*; either way at least
    44 yd, so a wedge there is `full`.
  The long range never needs a real target: a constant 150 yd is enough
  (owner: the long range is always full swing) *(my call)*.
- **When**: on connect (as today) and whenever club, handedness or the
  distance changes, through the existing `bPlayerInfoChanged` path. The
  distance is taken when a ball is placed or comes to rest at a new
  position, never while it moves, rounded to 0.1 yd, and only a change of
  the rounded value counts *(my call)*.
- **Club names**: the number is the leading digits of the name ("7-Eisen" ->
  7, "52 deg" -> 52); a number outside the type's range (irons 1-9, woods
  2-9, hybrids 2-9) falls back to the loft rule. Woods, hybrids and irons
  never get a wedge code, whatever their loft *(my call)*.
- Tests in Golfinator's own suite (`OpenConnectTests`): the JSON, the club
  mapping including own clubs by loft, the distance per mode.

## JetsonLM side (repo `D:\Users\lasse\Documents\JetsonLM`)

### Where the reader lives: `pitrac_lm`

The simulator connection on port 921 is held by `pitrac_lm` (C++,
`GsSimSocketInterface` with its receive thread, `GsGSProInterface`,
`kGSProConnectPort` 921), not by the Python shot receiver: that one sends
to port 49152 (OpenShotGolf) and stays as it is. `pitrac_lm` already parses
Code 201 (`GsGSProResponse::ParseJson`, `Player.Handed` / `Player.Club`) and
turns it into a putter/driver club change for its state machine; this
design extends that path. Glued replies, reconnects and the receive thread
are `pitrac_lm`'s existing behaviour.

- `GsGSProResponse` keeps the raw club code and reads `Player.DistanceToTarget`
  (absent -> none). The existing putter/driver club change stays as it is.
- The rule (table above) is one small function in its own file
  (`shot_mode.cpp/.h`), with the club code and the distance as inputs.
- On every Code 201 the state is written as JSON, atomically (write to a
  temporary file, rename), to `/tmp/jetson_lm_shot_mode.json` *(my call:
  next to the receiver's `/tmp/jetson_lm.sock`; gone after a reboot)*:
  `connected`, `handed`, `club`, `distance_yd`, `mode`, `mode_reason` (e.g.
  "SW at 31.5 yd -> short"), `received_at` (UTC ISO time).
- When the simulator connection drops, the file is rewritten with
  `connected: false`, the last club and distance kept for display, and
  `mode: full` *(my call: a stale `putt` must never outlive its simulator)*.
- Every raw 201 is appended with a timestamp to `~/.jetsonlm/player_info.log`,
  capped at 1 MB with one previous file kept *(my call)*.
- Tests: a small Boost.Test executable added as a meson test for the
  response parsing and the rule *(my call: there is no C++ test harness in
  the project yet; Boost is already a dependency)*.

### Dashboard

- Shows the current mode (Putt / Kurzes Spiel / Vollschwung), the club, the
  distance and how old the information is; "keine Info vom Simulator ->
  Vollschwung" when the file is missing or `connected` is false.
- One Python helper (`sp1_vision/shot_mode.py`, read-only) reads the file and
  applies the fallback; the dashboard and `strobe_shot` both use it.
- `GET /api/shot_mode` returns the state file's content (or the fallback).

### Recording tools

- `strobe_shot` writes the current state (or the fallback) into
  `trigger.json` as `shot_mode`.

## Testing

- C++ (Boost.Test, meson test, on the Jetson): the rule (every row of the
  table, unknown codes, missing fields), parsing 201 with and without
  `DistanceToTarget`, the state file (atomic write, `connected: false` on
  disconnect).
- Python: the reader helper (file present, missing, disconnected, garbled),
  the dashboard endpoint, `trigger.json`. Windows and the Jetson (Python 3.8).
- Golfinator: its C++ tests as above.
- End to end once: Golfinator running, `pitrac_lm` connected to it, club
  changes and chipping-range balls change the mode on the dashboard.
- Against GSPro when available: the raw log shows whether `DistanceToTarget`
  arrives and in which unit.

## Approaches considered

- **A — GSPro fields only, the launch monitor decides (chosen, owner).**
  Golfinator sends the real club code and `DistanceToTarget`; the launch
  monitor applies the rule; one decision path, the same with GSPro. The
  long range's "always full" comes from the distance Golfinator sends there.
- B — an extra `Mode` field decided by Golfinator, the rule only for GSPro.
  Exact per Golfinator mode, but two decision paths; not chosen (owner: a
  short shot is played on the chipping range anyway).

## Left to the builder

- How `pitrac_lm` passes the raw 201 text and the disconnect to the code that
  writes the state file.
- Where in Golfinator the distance is read per mode, and how a change of
  ball position reaches `SetPlayerInfo`.
- Dashboard layout of the mode card, in the existing Golfinator look.
