# Shots during the simulator's animation — design

Date: 2026-12-05. A small change: the approach was agreed with the owner in
plain words before it was built (variant "a"). My own calls are marked
*(my call)*. Parent: `2026-11-30-live-shots-design.md` ("Simulator ready").

## Intent

In GSPro the next shot may be hit while the last ball still flies or rolls:
the running animation is cut and the new shot plays. The owner wants the same
with Golfinator. Until now the launch monitor armed only on `"BallReady": true`,
i.e. after the simulator's ball had come to rest and gone back to its address,
so a putt hit during the animation was simply not seen.

Golfinator (its branch `live-wuensche`, merged 2026-12-05) now sends
`"AcceptsShots"` in every 201 after `BallReady`: true while a shot sent now
would be played (a player chosen, a zone active, no menu), also while its ball
still moves. A real shot during the animation cuts the running one and replays
from the same address. This change is the launch monitor's side.

## Goals, non-goals

- A switch on the dashboard, **off by default**. Off = exactly the behaviour
  before (BallReady, Muni's every-201, the 200 fallback).
- On, and the simulator sent `AcceptsShots` on this connection: ready = the
  last `AcceptsShots` value. A simulator without the key (Muni Golf, GSPro)
  keeps the old rules, whatever the switch says.
- Not a goal: changing what the simulator does with an interrupting shot.

## Approaches considered

- **a) Dashboard switch, saved on the Jetson (chosen by the owner).** Takes
  effect without a restart; survives reboots.
- b) A command-line flag of the live service: needs an SSH session and a
  restart for every change.
- c) Always on when the key is present: changes the behaviour against the
  owner's rule that a new option starts off.

## Design

- `sp4_gspro/lm_settings.py`: `~/.jetsonlm/settings.json`, one key
  `shots_during_animation` (bool). Missing, unreadable or wrong-typed = the
  default. Written atomically (tmp + rename).
- `sim_protocol.PlayerInfo.accepts_shots` (None without the key).
  `ReadyRule.accept_while_busy` switches the rule: with the key seen on this
  connection `ready()` is the last `AcceptsShots`, false from a sent shot
  until the next 201 (Golfinator sends one at every launch). A 201 without the
  key keeps the last value. Reconnecting forgets the key.
  `ready_while_busy()` = ready only through `AcceptsShots`, BallReady false.
- `sim_link` reads the settings once a second *(my call: 1 s, cheap and
  quick enough for a switch on a web page)* and writes `ready_while_busy`
  into `/tmp/jetson_lm_shot_mode.json` beside `ready`; `shot_mode` reads it
  (false unless `ready` is true).
- `live_shots._poll_sim`: after our own shot the next ball is still searched
  only `SEARCH_AFTER_SHOT_S` (3 s) later, because the hit ball may still lie or
  roll in view and must not be armed on. *(my call, agreed: "die 3 s bleiben")*
  When the simulator is ready only while busy, IDLE waits for that time and
  then arms as a normal search (`sim_ready`, not `search_early`): the impact
  watch is live as soon as the new ball is found, without waiting for the
  simulator's BallReady. Without a shot of ours (e.g. a test shot in the
  simulator) it arms at once.
- Dashboard: `GET /api/settings`, `POST /api/settings` (header `X-JetsonLM`,
  like the power-off; JSON object; wrong type 400). A pill
  "Schlag während Animation: an / aus" in the statistics header beside the
  live state, gold while on, refreshed with the other pills every 5 s.

## Tests

`test_lm_settings` (new), `test_sim_protocol.ShotsDuringAnimation`, the
state-file key, `test_sim_link.test_shots_during_animation_setting` (the
setting switched at runtime against a fake simulator), `test_shot_mode`,
`test_live_shots` (the hold until the search time, and arming at once
without a shot of ours), `test_dashboard_api.test_settings_default_and_switch`
(needs Flask: runs on the Jetson).

## Left open

The live test with the owner: putts hit during Golfinator's animation, with
the switch on and off. Deployment to the Jetson when he switches it on.
