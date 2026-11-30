"""An analysed shot as GSPro Open Connect ball data (live shots design
2026-11-30, "What is sent").

Spin follows the fitted model, not the shot mode:
- rolling track (putts, a bump-and-run that comes back rolling): spin 0,
  spin_source "none" - the ball is on the ground, the simulator rolls it;
- flight track with a measured spin: spin_fit.spin_components, "measured";
- flight track without one: backspin EST_RPM_PER_MPS x ball speed, axis 0,
  clipped at EST_MAX_RPM, "estimated" - 230 rpm per m/s is the mean of the
  three measured chips of 2026-11-29 (905 / 1188 / 1066 rpm at 4.1 / 4.6 /
  5.0 m/s); refit when more chips are measured.
HLA = ball_track.launch's direction_deg (+ right of travel, seen from behind
the ball) + HLA_OFFSET_DEG; VLA its launch angle; Speed in mph.
"""

MPS_TO_MPH = 2.2369363
EST_RPM_PER_MPS = 230.0
EST_MAX_RPM = 10000.0
HLA_OFFSET_DEG = 0.0
SENDABLE = ("spin", "no spin:", "rolling:")


def sendable(res):
    """(True, "") for a shot the analysis accepted, else (False, why)."""
    status = (res or {}).get("status") or ""
    if status == "spin" or status.startswith(SENDABLE[1:]):
        return True, ""
    return False, status or "no result"


def _r(x):
    return round(float(x), 2)


def ball_data(res):
    """(BallData dict, spin_source) for a sendable result."""
    launch = res["launch"]
    speed = float(launch["speed_mps"])
    ball = {"Speed": _r(speed * MPS_TO_MPH), "VLA": _r(launch["launch_deg"]),
            "HLA": _r(launch["direction_deg"] + HLA_OFFSET_DEG)}
    track = res.get("track")
    comp = res.get("components")
    if track is not None and getattr(track, "model", None) == "rolling":
        total = back = side = axis = 0.0
        source = "none"
    elif comp is not None:
        total, back, side = comp["total_rpm"], comp["backspin_rpm"], comp["sidespin_rpm"]
        axis = comp["axis_tilt_deg"]
        source = "measured"
    else:
        total = back = min(EST_RPM_PER_MPS * speed, EST_MAX_RPM)
        side = axis = 0.0
        source = "estimated"
    ball.update(TotalSpin=_r(total), BackSpin=_r(back), SideSpin=_r(side), SpinAxis=_r(axis))
    return ball, source


def shot_request(res, club, recording=None):
    """The sim_link socket request for a sendable result."""
    ball, source = ball_data(res)
    return {"type": "shot", "club": club, "ball": ball, "spin_source": source,
            "recording": recording}
