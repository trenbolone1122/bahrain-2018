"""Clip frame to race time and back. Python copy of bh::raceTime in apex/bh_camera.h; the zeros are read from there."""
import pathlib
import re

import numpy as np

_h = (pathlib.Path(__file__).resolve().parents[1] / "apex/bh_camera.h").read_text()
FINISH_FRAME, LIVE_ZERO, ONBOARD_ZERO = (
    float(re.search(rf"double {k} = ([\d.]+)", _h)[1]) for k in ("FINISH_FRAME", "LIVE_ZERO", "ONBOARD_ZERO"))
REPEATS = [float(x) for x in re.search(r"for \(double r : \{([^}]+)\}", _h)[1].split(",")]


def race_time(frame, replay):
    f = np.asarray(frame, float)
    if not replay:
        return (f - np.where(f < 306, FINISH_FRAME, LIVE_ZERO)) / 50
    u = np.clip((f[..., None] - REPEATS + 9) / 18, 0, 1)
    return (f - ONBOARD_ZERO - (u * u * (3 - 2 * u)).sum(-1)) / 50


def onboard_frame(t):
    n = np.arange(900, 1700, .05)
    return np.interp(t, race_time(n, True), n)
