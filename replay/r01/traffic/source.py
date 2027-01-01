"""Read exact bh::pose / bh::onRoad samples; independent of USD and PhysX.

Run 'make -f replay/r01/traffic/Makefile pose' from the project root. Set
TRAFFIC_POSE if the resulting executable is outside the default build tree.
"""
import os
from pathlib import Path
import subprocess

import numpy as np


FIELD = (10, 20, 28, 55, 9, 18, 8, 2, 35, 11)
TEAMS = ("Toro Rosso", "Haas", "Toro Rosso", "Renault", "Sauber", "Williams",
         "Haas", "McLaren", "Williams", "Force India")
SOFT = (9, 18, 35, 11)
HERE = Path(__file__).resolve().parent


def samples(number, seconds, executable=None):
    """Arrays indexed by sample, with SI +X forward and Z up.

    'front': projected front axle (x,y,z); 'matrix': sprung front-axle
    3×4 column-vector local-to-world, including road normal and body motion.
    Wheel frames are unspun; axial camber and steering are already applied.
    """
    if number not in FIELD:
        raise ValueError("Expected a traffic race number")
    exe = executable or os.getenv("TRAFFIC_POSE") or HERE / "build/pose"
    t = np.ascontiguousarray(seconds, dtype="<f8")
    if t.ndim != 1 or not t.size or not np.isfinite(t).all():
        raise ValueError("Expected a finite, nonempty vector of seconds")
    blob = subprocess.check_output([exe, str(number)], input=t.tobytes())
    x = np.frombuffer(blob, dtype="<f8").reshape(len(t), 31 + 4*43)
    if not np.array_equal(t, x[:,0]) or not np.isfinite(x).all():
        raise ValueError("Traffic sample stream corrupt or mismatched")
    wheels = x[:,31:].reshape(-1,4,43)
    return dict(time=t, active=x[:,1].astype(bool), front=x[:,2:5], speed=x[:,5],
                steer=x[:,6], spin=x[:,[7,7,8,8]], road_steer=x[:,9:11],
                heave=x[:,11], pitch=x[:,12], roll=x[:,13], drs=x[:,14], yaw=x[:,15],
                matrix=x[:,16:28].reshape(-1,3,4), up_local=x[:,28:31],
                hub=wheels[:,:,:3], axes=wheels[:,:,3:12].reshape(-1,4,3,3).swapaxes(2,3),
                road_z=wheels[:,:,12], normal=wheels[:,:,13:16],
                tips=wheels[:,:,16:].reshape(-1,4,9,3))


def write_cache(path, seconds, executable=None):
    """Lightweight native 120 Hz front-axle stream for the optional effects."""
    keys = ("front","yaw","speed","active","matrix","spin","steer","road_steer")
    columns = {k:[] for k in keys}
    for n in FIELD:
        data = samples(n, seconds, executable)
        for k in keys:
            columns[k].append(data[k].copy())
    np.savez_compressed(path, time=seconds, car=np.array(FIELD, dtype=np.int32),
                        **{k:np.stack(rows,axis=1) for k,rows in columns.items()})
