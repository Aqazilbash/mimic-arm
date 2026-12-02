import numpy as np
from OneEuroFilter import OneEuroFilter

"""
Because the hand location as detected by mediapipe will jitter slightly, a smoothing
filter is needed to prevent the robot arm from trying to copy this jitter, which would
lead to an unsteady hand and excessive wear on the motors.
A standard low-pass filter on the hand location eliminates jitter when the hand is still,
but causes significant lag when the hand is moving. Here, we use a One Euro filter, which
dynamically adjusts cutoff frequency based on the hand's speed, to solve this issue.

Inputs (setup):
mincutoff - minimum smoothing, when the hand is still (speed=0), lower value = steadier but laggier
beta - how quickly smoothing relaxes as hand speeds up, higher value = less lag when moving quickly
d_cutoff - smoothing of internal speed estimate

Inputs (every call):
p - 3 element array of hand position (x,y,z)
t - timestamp of that measurement, seconds

Returns: smoothed (x,y,z) in same frame/units as input
"""

class OneEuro3D:
    def __init__(self, freq, mincutoff, beta, dcutoff):
        self._cfg = dict(freq=freq, mincutoff=mincutoff, beta=beta, dcutoff=dcutoff)
        self.f = [OneEuroFilter(**self._cfg) for _ in range(3)]

    def __call__(self, p, t):
        return np.array([f(float(v), t) for f, v in zip(self.f, p)])

    def reset(self):
        for f in self.f:
            f.reset()

