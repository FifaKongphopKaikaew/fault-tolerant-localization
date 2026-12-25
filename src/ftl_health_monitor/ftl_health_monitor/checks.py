"""Health checks, independent of ROS so they can be unit tested.

All times are float seconds (sim time).
"""

import collections
import math
import statistics

OK, WARN, ERROR, STALE = 0, 1, 2, 3
LEVEL_NAMES = {OK: 'OK', WARN: 'WARN', ERROR: 'ERROR', STALE: 'STALE'}


class Debounce:
    """Hysteresis: a condition must hold ``confirm`` s to raise and be absent
    ``clear`` s to clear. Prevents flickering alarms."""

    def __init__(self, confirm, clear):
        self.confirm = confirm
        self.clear = clear
        self.active = False
        self._since = None

    def update(self, condition, t):
        if condition != self.active:
            if self._since is None:
                self._since = t
            needed = self.confirm if condition else self.clear
            if t - self._since >= needed:
                self.active = condition
                self._since = None
        else:
            self._since = None
        return self.active


class RateTracker:
    """Receive-rate over a sliding window."""

    def __init__(self, window):
        self.window = window
        self.times = collections.deque()

    def add(self, t):
        self.times.append(t)
        self._trim(t)

    def _trim(self, t):
        while self.times and self.times[0] < t - self.window:
            self.times.popleft()

    def rate(self, t):
        self._trim(t)
        return len(self.times) / self.window


class SpikeDetector:
    """Detects isolated outliers (a sample that jumps away and comes back).

    Sample x[k-1] is a spike when both differences around it exceed the
    threshold with opposite signs and x[k] is back near x[k-2]. A genuine step
    in the signal (e.g. the robot starts moving) changes only one difference,
    so it is not counted. Threshold = max(k * sigma_d, floor) where sigma_d is
    a robust (median) estimate of the sample-to-sample noise.
    """

    def __init__(self, window_size, k, floor, count_window):
        self.diffs = collections.deque(maxlen=window_size)
        self.k = k
        self.floor = floor
        self.count_window = count_window
        self.spike_times = collections.deque()
        self.prev1 = None
        self.prev2 = None

    def threshold(self):
        if len(self.diffs) < 5:
            return self.floor
        sigma = 1.4826 * statistics.median(self.diffs)
        return max(self.k * sigma, self.floor)

    def add(self, x, t):
        is_spike = False
        if self.prev1 is not None and self.prev2 is not None:
            thr = self.threshold()
            d1 = self.prev1 - self.prev2
            d2 = x - self.prev1
            is_spike = (abs(d1) > thr and abs(d2) > thr and d1 * d2 < 0.0
                        and abs(x - self.prev2) < thr)
            if is_spike:
                self.spike_times.append(t)
        if self.prev1 is not None:
            self.diffs.append(abs(x - self.prev1))
        self.prev2, self.prev1 = self.prev1, x
        return is_spike

    def count(self, t):
        while self.spike_times and self.spike_times[0] < t - self.count_window:
            self.spike_times.popleft()
        return len(self.spike_times)


class FrozenDetector:
    """Flags a sensor whose payload is bit-identical for ``n`` messages.

    Real (noisy) sensors never repeat exactly. ``ignore_all_zero`` avoids a
    false alarm for a noiseless source that legitimately reports exact zeros
    (e.g. wheel odometry of a stationary robot without nominal noise).
    """

    def __init__(self, n, ignore_all_zero=True):
        self.n = n
        self.ignore_all_zero = ignore_all_zero
        self.last = None
        self.repeats = 0

    def add(self, payload):
        if payload == self.last:
            self.repeats += 1
        else:
            self.repeats = 0
            self.last = payload
        return self.frozen()

    def frozen(self):
        if self.repeats < self.n:
            return False
        if self.ignore_all_zero and self.last is not None:
            if all(abs(v) < 1e-12 for v in self.last):
                return False
        return True


class Ema:
    """Exponential moving average with time constant ``tau`` (irregular samples)."""

    def __init__(self, tau):
        self.tau = tau
        self.value = None
        self.t = None

    def add(self, x, t):
        if self.value is None or self.t is None:
            self.value = x
        else:
            dt = max(t - self.t, 0.0)
            alpha = 1.0 - math.exp(-dt / self.tau) if self.tau > 0 else 1.0
            self.value += alpha * (x - self.value)
        self.t = t
        return self.value


def vote_three(a, b, c, threshold):
    """2-out-of-3 voting on three estimates of the same quantity.

    Returns (suspect, residuals) where suspect is 'a', 'b', 'c', 'ambiguous'
    or None (all consistent). residuals = (|a-b|, |a-c|, |b-c|).
    """
    r_ab, r_ac, r_bc = abs(a - b), abs(a - c), abs(b - c)
    bad = (r_ab > threshold, r_ac > threshold, r_bc > threshold)
    residuals = (r_ab, r_ac, r_bc)
    if not any(bad):
        return None, residuals
    if bad[0] and bad[1] and not bad[2]:
        return 'a', residuals
    if bad[0] and bad[2] and not bad[1]:
        return 'b', residuals
    if bad[1] and bad[2] and not bad[0]:
        return 'c', residuals
    return 'ambiguous', residuals
