import random

from ftl_health_monitor.checks import (Debounce, Ema, FrozenDetector, RateTracker,
                                       SpikeDetector, vote_three)


def test_debounce_confirm_and_clear():
    d = Debounce(confirm=0.5, clear=1.0)
    assert not d.update(True, 0.0)
    assert not d.update(True, 0.4)
    assert d.update(True, 0.5)
    assert d.update(False, 1.0)
    assert d.update(False, 1.9)
    assert not d.update(False, 2.0)


def test_debounce_ignores_blips():
    d = Debounce(confirm=0.5, clear=1.0)
    for t in (0.0, 0.2, 0.4):
        d.update(True, t)
    d.update(False, 0.45)          # blip resets the timer
    assert not d.update(True, 0.6)
    assert not d.update(True, 1.0)
    assert d.update(True, 1.1)


def test_rate_tracker():
    r = RateTracker(window=2.0)
    for i in range(100):
        r.add(i * 0.02)            # 50 Hz
    assert 48 <= r.rate(1.98) <= 51
    assert r.rate(10.0) == 0.0


def test_spike_detector_catches_spikes_not_steps():
    rng = random.Random(0)
    det = SpikeDetector(window_size=40, k=6.0, floor=0.15, count_window=100.0)
    t = 0.0
    # noisy constant, then a step (robot starts moving): no spikes
    for i in range(200):
        x = (0.0 if i < 100 else 0.5) + rng.gauss(0, 0.02)
        det.add(x, t)
        t += 0.033
    assert det.count(t) == 0
    # isolated spikes
    for i in range(100):
        x = 0.5 + rng.gauss(0, 0.02) + (2.0 if i % 20 == 10 else 0.0)
        det.add(x, t)
        t += 0.033
    assert det.count(t) == 5


def test_frozen_detector():
    f = FrozenDetector(n=3)
    for _ in range(3):
        f.add((0.1, 0.2))
    assert not f.frozen()
    f.add((0.1, 0.2))
    assert f.frozen()
    f.add((0.1, 0.21))
    assert not f.frozen()
    z = FrozenDetector(n=2, ignore_all_zero=True)
    for _ in range(5):
        z.add((0.0, 0.0))
    assert not z.frozen()


def test_ema_converges():
    e = Ema(tau=0.3)
    v = None
    for i in range(100):
        v = e.add(1.0 if i else 0.0, i * 0.05)
    assert abs(v - 1.0) < 1e-3


def test_vote_three():
    assert vote_three(0.5, 0.5, 0.52, 0.08)[0] is None
    assert vote_three(0.5, 0.7, 0.5, 0.08)[0] == 'b'     # IMU biased
    assert vote_three(0.8, 0.5, 0.5, 0.08)[0] == 'a'     # odom slips
    assert vote_three(0.5, 0.5, 0.9, 0.08)[0] == 'c'     # robot not following cmd
    assert vote_three(0.0, 0.3, 0.6, 0.08)[0] == 'ambiguous'
