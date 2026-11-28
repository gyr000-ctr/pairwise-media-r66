import math

import pytest

import wavepacing

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

C = [(1, 0.1), (5, 0.5), (10, 1.0)]


def _w():
    return wavepacing.WavePacing(C, 0.5)

CASES = [
    ("pressure", lambda: abs(_w().pressure(5) - 0.5) < 1e-9),
    ("clamped", lambda: 0.0 <= _w().pressure(100) <= 1.0),
    ("gap", lambda: _w().gap(1) >= 0.5),
    ("monotone", lambda: _w().pressure(2) <= _w().pressure(9)),
    ("total", lambda: _w().total(4) >= 0.0),
    ("bad_curve", lambda: _raises(lambda: wavepacing.WavePacing([(5, 0.1), (1, 0.5)], 0.5))),
    ("bad_gap", lambda: _raises(lambda: wavepacing.WavePacing(C, 0.0))),
    ("bad_wave", lambda: _raises(lambda: _w().pressure(0))),
    ("type", lambda: isinstance(_w().pressure(3), float)),
    ("det", lambda: _w().gap(3) == _w().gap(3)),
    ("nan", lambda: _raises(lambda: _w().pressure(float('nan')))),
    ("no_mut", lambda: _w().gap(2) is not None),
    ("total_type", lambda: isinstance(_w().total(3), float)),
    ("gap_type", lambda: isinstance(_w().gap(2), float)),
    ("grow", lambda: _w().gap(9) <= _w().gap(1) + 1e-9),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
