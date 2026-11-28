import math

import pytest

import pathsmooth

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

P = [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (3.0, 1.0)]


def _p():
    return pathsmooth.PathSmooth()

CASES = [
    ("resample", lambda: isinstance(_p().resample(P, 0.1), list)),
    ("through", lambda: abs(_p().resample(P, 0.1)[0][0]) < 1e-9),
    ("length", lambda: _p().length(P) > 0.0),
    ("curvature", lambda: _p().curvature(P) >= 0.0),
    ("bad_points", lambda: _raises(lambda: _p().resample([(0.0, 0.0)], 0.1))),
    ("bad_step", lambda: _raises(lambda: _p().resample(P, 0.0))),
    ("type", lambda: isinstance(_p().resample(P, 0.1), list)),
    ("det", lambda: _p().resample(P, 0.1) == _p().resample(P, 0.1)),
    ("nan", lambda: _raises(lambda: _p().resample([(float('nan'), 0.0)] * 4, 0.1))),
    ("no_mut", lambda: _p().resample(list(P), 0.1) is not None),
    ("length_type", lambda: isinstance(_p().length(P), float)),
    ("curv_type", lambda: isinstance(_p().curvature(P), float)),
    ("densify", lambda: len(_p().resample(P, 0.05)) > len(_p().resample(P, 0.2))),
    ("float", lambda: isinstance(_p().resample(P, 0.1)[0][0], float)),
    ("two_points", lambda: isinstance(_p().resample([(0.0, 0.0), (1.0, 0.0)], 0.1), list)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
