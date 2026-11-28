import math

import pytest

import cooldownmap

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _c():
    return cooldownmap.CooldownMap(2, 1.0, 0.2)

CASES = [
    ("use", lambda: _c().use('a') is True),
    ("remaining", lambda: (lambda c: (c.use('a'), c.remaining('a'))[1] > 0.0)(_c())),
    ("recharge", lambda: (lambda c: (c.use('a'), c.tick(1.0, 1.0), c.remaining('a'))[2] <= 1.0)(_c())),
    ("scale", lambda: (lambda c: (c.use('a'), c.tick(0.5, 2.0), c.remaining('a'))[2] < 1.0)(_c())),
    ("no_overflow", lambda: (lambda c: (c.tick(100.0, 1.0), c.charges())[1] == 2)(_c())),
    ("bad_charges", lambda: _raises(lambda: cooldownmap.CooldownMap(0, 1.0, 0.0))),
    ("bad_cd", lambda: _raises(lambda: cooldownmap.CooldownMap(1, 0.0, 0.0))),
    ("bad_cdr", lambda: _raises(lambda: cooldownmap.CooldownMap(1, 1.0, 1.0))),
    ("type", lambda: isinstance(_c().use('a'), bool)),
    ("det", lambda: (lambda c: (c.use('a'), c.remaining('a'))[1])(_c()) == (lambda c: (c.use('a'), c.remaining('a'))[1])(_c())),
    ("nan", lambda: _raises(lambda: _c().tick(float('nan'), 1.0))),
    ("no_mut", lambda: _c().tick(0.1, 1.0) is not None),
    ("charges_type", lambda: isinstance(_c().charges(), int)),
    ("remaining_type", lambda: (lambda c: (c.use('a'), isinstance(c.remaining('a'), float))[1])(_c())),
    ("fail_when_empty", lambda: (lambda c: [c.use('a') for _ in range(2)] and c.use('a') is False)(_c())),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
