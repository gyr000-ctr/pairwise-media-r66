import math

import pytest

import formationmove

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

U = [(0.0, 0.0), (5.0, 0.0)]
T = [(0.0, 0.0), (1.0, 0.0)]


def _f():
    return formationmove.FormationMove("line", 1.0, 0.5)

CASES = [
    ("slots", lambda: len(_f().slots((0.0, 0.0), 0.0)) == 2),
    ("assign", lambda: isinstance(_f().assign(U, (0.0, 0.0), 0.0), list)),
    ("unique", lambda: len(set(_f().assign(U, (0.0, 0.0), 0.0))) == 2),
    ("step", lambda: isinstance(_f().step(U, T, 0.1), list)),
    ("safe", lambda: _f().min_separation(_f().step(U, T, 0.1)) >= 0.5 - 1e-9),
    ("bad_template", lambda: _raises(lambda: formationmove.FormationMove('bogus', 1.0, 0.5))),
    ("bad_spacing", lambda: _raises(lambda: formationmove.FormationMove('line', 0.0, 0.5))),
    ("bad_safe", lambda: _raises(lambda: formationmove.FormationMove('line', 1.0, -1.0))),
    ("type", lambda: isinstance(_f().slots((0.0, 0.0), 0.0), list)),
    ("det", lambda: _f().slots((0.0, 0.0), 0.0) == _f().slots((0.0, 0.0), 0.0)),
    ("nan", lambda: _raises(lambda: _f().slots((float('nan'), 0.0), 0.0))),
    ("no_mut", lambda: _f().step(list(U), list(T), 0.1) is not None),
    ("rot", lambda: _f().slots((0.0, 0.0), 1.5708) != _f().slots((0.0, 0.0), 0.0)),
    ("sep_type", lambda: isinstance(_f().min_separation(U), float)),
    ("step_type", lambda: isinstance(_f().step(U, T, 0.1), list)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
