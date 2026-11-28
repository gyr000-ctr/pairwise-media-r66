import math

import pytest

import navpath

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

G = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]


def _n():
    return navpath.NavPath(1.0)

CASES = [
    ("search", lambda: len(_n().search(G, (0, 0), (2, 2))) >= 2),
    ("unreachable", lambda: _n().search([[0, 1], [1, 0]], (0, 0), (1, 1)) is None),
    ("smooth", lambda: isinstance(_n().smooth(G, [(0, 0), (1, 0), (2, 1)]), list)),
    ("smooth_endpoints", lambda: _n().smooth(G, [(0, 0), (1, 0), (2, 1)])[0] == (0, 0)),
    ("length", lambda: _n().length([(0, 0), (1, 0)]) > 0.0),
    ("bad_start", lambda: _raises(lambda: _n().search(G, (9, 9), (2, 2)))),
    ("bad_grid", lambda: _raises(lambda: _n().search([], (0, 0), (2, 2)))),
    ("type", lambda: isinstance(_n().search(G, (0, 0), (2, 2)), list)),
    ("det", lambda: _n().search(G, (0, 0), (2, 2)) == _n().search(G, (0, 0), (2, 2))),
    ("nan", lambda: _raises(lambda: navpath.NavPath(float('nan')).search(G, (0, 0), (1, 1)))),
    ("no_mut", lambda: _n().search([r[:] for r in G], (0, 0), (2, 2)) is not None),
    ("length_type", lambda: isinstance(_n().length([(0, 0), (1, 1)]), float)),
    ("smooth_type", lambda: isinstance(_n().smooth(G, [(0, 0), (1, 1)]), list)),
    ("len_shrink", lambda: _n().length(_n().smooth(G, [(0, 0), (1, 0), (2, 1), (2, 2)])) <= _n().length([(0, 0), (1, 0), (2, 1), (2, 2)]) + 1e-9),
    ("same_cell", lambda: _n().search(G, (1, 1), (1, 1)) == [(1, 1)]),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
