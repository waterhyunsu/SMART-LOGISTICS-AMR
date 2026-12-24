"""Directed final edge is a constraint, independent of the task objective."""

import pytest

from route_optimizer.planner import RouteUnavailable, find_best_order


def test_return_length_does_not_change_task_ranking():
    costs = {('H', 'A'): 1, ('A', 'B'): 1, ('B', 'H'): 99,
             ('H', 'B'): 2, ('B', 'A'): 2, ('A', 'H'): 1}
    steps = {'a': 'A', 'b': 'B'}
    assert find_best_order(steps, {}, costs, 'H', return_to='H') == (('a', 'b'), 2)
    assert find_best_order(steps, {}, costs, 'H', end='H') == (('b', 'a'), 5)


@pytest.mark.parametrize('missing', [None, -1, True, float('inf'), float('nan')])
def test_bad_last_leg_does_not_hide_alternative(missing):
    costs = {('H', 'A'): 1, ('A', 'B'): 1, ('B', 'H'): missing,
             ('H', 'B'): 2, ('B', 'A'): 2, ('A', 'H'): 1}
    assert find_best_order({'a': 'A', 'b': 'B'}, {}, costs, 'H',
                           return_to='H') == (('b', 'a'), 4)


def test_empty_suffix_checks_from_handoff():
    assert find_best_order({}, {}, {}, 'HOME', return_to='HOME') == ((), 0)
    with pytest.raises(RouteUnavailable, match='HOME'):
        find_best_order({}, {}, {('HOME', 'S1'): 1}, 'S1', return_to='HOME')
