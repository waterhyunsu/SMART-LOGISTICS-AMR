import pytest

from obstacle_wait.trial import check_backup_commands


@pytest.mark.parametrize('topic', ['/cmd_vel_nav', '/cmd_vel'])
def test_delayed_ack_fails_even_for_one_reverse_command(topic):
    commands = {t: [[1., .1], [3., 0.], [7., .1]] for t in ('/cmd_vel_nav', '/cmd_vel')}
    commands[topic].insert(2, [4., -.06])
    with pytest.raises(AssertionError, match=topic):
        check_backup_commands(commands, 2., 6., False)


def test_absence_requires_observed_motion_before_and_after_on_each_channel():
    commands = {'/cmd_vel_nav': [[1., .1], [7., .1]], '/cmd_vel': [[1., .1]]}
    with pytest.raises(AssertionError, match='/cmd_vel'):
        check_backup_commands(commands, 2., 6., False)
    commands['/cmd_vel'].append([7., .1])
    result = check_backup_commands(commands, 2., 6., False)
    assert result['/cmd_vel_nav']['reverse_samples'] == result['/cmd_vel']['reverse_samples'] == 0


def test_retreat_requires_actual_reverse_on_both_channels():
    commands = {'/cmd_vel_nav': [[1., .1], [3., -.06], [7., .1]],
                '/cmd_vel': [[1., .1], [3., 0.], [7., .1]]}
    with pytest.raises(AssertionError, match='/cmd_vel'):
        check_backup_commands(commands, 2., 6., True)
    commands['/cmd_vel'][1][1] = -.02
    result = check_backup_commands(commands, 2., 6., True)
    assert result['/cmd_vel_nav']['min_x_mps'] == -.06
    assert result['/cmd_vel']['min_x_mps'] == -.02
