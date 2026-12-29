import pytest

pytest.importorskip('controller_manager_msgs')

from arm_bringup.start_controllers import CONTROLLERS, next_step  # noqa: E402


def test_steps_follow_the_actual_state():
    states = {}
    seen = []
    after = {'load_controller': 'unconfigured', 'configure_controller': 'inactive', 'switch_controller': 'active'}
    while (step := next_step(states, CONTROLLERS)) is not None:
        seen.append(step)
        states[step[1]] = after[step[0]]
    assert len(seen) == 3 * len(CONTROLLERS)


def test_an_active_controller_is_left_alone():
    # The reply to the activation got lost, but it worked.
    states = {'joint_state_broadcaster': 'active'}
    assert next_step(states, CONTROLLERS) == ('load_controller', 'joint_trajectory_controller')
