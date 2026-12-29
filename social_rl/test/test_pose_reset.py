"""Pose resets must stop policy control before changing simulation state."""

from types import SimpleNamespace

import pytest
from std_srvs.srv import SetBool

from social_rl.agent_node import SocialRlAgent
from social_rl.gazebo_world import GazeboWorld


def bare_agent():
    agent = object.__new__(SocialRlAgent)
    agent._pose_reset_hold = False
    agent._goal = (10.0, 5.0)
    agent._goal_identity = ('map', 10.0, 5.0)
    agent._goal_reached = True
    agent._lstm_states = object()
    agent._episode_start = False
    agent._velocity_smoother = SimpleNamespace(reset=lambda: None)
    agent.stops = []
    agent.stop = lambda: agent.stops.append(True)
    return agent


def test_hold_acknowledges_stop_and_discards_goal_and_policy_state():
    agent = bare_agent()
    response = agent._hold_for_pose_reset(
        SetBool.Request(data=True), SetBool.Response())
    assert response.success
    assert agent.stops == [True]
    assert agent._pose_reset_hold
    assert agent._goal is None
    assert agent._goal_identity is None
    assert agent._lstm_states is None
    assert agent._episode_start


def test_hold_blocks_policy_and_rejects_goals_until_released():
    agent = bare_agent()
    agent._hold_for_pose_reset(SetBool.Request(data=True), SetBool.Response())
    # No model, odometry or TF is needed: hold must short-circuit all of them.
    agent._control_step()
    agent._on_goal(object())
    assert agent._goal is None
    assert len(agent.stops) == 2
    response = agent._hold_for_pose_reset(
        SetBool.Request(data=False), SetBool.Response())
    assert response.success
    assert not agent._pose_reset_hold
    assert agent._goal is None  # Release never resurrects an old goal.
    agent._control_step()
    assert len(agent.stops) == 3


def test_second_reset_cannot_take_over_an_active_reset():
    agent = bare_agent()
    agent._hold_for_pose_reset(SetBool.Request(data=True), SetBool.Response())
    response = agent._hold_for_pose_reset(
        SetBool.Request(data=True), SetBool.Response())
    assert not response.success
    assert agent._pose_reset_hold


@pytest.mark.parametrize('resume_physics', [True, False])
@pytest.mark.parametrize('set_state_fails', [True, False])
def test_teleport_pause_ownership_and_reseed_order(resume_physics, set_state_fails):
    world = object.__new__(GazeboWorld)
    world._entity_name = 'linorobot2'
    world._reseed = True
    world._pause, world._unpause, world._set_state = 'pause', 'unpause', 'set'
    world.map_to_world = lambda *pose: pose
    events = []

    def call(client, request):
        events.append(client)
        if client == 'set':
            assert request.state.twist.linear.x == 0.0
            assert request.state.twist.angular.z == 0.0
            if set_state_fails:
                raise RuntimeError('set state failed')
            return SimpleNamespace(success=True)

    world._call = call
    world._reseed_localization = lambda *args: events.append('reseed')
    if set_state_fails:
        with pytest.raises(RuntimeError, match='set state failed'):
            world.teleport_robot(1.0, 2.0, 0.3, resume_physics=resume_physics)
    else:
        world.teleport_robot(1.0, 2.0, 0.3, resume_physics=resume_physics)
    expected = ['pause', 'set']
    if resume_physics:
        expected.append('unpause')
    if not set_state_fails:
        expected.append('reseed')
    assert events == expected
