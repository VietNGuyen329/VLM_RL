"""Walking zones expire on separation or five seconds after real detection."""

from dataclasses import replace
import math
from types import SimpleNamespace

import pytest

from social_rl.constraint_field import ConstraintField, Zone, ZoneSample
from social_rl.walking_memory import WalkingMemory, WalkingMemoryConfig


def zone(center=(0.5, 0.0)):
    return Zone(
        zone_id='walker', track_ids=('one',), scene_type='walking',
        hardness='soft', confidence=1.0, valid_from=0.0, valid_to=0.0,
        trajectory_of_zone=(ZoneSample(
            t=0.0, shape='gaussian', center=center, size=(0.3, 0.1, 0.1),
            weight=0.5, orientation=0.0),))


def tick(memory, now, robot_x=0.0, yaw=0.0):
    cosine, sine = math.cos(yaw), math.sin(yaw)

    def transform(value):
        sample = value.trajectory_of_zone[0]
        x, y = sample.center[0] - robot_x, sample.center[1]
        return replace(value, trajectory_of_zone=(replace(
            sample, center=(cosine * x + sine * y, -sine * x + cosine * y),
            orientation=sample.orientation - yaw),))

    return memory.update(now, transform)


def test_prediction_moves_zone_without_changing_its_size():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone(), (0.4, 0.0))
    sample = tick(memory, 12.0)[0].trajectory_of_zone[0]
    assert sample.center == pytest.approx((1.3, 0.0))
    assert sample.size == zone().trajectory_of_zone[0].size


def test_release_above_one_metre_after_exactly_half_second_increasing():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone((1.1, 0.0)), (0.0, 0.0))
    tick(memory, 10.0)
    assert tick(memory, 10.2, robot_x=-0.1)
    assert tick(memory, 10.4, robot_x=-0.2)
    assert tick(memory, 10.499, robot_x=-0.3)
    assert not tick(memory, 10.5, robot_x=-0.4)


def test_increasing_below_or_at_one_metre_does_not_count():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    tick(memory, 10.0)
    for now, distance in ((10.1, 0.6), (10.2, 0.7), (10.3, 0.8),
                          (10.4, 0.9), (10.5, 1.0), (10.6, 1.1),
                          (10.8, 1.3), (11.0, 1.5)):
        assert tick(memory, now, robot_x=0.5 - distance)
    assert not tick(memory, 11.1, robot_x=0.5 - 1.6)


@pytest.mark.parametrize('middle_distance', [2.1, 2.05])
def test_flat_or_decreasing_distance_resets_timer(middle_distance):
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone((2.0, 0.0)), (0.0, 0.0))
    tick(memory, 10.0)
    for now, distance in ((10.2, 2.1), (10.4, middle_distance),
                          (10.6, 2.2), (10.8, 2.3)):
        assert tick(memory, now, robot_x=2.0 - distance)
    assert not tick(memory, 11.0, robot_x=2.0 - 2.4)


def test_robot_rotation_alone_does_not_release():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone((3.0, 0.0)), (0.0, 0.0))
    for index in range(20):
        assert tick(memory, 10.0 + index * 0.2, yaw=index * 0.2)


def test_long_tick_gap_breaks_continuous_evidence():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone((2.0, 0.0)), (0.0, 0.0))
    tick(memory, 10.0)
    for now, distance in ((10.2, 2.1), (10.9, 3.0), (11.1, 3.1), (11.3, 3.2)):
        assert tick(memory, now, robot_x=2.0 - distance)
    assert not tick(memory, 11.4, robot_x=2.0 - 3.3)


def test_timeout_deletes_close_zone_at_five_seconds_and_cannot_resurrect():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    assert tick(memory, 14.999)
    assert not tick(memory, 15.0)
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    assert not tick(memory, 15.2)
    memory.observe('one', 16.0, zone(), (0.0, 0.0))
    assert tick(memory, 16.0)


def test_duplicate_detection_does_not_refresh_but_new_detection_does():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    tick(memory, 14.0)
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    assert not tick(memory, 15.0)
    memory.observe('one', 16.0, zone(), (0.0, 0.0))
    memory.observe('one', 20.0, zone(), (0.0, 0.0))
    assert tick(memory, 21.0)
    assert not tick(memory, 25.0)


def test_tracks_expire_independently():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    memory.observe('two', 11.0, replace(zone(), track_ids=('two',)), (0.0, 0.0))
    assert [value.track_ids for value in tick(memory, 15.0)] == [('two',)]
    assert not tick(memory, 16.0)


def test_real_detection_with_other_semantics_removes_walking_memory():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    memory.observe('one', 11.0, replace(zone(), scene_type='waiting'), (0.0, 0.0))
    assert not tick(memory, 11.0)


def test_clock_reset_discards_previous_scene():
    memory = WalkingMemory()
    memory.observe('one', 10.0, zone(), (0.0, 0.0))
    tick(memory, 14.0)
    assert not tick(memory, 1.0)
    memory.observe('one', 1.1, zone(), (0.0, 0.0))
    assert tick(memory, 1.1)


@pytest.mark.parametrize('name', ['prediction_seconds', 'clear_seconds', 'clear_distance_m'])
@pytest.mark.parametrize('value', [0.0, -1.0, math.inf, math.nan])
def test_invalid_parameters_are_rejected(name, value):
    with pytest.raises(ValueError):
        WalkingMemoryConfig(**{name: value})


def test_node_matches_real_detections_and_ignores_coasted_people():
    from social_perception.msg import (People, PeopleObservations, Person,
                                       PersonObservation)
    from social_rl.constraint_field_node import DeploymentConstraintFieldNode
    from social_rl.observation import ObservationConfig

    node = object.__new__(DeploymentConstraintFieldNode)
    node._walking_people = {}
    node._walking_observations = {}
    node._walking_memory = WalkingMemory()
    node._observation_config = ObservationConfig()
    node._bridge = SimpleNamespace(_vlm_states=SimpleNamespace(
        lookup=lambda track_id, header: ('walking', 1.0)))
    people = People()
    people.header.frame_id = 'odom'
    people.header.stamp.sec = 10
    detected = Person(id='one')
    detected.pose.position.x = 0.5
    people.people = [detected, Person(id='coasted')]
    observations = PeopleObservations()
    observations.header = people.header
    observations.people = [PersonObservation(id='one', distance_m=0.5)]
    node._on_walking_people(people)
    node._remember_walking_observations()
    assert not node._walking_memory._tracks
    node._cache_walking_message(node._walking_observations, observations)
    node._remember_walking_observations()
    assert set(node._walking_memory._tracks) == {'one'}
    assert tick(node._walking_memory, 14.0)
    assert not tick(node._walking_memory, 15.0)


def test_node_timeout_removes_zone_without_requesting_a_stop():
    from social_rl.constraint_field_node import DeploymentConstraintFieldNode

    node = object.__new__(DeploymentConstraintFieldNode)
    node._walking_people = {}
    node._walking_observations = {}
    node._walking_memory = WalkingMemory()
    node._walking_memory.observe('one', 10.0, zone(), (0.0, 0.0))
    node._env_config = SimpleNamespace(robot_frame='base_link')
    transform = SimpleNamespace(
        translation=SimpleNamespace(x=0.0, y=0.0),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
    node._tf_buffer = SimpleNamespace(lookup_transform=lambda *args:
                                     SimpleNamespace(transform=transform))
    field = ConstraintField(15.0, 'base_link', 1, 0.0, (zone(),))
    result = node._with_walking_memory(field, 15.0)
    assert result.zones == ()
    assert result.speed_scale == 1.0


def test_agent_explicit_field_stop_bypasses_policy_or_smoother():
    from social_rl.agent_node import SocialRlAgent

    agent = object.__new__(SocialRlAgent)
    agent._pose_reset_hold = False
    agent._goal = (10.0, 0.0)
    agent._goal_reached = False
    agent._bridge = SimpleNamespace(has_scan=lambda: True, has_odom=lambda: True)
    agent._constraint_field_received_ns = 16_000_000_000
    agent._constraint_field_timeout = 0.5
    agent._constraint_field = ConstraintField(
        timestamp=16.0, frame='base_link', horizon_steps=1, dt=0.0,
        zones=(), speed_scale=0.0)
    stopped = []
    agent.stop = lambda: stopped.append(True)
    agent.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=16_000_000_000))
    agent.get_logger = lambda: SimpleNamespace(warn=lambda *args, **kwargs: None)
    agent._control_step()
    assert stopped == [True]


def test_agent_explicit_field_scale_uses_normal_smoother():
    import numpy as np

    from social_rl.agent_node import SocialRlAgent
    from social_rl.ros_interface import EnvConfig
    from social_rl.velocity_smoother import VelocitySmoother

    agent = object.__new__(SocialRlAgent)
    agent._pose_reset_hold = False
    agent._goal = (10.0, 0.0)
    agent._goal_reached = False
    agent._env_config = EnvConfig()
    agent._goal_distance = 0.3
    agent._bridge = SimpleNamespace(
        has_scan=lambda: True, has_odom=lambda: True,
        observe_with_field=lambda *args: ({}, {'goal_distance': 10.0}))
    agent._constraint_field_received_ns = 14_000_000_000
    agent._constraint_field_timeout = 0.5
    agent._constraint_field = ConstraintField(
        timestamp=14.0, frame='base_link', horizon_steps=1, dt=0.0,
        zones=(), speed_scale=0.5)
    agent.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=14_000_000_000))
    agent._model = SimpleNamespace(
        predict=lambda *args, **kwargs: (np.array([1.0, 1.0]), None))
    agent._lstm_states = None
    agent._episode_start = True
    agent._deterministic = True
    agent._velocity_smoother = VelocitySmoother(10.0, 10.0)
    commands = []
    agent._cmd_pub = SimpleNamespace(publish=commands.append)
    agent._control_step()
    assert commands[0].linear.x == pytest.approx(
        agent._env_config.max_linear_speed * 0.5)
    assert commands[0].angular.z == pytest.approx(
        agent._env_config.max_angular_speed * 0.5)


def test_invalid_depth_does_not_refresh_the_five_second_timeout():
    from social_perception.msg import (People, PeopleObservations, Person,
                                       PersonObservation)
    from social_rl.constraint_field_node import DeploymentConstraintFieldNode

    node = object.__new__(DeploymentConstraintFieldNode)
    node._walking_people = {}
    node._walking_observations = {}
    node._walking_memory = WalkingMemory()
    node._walking_memory.observe('one', 10.0, zone(), (0.0, 0.0))
    people = People()
    people.header.frame_id = 'odom'
    people.header.stamp.sec = 14
    people.people = [Person(id='one')]
    observations = PeopleObservations()
    observations.header = people.header
    observations.people = [PersonObservation(id='one', distance_m=math.nan)]
    node._cache_walking_message(node._walking_observations, observations)
    node._on_walking_people(people)
    node._remember_walking_observations()
    assert tick(node._walking_memory, 14.0)
    assert not tick(node._walking_memory, 15.0)
