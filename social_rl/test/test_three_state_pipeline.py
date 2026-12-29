"""Exercise the three activity labels across the real observation pipeline."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from social_rl.constraint_field import (ConstraintFieldConfig, compile_zones,
                                        intrusion_by_type)
from social_rl.field_transport import field_from_json, field_to_json
from social_rl.ground_truth import VLM_LABELS, _SCENARIO_SCENE_TYPE
from social_rl.observation import (ObservationConfig, ObservationInput,
                                   build_observation)
from social_rl.reward import RewardConfig, evaluate_step
from social_rl.ros_interface import EnvConfig, PerceptionBridge
from social_rl.semantic_fusion import VlmStateCache


ACTIVITIES = ('walking', 'waiting', 'talking')


def _header(seconds=10):
    return SimpleNamespace(
        frame_id='odom', stamp=SimpleNamespace(sec=seconds, nanosec=0))


@pytest.mark.parametrize('activity', ACTIVITIES)
def test_label_reaches_tracker_field_observation_and_reward(activity):
    """Use live-track geometry, not VLM geometry, through all three cases."""
    ids = ('person_1', 'person_2') if activity == 'talking' else ('person_1',)
    cache = VlmStateCache(timeout=25.0)
    cache.update(SimpleNamespace(
        header=_header(), inference_stamp=_header().stamp,
        states=[SimpleNamespace(person_id=pid, state=activity, confidence=0.9)
                for pid in ids]))
    people = []
    for index, person_id in enumerate(ids):
        people.append(SimpleNamespace(
            id=person_id,
            pose=SimpleNamespace(
                position=SimpleNamespace(x=1.0, y=0.6 * (2 * index - 1)),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)),
            velocity=SimpleNamespace(
                linear=SimpleNamespace(x=0.7 if activity == 'walking' else 0.0,
                                       y=0.0))))
    bridge = object.__new__(PerceptionBridge)
    bridge._env = EnvConfig(people_camera_only=False)
    bridge.people = SimpleNamespace(header=_header(), people=people)
    bridge._vlm_states = cache
    bridge._age = lambda message: 0.0
    bridge._lookup = lambda frame: SimpleNamespace(
        translation=SimpleNamespace(x=0.0, y=0.0),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))

    relative = bridge.relative_people()
    assert [person.scene_type for person in relative] == [activity] * len(ids)
    assert [person.track_id for person in relative] == list(ids)
    config = ObservationConfig.from_dict({'constraint_field': {'d0': 0.8}})
    field = compile_zones(relative, config.constraint_field)
    assert len(field.zones) == 1
    zone = field.zones[0]
    assert zone.scene_type == activity
    assert zone.track_ids == ids
    assert zone.hardness == ('hard' if activity == 'talking' else 'soft')
    expected_sizes = {
        'walking': (0.94, 0.94 / 3, 0.94 / 3),
        'waiting': (0.75, 0.375, 0.375),
        'talking': (2.0 / 3, 2.0 / 9, 2.0 / 3),
    }
    assert zone.trajectory_of_zone[0].size == pytest.approx(expected_sizes[activity])

    received = field_from_json(field_to_json(field))
    assert received == field
    observation = build_observation(ObservationInput(
        scan_points=np.array([[2.0, 0.0]]), goal_x=3.0, goal_y=0.0),
        config, received)
    assert observation['grid'].shape == (2, 32, 32)
    assert observation['vector'].shape == (5,)
    assert observation['grid'][0].sum() == 1.0
    assert observation['grid'][1].max() > 0.0

    intrusion = intrusion_by_type(received)
    bucket = activity if activity in ('talking', 'waiting') else 'cross'
    assert intrusion[bucket] > 0.0
    assert all(value == 0.0 for key, value in intrusion.items() if key != bucket)
    outcome = evaluate_step(
        RewardConfig(), goal_distance=3.0, previous_goal_distance=3.0,
        goal_bearing=0.0, previous_goal_bearing=0.0, minimum_scan=2.0,
        talk_intrusion=intrusion['talking'], view_intrusion=intrusion['waiting'],
        cross_intrusion=intrusion['cross'])
    coefficient = {'talking': 1.0, 'waiting': 0.8, 'walking': 0.6}[activity]
    assert outcome.components['social'] == pytest.approx(
        -3.0 * coefficient * intrusion[bucket])
    assert not outcome.terminated


def test_simulation_and_training_use_the_same_three_activities():
    assert VLM_LABELS == ACTIVITIES
    for activity in ACTIVITIES:
        assert _SCENARIO_SCENE_TYPE[activity] == activity
    assert set(_SCENARIO_SCENE_TYPE.values()) <= set(ACTIVITIES) | {''}
    config_path = Path(__file__).parents[1] / 'config' / 'rl_train.yaml'
    saved = yaml.safe_load(config_path.read_text())
    weights = saved['observation']['constraint_field']['weights']
    assert set(weights) == set(ACTIVITIES) | {''}


@pytest.mark.parametrize('activity', ['passing', 'crossing', 'approaching', 'straight'])
def test_old_activity_names_are_not_accepted_from_vlm(activity):
    cache = VlmStateCache(timeout=25.0)
    cache.update(SimpleNamespace(
        header=_header(), inference_stamp=_header().stamp,
        states=[SimpleNamespace(person_id='person_1', state=activity, confidence=1.0)]))
    assert cache.lookup('person_1', _header()) == ('', 0.0)


def test_old_checkpoint_weights_are_migrated_without_changing_values():
    values = {'weights': {'passing': 0.5, 'walking': 0.5,
                         'waiting': 0.7, 'talking': 0.9, '': 0.5}}
    config = ConstraintFieldConfig.from_dict(values)
    assert config.weights == {'walking': 0.5, 'waiting': 0.7,
                              'talking': 0.9, '': 0.5}
    assert 'passing' in values['weights']


def test_activity_rename_preserves_checkpoint_resume_validation(tmp_path):
    from social_rl.train import check_resume_layout

    model_path = tmp_path / 'model.zip'
    config = ObservationConfig()
    saved = config.to_dict()
    saved['constraint_field']['weights']['passing'] = 0.5
    config_path = tmp_path / 'env_config.yaml'
    config_path.write_text(yaml.safe_dump({'observation': saved}))
    assert check_resume_layout(str(model_path), config) == str(config_path)
    with pytest.raises(RuntimeError, match='not the one this run'):
        check_resume_layout(str(model_path), ObservationConfig(grid_resolution=0.1))
