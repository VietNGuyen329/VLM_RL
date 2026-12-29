"""Regression checks for track lifetime, 2-D grounding and VLM scene continuity."""

from collections import deque
import importlib.util
from pathlib import Path
import queue
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker
from social_perception.msg import PeopleObservations, PersonObservation
from ultralytics.engine.results import Boxes as DetectionBoxes
from ultralytics.trackers.byte_tracker import BYTETracker
from ultralytics.utils import IterableSimpleNamespace, YAML


def load_script(name, filename):
    path = Path(__file__).resolve().parents[1] / 'scripts' / filename
    if str(path.parent) not in sys.path:
        sys.path.insert(0, str(path.parent))
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


PERCEPTION = load_script('identity_perception', 'social_vlm_perception.py')
VLM = load_script('identity_vlm', 'social_vlm_interaction.py')
TIMESTAMP_TRACKER = load_script('identity_timestamp_tracker', 'timestamp_byte_tracker.py')


class TimestampTrackingTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / 'config' / 'bytetrack.yaml'
        self.config = IterableSimpleNamespace(**YAML.load(path))
        self.tracker = TIMESTAMP_TRACKER.TimestampByteTracker(self.config)

    def update(self, stamp, x=100., empty=False):
        rows = [] if empty else [[x, 20., x + 40., 120., 0.9, 0.]]
        boxes = DetectionBoxes(np.asarray(rows, dtype=np.float32).reshape(-1, 6),
                               orig_shape=(480, 640))
        self.tracker.set_timestamp(stamp)
        return self.tracker.update(boxes)

    def test_id_survives_irregular_intervals_at_constant_physical_speed(self):
        identity = None
        stamps = [index / 30. for index in range(25)]
        stamps += [stamps[-1] + 0.556, stamps[-1] + 0.592]
        for stamp in stamps:
            output = self.update(stamp, x=100. + 100. * stamp)
            self.assertEqual(len(output), 1, f'missing track at {stamp}')
            identity = output[0, 4] if identity is None else identity
            self.assertEqual(output[0, 4], identity)

    def test_expiry_uses_seconds_before_matching_even_without_intermediate_frames(self):
        old_id = self.update(0.)[0, 4]
        self.update(1.5)
        self.assertNotIn(old_id, [track.track_id for track in self.tracker.tracked_stracks])

    def test_many_fast_empty_frames_do_not_exhaust_frame_buffer(self):
        old_id = self.update(0.)[0, 4]
        for index in range(1, 51):
            self.update(index / 1000., empty=True)
        self.assertEqual(self.update(0.06)[0, 4], old_id)

    def test_duplicate_timestamp_rejected_without_advancing_tracker(self):
        self.update(1.)
        with self.assertRaises(ValueError):
            self.update(1.)
        self.assertEqual(self.tracker.frame_id, 1)
        self.tracker.reset()
        self.assertEqual(len(self.update(0.)), 1)

    def test_elapsed_time_changes_prediction_and_covariance_without_global_state(self):
        short = TIMESTAMP_TRACKER.TimestampKalmanFilter()
        long = TIMESTAMP_TRACKER.TimestampKalmanFilter()
        mean, covariance = short.initiate(np.array([100., 100., 0.5, 100.]))
        mean[4] = 2.
        short.frame_step, long.frame_step = 1., 10.
        near, near_cov = short.predict(mean, covariance)
        far, far_cov = long.predict(mean, covariance)
        self.assertAlmostEqual(near[0], 102.)
        self.assertAlmostEqual(far[0], 120.)
        self.assertGreater(far_cov[0, 0], near_cov[0, 0])
        self.assertGreaterEqual(np.linalg.eigvalsh(far_cov).min(), 0.)
        self.assertEqual(short.frame_step, 1.)


class BboxAssociationTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / 'config' / 'bytetrack.yaml'
        config = IterableSimpleNamespace(**YAML.load(path))
        self.tracker = TIMESTAMP_TRACKER.TimestampByteTracker(config)

    def update(self, stamp, detections):
        boxes = DetectionBoxes(
            np.asarray(detections, dtype=np.float32).reshape(-1, 6),
            orig_shape=(480, 640))
        self.tracker.set_timestamp(stamp)
        return self.tracker.update(boxes)

    @staticmethod
    def person(x=100., confidence=0.9):
        return [x, 20., x + 40., 120., confidence, 0.]

    def drift_prediction(self, index=0):
        # A deliberately incorrect 2-D velocity makes predicted IoU zero while
        # the next measured box still overlaps the previous observation.
        self.tracker.tracked_stracks[index].mean[4] = 400.

    def test_same_observation_loses_id_without_recovery_and_keeps_it_with_recovery(self):
        identity = self.update(0., [self.person()])[0, 4]
        self.drift_prediction()
        with patch.object(self.tracker, '_post_first_association',
                          side_effect=lambda p, d, t, u, a, r: (t, u)):
            baseline = self.update(1 / 30., [self.person(101.)])
        self.assertEqual(len(baseline), 0)

        self.tracker.reset()
        identity = self.update(0., [self.person()])[0, 4]
        self.drift_prediction()
        recovered = self.update(1 / 30., [self.person(101.)])
        self.assertEqual(len(recovered), 1)
        self.assertEqual(recovered[0, 4], identity)
        np.testing.assert_allclose(recovered[0, :4], [101., 20., 141., 120.])
        np.testing.assert_allclose(self.tracker.tracked_stracks[0].mean[4:], 0.)
        event = self.tracker.association_events[0]
        self.assertEqual(event['reason'], 'matched')
        self.assertEqual(event['predicted_iou'], 0.)
        self.assertGreater(event['observed_iou'], 0.9)

    def test_recent_lost_track_is_reactivated_with_same_raw_id(self):
        identity = self.update(0., [self.person()])[0, 4]
        self.drift_prediction()
        self.update(0.1, [])
        self.assertEqual(self.tracker.lost_stracks[0].track_id, identity)
        recovered = self.update(0.2, [self.person(101.)])
        self.assertEqual(recovered[0, 4], identity)
        self.assertEqual(self.tracker.lost_stracks, [])

    def test_abrupt_stop_after_irregular_interval_keeps_identity(self):
        identity = None
        for index in range(25):
            stamp = index / 30.
            output = self.update(stamp, [self.person(100. + 200. * stamp)])
            self.assertEqual(len(output), 1)
            identity = output[0, 4] if identity is None else identity
            self.assertEqual(output[0, 4], identity)
        output = self.update(stamp + 0.4, [self.person(100. + 200. * stamp)])
        self.assertEqual(output[0, 4], identity)
        self.assertEqual(self.tracker.association_events[0]['reason'], 'matched')

    def test_stale_observation_does_not_override_failed_prediction(self):
        self.update(0., [self.person()])
        self.drift_prediction()
        self.assertEqual(len(self.update(0.7, [self.person(101.)])), 0)
        self.assertEqual(self.tracker.association_events[0]['reason'], 'stale_observation')

    def test_two_competing_tracks_are_not_collapsed_into_one(self):
        initial = self.update(0., [self.person(), self.person(112.)])
        old_ids = set(initial[:, 4])
        self.drift_prediction(0)
        self.drift_prediction(1)
        self.assertEqual(len(self.update(1 / 30., [self.person(101.)])), 0)
        self.assertTrue(self.tracker.association_events)
        self.assertTrue(all(event['reason'] == 'competing_tracks'
                            for event in self.tracker.association_events))
        self.assertEqual({track.track_id for track in self.tracker.lost_stracks}, old_ids)

    def test_two_competing_detections_do_not_receive_same_id(self):
        self.update(0., [self.person()])
        self.drift_prediction()
        output = self.update(1 / 30., [self.person(101.), self.person(103.)])
        self.assertEqual(len(output), 0)
        self.assertTrue(self.tracker.association_events)
        self.assertTrue(all(event['reason'] == 'competing_detections'
                            for event in self.tracker.association_events))

    def test_already_matched_detection_still_blocks_ambiguous_recovery(self):
        initial = self.update(0., [self.person(), self.person(120.)])
        self.drift_prediction(0)
        output = self.update(1 / 30., [self.person(101.), self.person(120.)])
        self.assertEqual(len(output), 1)
        self.assertEqual(output[0, 4], initial[1, 4])
        self.assertTrue(self.tracker.association_events)
        self.assertTrue(all(event['reason'] == 'competing_detections'
                            for event in self.tracker.association_events))

    def test_low_confidence_box_does_not_bypass_standard_weak_matching(self):
        self.update(0., [self.person()])
        self.drift_prediction()
        self.assertEqual(len(self.update(1 / 30., [self.person(101., 0.18)])), 0)
        self.assertEqual(self.tracker.association_events, [])

    def test_raw_input_index_is_preserved_when_low_score_detection_precedes_high_score(self):
        identity = self.update(0., [self.person()])[0, 4]
        self.drift_prediction()
        output = self.update(1 / 30., [self.person(300., 0.18), self.person(101.)])
        self.assertEqual(output[0, 4], identity)
        self.assertEqual(output[0, -1], 1)
        np.testing.assert_allclose(self.tracker.observed_boxes[int(identity)],
                                   [101., 20., 141., 120.])

    def test_normal_match_does_not_reset_motion_or_use_recovery(self):
        identity = self.update(0., [self.person()])[0, 4]
        output = self.update(1 / 30., [self.person(101.)])
        self.assertEqual(output[0, 4], identity)
        self.assertEqual(self.tracker.association_events, [])
        self.assertGreater(self.tracker.tracked_stracks[0].mean[4], 0.)

    def test_reset_discards_observation_history(self):
        self.update(0., [self.person()])
        self.tracker.reset()
        self.assertEqual(self.tracker.observed_boxes, {})
        self.assertEqual(self.tracker.association_events, [])
        self.assertIsNone(self.tracker.current_stamp)


class Tensor(np.ndarray):
    """Small CPU-array adapter for detector results; no inference is run."""

    def cpu(self):
        return self

    def __getitem__(self, key):
        return np.asarray(super().__getitem__(key)).view(Tensor)


class TrackingIdentityTest(unittest.TestCase):
    def test_weak_detection_recovers_existing_track_but_cannot_create_one(self):
        config_path = Path(__file__).resolve().parents[1] / 'config' / 'bytetrack.yaml'
        config = IterableSimpleNamespace(**YAML.load(config_path))
        tracker = BYTETracker(config)

        def detection(confidence):
            return DetectionBoxes(
                np.array([[10., 20., 50., 90., confidence, 0.]], dtype=np.float32),
                orig_shape=(100, 100))

        initial = tracker.update(detection(0.9))
        recovered = tracker.update(detection(0.18))
        self.assertEqual(initial.shape[0], 1)
        self.assertEqual(recovered.shape[0], 1)
        self.assertEqual(initial[0, 4], recovered[0, 4])
        self.assertEqual(BYTETracker(config).update(detection(0.18)).size, 0)

    def test_colors_survive_lost_track_and_are_released_only_on_expiry(self):
        node = SimpleNamespace(
            track_colors={}, BBOX_COLOR_NAMES=PERCEPTION.SocialVlmPerception.BBOX_COLOR_NAMES)
        update = PERCEPTION.SocialVlmPerception.update_track_colors
        update(node, {27, 42}, {27, 42})
        original = dict(node.track_colors)
        update(node, {27, 42}, {42})
        self.assertEqual(node.track_colors, original)
        update(node, {27, 42}, {27, 42})
        self.assertEqual(node.track_colors, original)
        update(node, {42, 90}, {42, 90})
        self.assertNotIn(27, node.track_colors)
        self.assertEqual(node.track_colors[42], original[42])
        self.assertEqual(node.track_colors[90], original[27])

    def test_six_tracks_keep_unique_ids_without_duplicate_colors(self):
        node = SimpleNamespace(
            track_colors={}, BBOX_COLOR_NAMES=PERCEPTION.SocialVlmPerception.BBOX_COLOR_NAMES)
        ids = {10, 20, 30, 40, 50, 60}
        PERCEPTION.SocialVlmPerception.update_track_colors(node, ids, ids)
        self.assertEqual(len(node.track_colors), 5)
        self.assertEqual(len(set(node.track_colors.values())), 5)

    def run_without_depth(self, tracks=None, configure=None):
        box = SimpleNamespace(
            xyxy=np.array([[10., 20., 50., 90.]]).view(Tensor),
            conf=np.array([0.8]).view(Tensor),
            id=np.array([27]).view(Tensor))

        class Boxes(list):
            id = np.array([27]).view(Tensor)

        tracker = SimpleNamespace(
            tracked_stracks=[SimpleNamespace(track_id=27, state=1)], lost_stracks=[])
        node = Mock()
        node.rgb_raw_pub = None
        node.rgb_frames = 0
        node.scene_generation = node.tracks_generation = 0
        node.state_lock = threading.Lock()
        node.tracks = {} if tracks is None else tracks
        node.track_aliases = {}
        node.track_colors = {27: 2}
        node.BBOX_COLOR_NAMES = PERCEPTION.SocialVlmPerception.BBOX_COLOR_NAMES
        node.BBOX_COLORS_BGR = PERCEPTION.SocialVlmPerception.BBOX_COLORS_BGR
        node.update_track_colors = lambda active, visible: (
            PERCEPTION.SocialVlmPerception.update_track_colors(node, active, visible))
        node.nearest_sensor_message.return_value = (None, float('inf'))
        node.camera_info = None
        node.rgb_array.return_value = np.zeros((100, 100, 3), dtype=np.uint8)
        node.yolo_device = 'cpu'
        node.bbox_tracker = None
        node.yolo.predictor.trackers = [tracker]
        node.yolo.track.return_value = [SimpleNamespace(boxes=Boxes([box]))]
        node.target_frame = 'odom'
        node.track_timeout = 6.0
        node.result_keypoints.return_value = None
        node.pose_model_warning_logged = False
        node.make_detection = PERCEPTION.SocialVlmPerception.make_detection
        node.latest_people = {}
        node.latest_observation_sequence = 0
        node.vlm_inflight_pairs = {}
        node.last_vlm_scenes = {}
        node.interaction_cache = {}
        node.person_markers.return_value = []
        node.predicted_trajectory_markers.return_value = []
        node.annotated_pub.get_subscription_count.return_value = 0
        image = Image()
        image.header.stamp.sec = 10
        if configure is not None:
            configure(node, image)
        PERCEPTION.SocialVlmPerception.rgb_callback(node, image)
        return node

    def test_missing_depth_keeps_raw_id_and_publishes_only_2d_observation(self):
        node = self.run_without_depth()
        observation = node.observations_pub.publish.call_args.args[0].people[0]
        self.assertEqual(observation.id, 'person_27')
        self.assertEqual(observation.bbox_color, 'red')
        self.assertTrue(np.isnan(observation.distance_m))
        self.assertEqual(node.people_pub.publish.call_args.args[0].people, [])
        self.assertEqual(node.track_colors, {27: 2})

    def test_nearby_coasted_tracks_are_not_deleted_by_distance(self):
        tracks = {
            10: {'point': (1., 0., 0.), 'velocity': (0., 0., 0.), 'stamp': 9.},
            11: {'point': (1.2, 0., 0.), 'velocity': (0., 0., 0.), 'stamp': 9.},
        }
        node = self.run_without_depth(tracks)
        people = node.people_pub.publish.call_args.args[0].people
        self.assertEqual({person.id for person in people}, {'person_10', 'person_11'})
        node = self.run_without_depth({
            10: {'point': (1., 0., 0.), 'velocity': (0., 0., 0.), 'stamp': 1.}})
        self.assertEqual(node.people_pub.publish.call_args.args[0].people, [])

    def test_reassociated_detection_publishes_one_person_and_uses_old_motion_id(self):
        def configure(node, image):
            node.camera_info = SimpleNamespace(
                header=SimpleNamespace(frame_id='camera'))
            node.nearest_sensor_message.return_value = (image, 0.0)
            node.max_depth_age = 0.1
            node.median_depth.return_value = 2.0
            node.torso_center.return_value = (30., 40.)
            node.point_in_target.return_value = (1.5, 0., 0.)
            node.localize_keypoints.return_value = ([], [], {})
            node.body_yaw_from_keypoints.return_value = (None, 0, 0)
            node.track_velocity.return_value = (1., 0., 0.)

        tracks = {
            10: {'point': (1., 0., 0.), 'velocity': (1., 0., 0.), 'stamp': 9.5}}
        node = self.run_without_depth(tracks, configure)
        people = node.people_pub.publish.call_args.args[0].people
        observations = node.observations_pub.publish.call_args.args[0].people
        self.assertEqual([person.id for person in people], ['person_10'])
        self.assertEqual([obs.id for obs in observations], ['person_10'])
        node.track_velocity.assert_called_once_with(10, (1.5, 0., 0.), 10.)
        self.assertEqual(node.track_aliases, {27: 10})

        # A provisional raw ID must disappear from coasting after a later retry.
        tracks[27] = {'point': (3., 0., 0.), 'velocity': (0., 0., 0.),
                      'stamp': 9.9, 'first_seen': 9.9}
        node = self.run_without_depth(tracks, configure)
        people = node.people_pub.publish.call_args.args[0].people
        self.assertEqual([person.id for person in people], ['person_10'])
        self.assertNotIn(27, node.tracks)
        node.track_velocity.assert_called_once_with(10, (1.5, 0., 0.), 10.)

    def test_coasted_marker_is_dimmed_without_refreshing_measurement_stamp(self):
        def configure(node, image):
            marker = Marker()
            marker.color.a = 1.0
            node.person_markers.side_effect = lambda *args: [marker]
            node.track_timeout = 1.0

        state = {'point': (1., 0., 0.), 'velocity': (0., 0., 0.), 'stamp': 9.5}
        node = self.run_without_depth({10: state}, configure)
        markers = node.markers_pub.publish.call_args.args[0].markers
        self.assertAlmostEqual(markers[1].color.a, 0.3)
        self.assertEqual(node.tracks[10]['stamp'], 9.5)

        expired = dict(state, stamp=8.9)
        node = self.run_without_depth({10: expired}, configure)
        self.assertEqual(node.people_pub.publish.call_args.args[0].people, [])

    def test_vlm_renders_assigned_color_without_3d_confirmation(self):
        node = SimpleNamespace()
        observations = PeopleObservations()
        obs = PersonObservation()
        obs.id, obs.bbox_color = 'person_27', 'red'
        obs.bbox_x_min, obs.bbox_y_min = 5., 5.
        obs.bbox_x_max, obs.bbox_y_max = 20., 25.
        observations.people.append(obs)
        image, signature = VLM.SocialVlmInteraction.render_labels(
            node, np.zeros((30, 30, 3), dtype=np.uint8), observations)
        self.assertEqual(signature, (VLM.TrackIdentity(27, 'person_27', 'red'),))
        self.assertEqual(image[5, 5].tolist(), [0, 0, 255])
        obs.bbox_color = ''
        observations.people = [obs]
        _, signature = VLM.SocialVlmInteraction.render_labels(node, image, observations)
        self.assertEqual(signature, ())


class ReassociationTest(unittest.TestCase):
    def setUp(self):
        self.tracks = {
            52: {'point': (1., 0., 0.), 'velocity': (1., 0., 0.), 'stamp': 9.5}}

    def resolve(self, measurements, tracks=None, aliases=None, stamp=10.):
        return PERCEPTION.reassociate_tracks(
            self.tracks if tracks is None else tracks,
            aliases or {}, measurements, stamp, 1.0)

    def test_new_raw_id_keeps_stable_identity_and_motion_history(self):
        state = self.tracks[52]
        self.assertEqual(self.resolve({57: (1.5, 0., 0.)}), {57: 52})
        self.assertIs(self.tracks[52], state)
        self.assertEqual(self.resolve(
            {57: (1.6, 0., 0.)}, aliases={57: 52}), {57: 52})

    def test_provisional_id_can_retry_after_initial_3d_gate_failure(self):
        tracks = dict(self.tracks)
        tracks[57] = {'point': (3., 0., 0.), 'velocity': (0., 0., 0.),
                      'stamp': 9.9, 'first_seen': 9.9}
        self.assertEqual(self.resolve({57: (1.5, 0., 0.)}, tracks=tracks), {57: 52})
        tracks[57]['first_seen'] = 9.4
        self.assertEqual(self.resolve({57: (1.5, 0., 0.)}, tracks=tracks), {57: 57})

    def test_retry_does_not_merge_people_previously_measured_together(self):
        tracks = dict(self.tracks)
        tracks[57] = {'point': (1.1, 0., 0.), 'velocity': (0., 0., 0.),
                      'stamp': 9.5, 'first_seen': 9.5}
        self.assertEqual(self.resolve({57: (1.5, 0., 0.)}, tracks=tracks), {57: 57})

    def test_no_merge_for_far_expired_or_missing_depth_measurement(self):
        self.assertEqual(self.resolve({57: (3., 0., 0.)}), {57: 57})
        self.assertEqual(self.resolve({57: None}), {57: 57})
        self.assertEqual(self.resolve(
            {57: (2.5, 0., 0.)}, stamp=11.), {57: 57})

    def test_simultaneously_visible_people_are_never_merged(self):
        measurements = {52: None, 57: (1.5, 0., 0.)}
        self.assertEqual(self.resolve(measurements), {52: 52, 57: 57})
        self.assertEqual(self.resolve(measurements, aliases={57: 52}),
                         {52: 52, 57: 57})
        self.assertEqual(self.resolve(
            {57: None, 60: None}, aliases={57: 52, 60: 52}), {57: 57, 60: 60})

    def test_ambiguous_matches_are_rejected_in_both_directions(self):
        self.assertEqual(self.resolve({57: (1.5, 0., 0.), 60: (1.6, 0., 0.)}),
                         {57: 57, 60: 60})
        tracks = dict(self.tracks)
        tracks[53] = dict(self.tracks[52])
        self.assertEqual(self.resolve({57: (1.5, 0., 0.)}, tracks=tracks), {57: 57})


class VlmWindowTest(unittest.TestCase):
    def make_node(self):
        return SimpleNamespace(
            lock=threading.Lock(), last_sampled_stamp_sec=None,
            frame_interval_s=0.5, frame_count=4, frame_buffer=deque(maxlen=4),
            is_busy=False, work_queue=queue.Queue(maxsize=1),
            get_logger=lambda: Mock())

    def sample(self, node, stamp, ids=(27,), color='red'):
        header = Image().header
        header.stamp.sec = int(stamp)
        header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
        signature = tuple(VLM.TrackIdentity(i, f'person_{i}', color) for i in ids)
        VLM.SocialVlmInteraction.update_rolling_buffer(
            node, header, np.zeros((2, 2, 3), dtype=np.uint8), signature)

    def test_four_consistent_samples_dispatch_once(self):
        node = self.make_node()
        for stamp in (1., 1.5, 2., 2.5):
            self.sample(node, stamp)
        self.assertEqual(node.work_queue.qsize(), 1)
        self.assertEqual(node.work_queue.get().signature[0].track_id, 27)

    def test_id_change_empty_scene_and_color_change_block_dispatch(self):
        for third_ids, third_color in (((42,), 'red'), ((), 'red'), ((27,), 'blue')):
            with self.subTest(ids=third_ids, color=third_color):
                node = self.make_node()
                self.sample(node, 1.)
                self.sample(node, 1.5)
                self.sample(node, 2., third_ids, third_color)
                self.sample(node, 2.5)
                self.assertTrue(node.work_queue.empty())
                for stamp in (3., 3.5, 4.):
                    self.sample(node, stamp)
                self.assertEqual(node.work_queue.qsize(), 1)

    def test_camera_gap_and_clock_reset_discard_old_window(self):
        for next_stamp in (10., 0.):
            node = self.make_node()
            for stamp in (1., 1.5, 2.):
                self.sample(node, stamp)
            self.sample(node, next_stamp)
            self.assertEqual(len(node.frame_buffer), 1)
            self.assertTrue(node.work_queue.empty())


if __name__ == '__main__':
    unittest.main()
