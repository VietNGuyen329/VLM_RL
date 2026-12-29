"""ByteTrack adapter using RGB acquisition time, without global Kalman changes."""

import json
import math

import numpy as np
from ultralytics.trackers.byte_tracker import BYTETracker
from ultralytics.trackers.utils.kalman_filter import KalmanFilterXYAH
from ultralytics.trackers.utils import matching
from ultralytics.utils import LOGGER


class TimestampKalmanFilter(KalmanFilterXYAH):
    """Keep upstream state units (pixels/nominal frame), use actual elapsed time."""

    def __init__(self):
        super().__init__()
        self.frame_step = 1.0

    def predict(self, mean, covariance):
        step = self.frame_step
        motion = np.eye(8)
        motion[:4, 4:] = np.eye(4) * step
        height = max(abs(float(mean[3])), 1e-6)
        position_var = np.square([
            self._std_weight_position * height,
            self._std_weight_position * height, 1e-2,
            self._std_weight_position * height])
        velocity_var = np.square([
            self._std_weight_velocity * height,
            self._std_weight_velocity * height, 1e-5,
            self._std_weight_velocity * height])
        # Continuous position diffusion plus integrated velocity diffusion.
        noise = np.zeros((8, 8))
        noise[:4, :4] = np.diag(position_var * step + velocity_var * step**3 / 3)
        noise[:4, 4:] = np.diag(velocity_var * step**2 / 2)
        noise[4:, :4] = noise[:4, 4:]
        noise[4:, 4:] = np.diag(velocity_var * step)
        return motion @ mean, motion @ covariance @ motion.T + noise


class TimestampByteTracker(BYTETracker):
    """Expire tracks by seconds and predict once per RGB acquisition interval."""

    def __init__(self, args, nominal_fps=30.0, lost_timeout_s=None):
        if not math.isfinite(nominal_fps) or nominal_fps <= 0:
            raise ValueError('tracking_nominal_fps must be finite and > 0')
        self.nominal_fps = nominal_fps
        self.lost_timeout_s = (args.track_buffer / nominal_fps
                               if lost_timeout_s is None else lost_timeout_s)
        if not math.isfinite(self.lost_timeout_s) or self.lost_timeout_s <= 0:
            raise ValueError('tracking_lost_timeout_s must be finite and > 0')
        self.last_stamp = None
        self.pending_stamp = None
        self.seen_at = {}
        self.observed_boxes = {}
        self.association_events = []
        self.current_stamp = None
        self.current_boxes = np.empty((0, 4))
        super().__init__(args)

    # Dimensionless IoUs in [0, 1]. Recovery needs >= 0.60 with the last
    # measured box; any rival with IoU >= 0.30 makes the pairing ambiguous.
    recovery_iou = 0.60
    recovery_competitor_iou = 0.30
    # Seconds since the last measured box. Longer gaps use normal ByteTrack.
    recovery_max_age_s = 0.60

    def get_kalmanfilter(self):
        return TimestampKalmanFilter()

    def set_timestamp(self, stamp):
        self.pending_stamp = float(stamp)

    def multi_predict(self, tracks):
        # STrack.multi_predict uses a class-global filter with fixed dt.
        for track in tracks:
            track.predict()

    def _remove_stale_lost(self, removed):
        # Expiry is applied before association, using acquisition seconds.
        pass

    def _post_first_association(self, strack_pool, detections, u_track,
                                u_detection, activated, refind):
        """Recover a unique recent observation after predicted-box matching fails.

        This is inside ByteTrack association, before weak detections and new ID
        creation. Count rivals across all input boxes and all live identities,
        including already matched and unconfirmed tracks, not just leftovers.
        """
        if not len(u_track) or not len(u_detection):
            return u_track, u_detection
        live = self.tracked_stracks + self.lost_stracks
        history_ids = list(dict.fromkeys(
            track.track_id for track in live
            if track.track_id in self.observed_boxes))
        if not history_ids or not len(self.current_boxes):
            return u_track, u_detection
        overlaps = 1.0 - matching.iou_distance(
            [self.observed_boxes[key] for key in history_ids],
            list(self.current_boxes))
        recent = np.asarray([
            0.0 <= self.current_stamp - self.seen_at[key] <= self.recovery_max_age_s
            for key in history_ids])
        possible = (overlaps >= self.recovery_competitor_iou) & recent[:, None]
        row_for_id = {key: index for index, key in enumerate(history_ids)}
        recovered_tracks, recovered_detections = set(), set()
        for track_index in u_track:
            track = strack_pool[track_index]
            row = row_for_id.get(track.track_id)
            if row is None:
                continue
            for detection_index in u_detection:
                if detection_index in recovered_detections:
                    continue
                detection = detections[detection_index]
                column = int(detection.idx)
                overlap = float(overlaps[row, column])
                if overlap < self.recovery_iou:
                    continue
                reason = 'matched'
                if not recent[row]:
                    reason = 'stale_observation'
                elif np.count_nonzero(possible[row]) != 1:
                    reason = 'competing_detections'
                elif np.count_nonzero(possible[:, column]) != 1:
                    reason = 'competing_tracks'
                elif not track.is_activated:
                    reason = 'unconfirmed_track'
                predicted_box = track.xyxy.copy()
                event = {
                    'stamp': self.current_stamp, 'raw_id': int(track.track_id),
                    'confidence': float(detection.score),
                    'age_s': self.current_stamp - self.seen_at[track.track_id],
                    'observed_iou': overlap,
                    'predicted_iou': float(1.0 - matching.iou_distance(
                        [track], [detection])[0, 0]),
                    'primary_cost': float(self.get_dists([track], [detection])[0, 0]),
                    'predicted_box': predicted_box.tolist(),
                    'detection_box': detection.xyxy.tolist(), 'reason': reason,
                }
                self.association_events.append(event)
                log = LOGGER.info if reason == 'matched' else LOGGER.debug
                log('ByteTrack bbox recovery: ' + json.dumps(event))
                if reason != 'matched':
                    continue
                self._apply_match(track, detection, activated, refind)
                # The prediction failed its original gate. Re-anchor 2-D motion
                # to this observation, preserving ID/lifecycle but relearning
                # velocity instead of propagating the unreliable turn estimate.
                track.mean, track.covariance = track.kalman_filter.initiate(
                    track.convert_coords(detection.tlwh))
                recovered_tracks.add(track_index)
                recovered_detections.add(detection_index)
                break
        return ([index for index in u_track if index not in recovered_tracks],
                [index for index in u_detection if index not in recovered_detections])

    def update(self, results, img=None, **kwargs):
        stamp = self.pending_stamp
        self.pending_stamp = None
        if stamp is None or not math.isfinite(stamp):
            raise ValueError('A finite RGB timestamp is required before update')
        if self.last_stamp is not None and stamp <= self.last_stamp:
            raise ValueError('RGB timestamps must increase; reset on clock restart')
        self.current_stamp = stamp
        self.current_boxes = np.asarray(results.xyxy).copy()
        self.association_events = []
        step = (1.0 if self.last_stamp is None else
                (stamp - self.last_stamp) * self.nominal_fps)
        self.kalman_filter.frame_step = step
        for name in ('tracked_stracks', 'lost_stracks'):
            retained = []
            for track in getattr(self, name):
                if stamp - self.seen_at.get(track.track_id, stamp) > self.lost_timeout_s:
                    track.mark_removed()
                    self.removed_stracks.append(track)
                else:
                    retained.append(track)
            setattr(self, name, retained)
        output = super().update(results, img, **kwargs)
        active = self.tracked_stracks + self.lost_stracks
        for track in self.tracked_stracks:
            if track.frame_id == self.frame_id:
                self.seen_at[track.track_id] = stamp
                self.observed_boxes[track.track_id] = self.current_boxes[int(track.idx)].copy()
        self.seen_at = {track.track_id: self.seen_at[track.track_id]
                        for track in active if track.track_id in self.seen_at}
        self.observed_boxes = {key: box for key, box in self.observed_boxes.items()
                               if key in self.seen_at}
        self.last_stamp = stamp
        return output

    def reset(self):
        super().reset()
        self.last_stamp = self.pending_stamp = None
        self.seen_at.clear()
        self.observed_boxes.clear()
        self.association_events.clear()
        self.current_stamp = None
        self.current_boxes = np.empty((0, 4))
