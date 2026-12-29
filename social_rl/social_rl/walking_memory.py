"""Observation-driven walking zones during camera loss (deployment only)."""

from dataclasses import dataclass, replace
import math


@dataclass(frozen=True)
class WalkingMemoryConfig:
    # Seconds, > 0, default 5: delete after this age of the last real detection.
    prediction_seconds: float = 5.0
    # Seconds, > 0: require continuous separation before releasing a lost track.
    clear_seconds: float = 0.5
    # Metres, > 0, default 1: early release requires distance above this value.
    clear_distance_m: float = 1.0

    def __post_init__(self):
        for name, value in vars(self).items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and > 0')


@dataclass
class _Track:
    stamp: float
    zone: object
    velocity: tuple
    previous_distance: float = None
    clear_since: float = None


class WalkingMemory:
    """Predict from fixed-frame measurements until separation or timeout."""

    def __init__(self, config=None):
        self.config = config or WalkingMemoryConfig()
        self._tracks = {}
        self._observed_stamps = {}
        self._last_now = None

    def observe(self, track_id, stamp, zone, velocity):
        """Accept only matched RGB/3-D measurements in a fixed odometry frame."""
        if stamp <= self._observed_stamps.get(track_id, -math.inf):
            return
        if not math.isfinite(stamp):
            return
        if zone is None or zone.scene_type != 'walking':
            self._observed_stamps[track_id] = stamp
            self._tracks.pop(track_id, None)
            return
        values = (stamp, *velocity, *zone.trajectory_of_zone[0].center)
        if not all(math.isfinite(value) for value in values):
            return
        self._observed_stamps[track_id] = stamp
        self._tracks[track_id] = _Track(stamp, zone, velocity)

    def update(self, now, transform_zone):
        """Return zones using current odom -> base_link TF for distances."""
        cfg = self.config
        gap = None if self._last_now is None else now - self._last_now
        if gap is not None and gap < 0.0:
            self._tracks.clear()  # Simulation clock reset starts a new scene.
            self._observed_stamps.clear()
        self._last_now = now
        zones = []
        for track_id, track in list(self._tracks.items()):
            age = now - track.stamp
            if age < -0.25:
                del self._tracks[track_id]
                self._observed_stamps.pop(track_id, None)
                continue
            if age >= cfg.prediction_seconds:
                del self._tracks[track_id]
                continue
            elapsed = max(0.0, age)
            sample = track.zone.trajectory_of_zone[0]
            vx, vy = track.velocity
            predicted = replace(sample, center=(
                sample.center[0] + vx * elapsed,
                sample.center[1] + vy * elapsed))
            zone = transform_zone(replace(
                track.zone, trajectory_of_zone=(predicted,)))
            relative = zone.trajectory_of_zone[0]
            distance = math.hypot(*relative.center)
            previous = track.previous_distance
            # Both endpoints must be > 1 m. Ignore floating-point rotation
            # noise (1 micrometre); a missing tick breaks continuous evidence.
            receding = (previous is not None
                        and previous > cfg.clear_distance_m
                        and distance > cfg.clear_distance_m
                        and distance > previous + 1e-6
                        and gap is not None and 0.0 < gap <= cfg.clear_seconds)
            if receding:
                if track.clear_since is None:
                    track.clear_since = now - gap
                if now - track.clear_since >= cfg.clear_seconds - 1e-9:
                    del self._tracks[track_id]
                    continue
            else:
                track.clear_since = None
            track.previous_distance = distance
            zones.append(zone)
        return tuple(zones)
