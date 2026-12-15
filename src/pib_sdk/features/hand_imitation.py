"""Native joint-space finger and thumb mapping for camera-based hand imitation.

Converts the 21 MediaPipe hand landmarks emitted by ``hand_tracking_fast``
(``/detections/hand_tracking_fast``) into canonical joint-space target angles
(radians) for pib's six hand joints per side:

- ``index_{side}_stretch``, ``middle_{side}_stretch``, ``ring_{side}_stretch``,
  ``pinky_{side}_stretch`` (canonical ``0..pi/2 rad``, i.e. ``0..90 deg``)
- ``thumb_{side}_stretch`` (canonical ``0..pi/2 rad``, i.e. ``0..90 deg``)
- ``thumb_{side}_opposition`` (canonical ``0..2*pi/3 rad``, i.e. ``0..120 deg``)

All outputs live strictly in native joint space: ``min_rad`` (``0.0 rad``) is
the fully open/stretched endstop and ``max_rad`` is the fully closed/opposed
endstop. Per-motor ``zero_rad``, transmission ``ratio``, polarity, and
calibration offsets stay owned by ``motor_control``'s ``JointTable`` and are
never duplicated here.

Three-stage pipeline
--------------------
1. **Isotropic 3D reconstruction** (:func:`isotropic_hand_landmarks`):
   ``hand_tracking_fast`` publishes ``keypoint_x`` and ``keypoint_y`` in
   full-frame pixels (whose spans scale linearly with the hand crop's
   ``roi_size``), while ``keypoint_z`` is crop-relative (``rrn_lms_z / 224``).
   Multiplying ``keypoint_z`` by ``roi_size`` (or :func:`estimate_roi_size` as
   fallback when ``roi_size`` is absent) restores isotropic 3D coordinates that
   are invariant to camera distance.
2. **Biomechanical closure metrics** (:func:`landmarks_to_finger_closures`):
   Each of the four fingers uses 3-joint cumulative flexion
   ``theta_MCP + theta_PIP + theta_DIP``, mirroring pib's mechanically coupled
   MCP/PIP/DIP finger linkage (``1 : 13/18 : 8/18``). Thumb stretch uses
   cumulative flexion along ``CMC -> MCP -> IP -> TIP``, and thumb opposition
   uses the palm-normalized distance ``dist(THUMB_TIP, PINKY_MCP) /
   dist(INDEX_MCP, PINKY_MCP)``. Each metric is linearly normalized over
   calibrated open/closed thresholds into ``u in [0.0, 1.0]``.
3. **Smoothing, endpoint snap, and joint-space mapping**
   (:class:`HandImitationMapper` / :func:`landmarks_to_hand_joints`):
   Optional per-joint EMA smoothing suppresses landmark jitter, soft endpoint
   snapping guarantees exact ``min_rad`` / ``max_rad`` reachability, and
   ``min_rad + u * (max_rad - min_rad)`` maps symmetrically onto both hands
   using either live operational limits from ``GET /joints``
   (:func:`load_hand_joint_limits`) or the bundled :mod:`pib_sdk.joint_limits`.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from pib_sdk.backend import BackendClient, BackendError
from pib_sdk.joint_limits import limits_rad

#: Expected MediaPipe hand landmark count.
HAND_LANDMARK_COUNT = 21

#: Directed landmark index chains ``(wrist, mcp, pip, dip, tip)`` per finger.
FINGER_CHAINS: dict[str, tuple[int, int, int, int, int]] = {
    "index": (0, 5, 6, 7, 8),
    "middle": (0, 9, 10, 11, 12),
    "ring": (0, 13, 14, 15, 16),
    "pinky": (0, 17, 18, 19, 20),
}

#: Directed landmark index chain ``(cmc, mcp, ip, tip)`` for thumb flexion.
THUMB_CHAIN: tuple[int, int, int, int] = (1, 2, 3, 4)

#: Landmark indices bounding the palm, matching ``hand_tracking_fast``'s ROI box.
PALM_LANDMARK_INDICES: tuple[int, ...] = (0, 1, 2, 3, 5, 6, 9, 10, 13, 14, 17, 18)

#: Canonical per-hand closure keys (side-independent).
CLOSURE_KEYS: tuple[str, ...] = (
    "index_stretch",
    "middle_stretch",
    "ring_stretch",
    "pinky_stretch",
    "thumb_stretch",
    "thumb_opposition",
)

_CLOSURE_TO_JOINT_PARTS: tuple[tuple[str, str, str], ...] = (
    ("index_stretch", "index", "stretch"),
    ("middle_stretch", "middle", "stretch"),
    ("ring_stretch", "ring", "stretch"),
    ("pinky_stretch", "pinky", "stretch"),
    ("thumb_stretch", "thumb", "stretch"),
    ("thumb_opposition", "thumb", "opposition"),
)

Point3 = tuple[float, float, float]


@dataclass(frozen=True)
class HandImitationConfig:
    """Calibration thresholds and filter parameters for hand imitation.

    Defaults are biomechanically derived for isotropic 3D MediaPipe hand
    landmarks and can be overridden with robot- or dataset-specific thresholds.
    """

    #: 3-joint cumulative finger flexion (rad) at or below which a finger maps to ``0.0``.
    finger_open_rad: float = math.radians(25.0)
    #: 3-joint cumulative finger flexion (rad) at or above which a finger maps to ``1.0``.
    finger_closed_rad: float = math.radians(185.0)
    #: Cumulative thumb flexion ``theta_MCP + theta_IP`` (rad) for open thumb stretch.
    thumb_stretch_open_rad: float = math.radians(20.0)
    #: Cumulative thumb flexion ``theta_MCP + theta_IP`` (rad) for closed thumb stretch.
    thumb_stretch_closed_rad: float = math.radians(110.0)
    #: Palm-normalized ``dist(THUMB_TIP, PINKY_MCP) / dist(INDEX_MCP, PINKY_MCP)`` when abducted.
    thumb_opposition_open_ratio: float = 1.45
    #: Palm-normalized ``dist(THUMB_TIP, PINKY_MCP) / dist(INDEX_MCP, PINKY_MCP)`` when opposed.
    thumb_opposition_closed_ratio: float = 0.75
    #: Exponential moving average smoothing factor in ``(0.0, 1.0]`` (``1.0`` disables EMA).
    ema_alpha: float = 0.40
    #: Soft snap margin near ``0.0`` and ``1.0`` in ``[0.0, 0.25)`` so endstops lock cleanly.
    endpoint_snap: float = 0.03

    def __post_init__(self) -> None:
        numeric_fields = (
            ("finger_open_rad", self.finger_open_rad),
            ("finger_closed_rad", self.finger_closed_rad),
            ("thumb_stretch_open_rad", self.thumb_stretch_open_rad),
            ("thumb_stretch_closed_rad", self.thumb_stretch_closed_rad),
            ("thumb_opposition_open_ratio", self.thumb_opposition_open_ratio),
            ("thumb_opposition_closed_ratio", self.thumb_opposition_closed_ratio),
            ("ema_alpha", self.ema_alpha),
            ("endpoint_snap", self.endpoint_snap),
        )
        for name, value in numeric_fields:
            if not math.isfinite(float(value)):
                raise ValueError(f"{name} must be finite, got {value!r}")
        if self.finger_open_rad >= self.finger_closed_rad:
            raise ValueError(
                "finger_open_rad must be strictly less than finger_closed_rad "
                f"({self.finger_open_rad} >= {self.finger_closed_rad})"
            )
        if self.thumb_stretch_open_rad >= self.thumb_stretch_closed_rad:
            raise ValueError(
                "thumb_stretch_open_rad must be strictly less than thumb_stretch_closed_rad "
                f"({self.thumb_stretch_open_rad} >= {self.thumb_stretch_closed_rad})"
            )
        if self.thumb_opposition_closed_ratio >= self.thumb_opposition_open_ratio:
            raise ValueError(
                "thumb_opposition_closed_ratio must be strictly less than "
                "thumb_opposition_open_ratio "
                f"({self.thumb_opposition_closed_ratio} >= {self.thumb_opposition_open_ratio})"
            )
        if not (0.0 < self.ema_alpha <= 1.0):
            raise ValueError(f"ema_alpha must lie in (0.0, 1.0], got {self.ema_alpha!r}")
        if not (0.0 <= self.endpoint_snap < 0.25):
            raise ValueError(f"endpoint_snap must lie in [0.0, 0.25), got {self.endpoint_snap!r}")


def _validate_side(side: str) -> str:
    normalized = str(side).strip().lower()
    if normalized not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    return normalized


def _sub(a: Point3, b: Point3) -> Point3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm(v: Point3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _dist(a: Point3, b: Point3) -> float:
    return _norm(_sub(a, b))


def _angle_between(u: Point3, v: Point3) -> float:
    nu = _norm(u)
    nv = _norm(v)
    if nu < 1e-9 or nv < 1e-9:
        return 0.0
    cos_a = (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]) / (nu * nv)
    return math.acos(max(-1.0, min(1.0, cos_a)))


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, value))


def _snap_endpoint(value: float, snap: float) -> float:
    clamped = _clamp01(value)
    if snap <= 0.0:
        return clamped
    if clamped < snap:
        return 0.0
    if clamped > 1.0 - snap:
        return 1.0
    return clamped


def _validate_points(points: Sequence[Point3]) -> None:
    if len(points) != HAND_LANDMARK_COUNT:
        raise ValueError(f"expected {HAND_LANDMARK_COUNT} hand landmarks, got {len(points)}")


def hand_joint_keys(side: str) -> tuple[str, ...]:
    """Return the six stable joint keys driven on ``side`` (``'left'`` or ``'right'``)."""
    resolved = _validate_side(side)
    return tuple(f"{part}_{resolved}_{motion}" for _, part, motion in _CLOSURE_TO_JOINT_PARTS)


def estimate_roi_size(
    keypoint_x: Sequence[float],
    keypoint_y: Sequence[float],
    frame_width: float,
) -> float:
    """Estimate ``hand_tracking_fast``'s normalized crop size from 2D palm landmarks.

    Mirrors ``sqn_rr_size = 2 * max(width, height)`` over the 12 palm-box
    landmarks used on the OAK device, clamped to ``[0.05, 1.0]``. Used only
    when the detection message does not carry an explicit ``roi_size`` scalar.
    """
    fw = float(frame_width)
    if not math.isfinite(fw) or fw <= 0.0:
        raise ValueError(f"frame_width must be finite and positive, got {frame_width!r}")
    if len(keypoint_x) != HAND_LANDMARK_COUNT or len(keypoint_y) != HAND_LANDMARK_COUNT:
        raise ValueError(
            f"keypoint_x and keypoint_y must each contain {HAND_LANDMARK_COUNT} values"
        )
    xs = [float(keypoint_x[i]) for i in PALM_LANDMARK_INDICES]
    ys = [float(keypoint_y[i]) for i in PALM_LANDMARK_INDICES]
    if not all(math.isfinite(v) for v in (*xs, *ys)):
        raise ValueError("palm landmark coordinates must be finite")
    span = max(max(xs) - min(xs), max(ys) - min(ys)) / fw
    return max(0.05, min(1.0, 2.0 * span))


def isotropic_hand_landmarks(
    keypoint_x: Sequence[float],
    keypoint_y: Sequence[float],
    keypoint_z: Sequence[float],
    *,
    frame_width: float,
    roi_size: float | None = None,
) -> list[Point3]:
    """Reconstruct 21 isotropic 3D landmarks in full-frame-width scale.

    ``keypoint_x`` and ``keypoint_y`` are published-frame pixel coordinates;
    ``keypoint_z`` is the crop-relative depth (``rrn_lms_z / 224``). Multiplying
    ``keypoint_z`` by ``roi_size`` aligns all three axes onto a single geometric
    scale independent of distance to the camera.
    """
    fw = float(frame_width)
    if not math.isfinite(fw) or fw <= 0.0:
        raise ValueError(f"frame_width must be finite and positive, got {frame_width!r}")
    if (
        len(keypoint_x) != HAND_LANDMARK_COUNT
        or len(keypoint_y) != HAND_LANDMARK_COUNT
        or len(keypoint_z) != HAND_LANDMARK_COUNT
    ):
        raise ValueError(
            f"keypoint_x, keypoint_y, and keypoint_z must each contain {HAND_LANDMARK_COUNT} values"
        )
    if roi_size is not None:
        z_scale = float(roi_size)
        if not math.isfinite(z_scale) or z_scale <= 0.0:
            raise ValueError(
                f"roi_size must be finite and positive when provided, got {roi_size!r}"
            )
    else:
        z_scale = estimate_roi_size(keypoint_x, keypoint_y, fw)

    points: list[Point3] = []
    for index in range(HAND_LANDMARK_COUNT):
        x = float(keypoint_x[index])
        y = float(keypoint_y[index])
        z = float(keypoint_z[index])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            raise ValueError(f"landmark {index} contains non-finite coordinates")
        points.append((x / fw, y / fw, z * z_scale))
    return points


def finger_flexion_rad(points: Sequence[Point3], finger: str) -> float:
    """Return 3-joint cumulative flexion ``theta_MCP + theta_PIP + theta_DIP`` in radians."""
    _validate_points(points)
    chain = FINGER_CHAINS.get(finger)
    if chain is None:
        raise ValueError(f"unknown finger {finger!r}; expected one of {tuple(FINGER_CHAINS)}")
    wrist, mcp, pip, dip, tip = chain
    s0 = _sub(points[mcp], points[wrist])
    s1 = _sub(points[pip], points[mcp])
    s2 = _sub(points[dip], points[pip])
    s3 = _sub(points[tip], points[dip])
    return _angle_between(s0, s1) + _angle_between(s1, s2) + _angle_between(s2, s3)


def thumb_flexion_rad(points: Sequence[Point3]) -> float:
    """Return cumulative thumb flexion ``theta_MCP + theta_IP`` along ``CMC->MCP->IP->TIP``."""
    _validate_points(points)
    cmc, mcp, ip, tip = THUMB_CHAIN
    s0 = _sub(points[mcp], points[cmc])
    s1 = _sub(points[ip], points[mcp])
    s2 = _sub(points[tip], points[ip])
    return _angle_between(s0, s1) + _angle_between(s1, s2)


def thumb_opposition_ratio(points: Sequence[Point3]) -> float:
    """Return palm-normalized ``dist(THUMB_TIP, PINKY_MCP) / dist(INDEX_MCP, PINKY_MCP)``."""
    _validate_points(points)
    palm_width = _dist(points[5], points[17])
    if palm_width < 1e-9:
        palm_width = _dist(points[0], points[9])
    if palm_width < 1e-9:
        return 0.0
    return _dist(points[4], points[17]) / palm_width


def landmarks_to_finger_closures(
    points: Sequence[Point3],
    *,
    config: HandImitationConfig | None = None,
) -> dict[str, float]:
    """Compute raw normalized closures ``u in [0.0, 1.0]`` from isotropic 3D landmarks."""
    _validate_points(points)
    cfg = config if config is not None else HandImitationConfig()

    closures: dict[str, float] = {}
    finger_span = cfg.finger_closed_rad - cfg.finger_open_rad
    for finger in FINGER_CHAINS:
        theta = finger_flexion_rad(points, finger)
        closures[f"{finger}_stretch"] = _clamp01((theta - cfg.finger_open_rad) / finger_span)

    thumb_theta = thumb_flexion_rad(points)
    thumb_span = cfg.thumb_stretch_closed_rad - cfg.thumb_stretch_open_rad
    closures["thumb_stretch"] = _clamp01((thumb_theta - cfg.thumb_stretch_open_rad) / thumb_span)

    opp_ratio = thumb_opposition_ratio(points)
    opp_span = cfg.thumb_opposition_open_ratio - cfg.thumb_opposition_closed_ratio
    closures["thumb_opposition"] = _clamp01(
        (cfg.thumb_opposition_open_ratio - opp_ratio) / opp_span
    )
    return closures


def load_hand_joint_limits(
    backend: BackendClient | None = None,
) -> dict[str, tuple[float, float]]:
    """Return operational ``(min_rad, max_rad)`` for all 12 hand joints.

    Starts from the canonical release catalogue (:func:`pib_sdk.joint_limits.limits_rad`)
    and, when ``backend`` is supplied, overlays live per-robot operational limits
    from ``GET /joints``. Backend errors or malformed entries fall back cleanly
    to the canonical limits without raising.
    """
    all_keys = (*hand_joint_keys("left"), *hand_joint_keys("right"))
    resolved: dict[str, tuple[float, float]] = {key: limits_rad(key) for key in all_keys}
    if backend is None:
        return resolved

    try:
        entries = backend.list_joints()
    except (BackendError, OSError, ValueError, TypeError):
        return resolved

    for item in entries:
        if not isinstance(item, Mapping):
            continue
        key = item.get("key")
        if key not in resolved:
            continue
        try:
            low = float(item["minRad"])
            high = float(item["maxRad"])
        except (KeyError, TypeError, ValueError):
            continue
        if math.isfinite(low) and math.isfinite(high) and low <= high:
            resolved[key] = (low, high)
    return resolved


def _resolve_side_limits(
    side: str,
    joint_limits: Mapping[str, tuple[float, float]] | None,
) -> dict[str, tuple[float, float]]:
    keys = hand_joint_keys(side)
    resolved: dict[str, tuple[float, float]] = {}
    for key in keys:
        if joint_limits is not None and key in joint_limits:
            low, high = float(joint_limits[key][0]), float(joint_limits[key][1])
            if not (math.isfinite(low) and math.isfinite(high) and low <= high):
                raise ValueError(f"invalid joint limits for {key!r}: {(low, high)!r}")
            resolved[key] = (low, high)
        else:
            resolved[key] = limits_rad(key)
    return resolved


def landmarks_to_hand_joints(
    keypoint_x: Sequence[float],
    keypoint_y: Sequence[float],
    keypoint_z: Sequence[float],
    *,
    side: str,
    frame_width: float,
    roi_size: float | None = None,
    config: HandImitationConfig | None = None,
    joint_limits: Mapping[str, tuple[float, float]] | None = None,
) -> dict[str, float]:
    """Stateless one-shot conversion from 21 hand landmarks to native joint radians.

    Applies isotropic 3D scaling, biomechanical closure calculation, endpoint
    snapping, and linear mapping onto ``[min_rad, max_rad]`` for all six hand
    joints on ``side`` (``'left'`` or ``'right'``).
    """
    resolved_side = _validate_side(side)
    cfg = config if config is not None else HandImitationConfig()
    points = isotropic_hand_landmarks(
        keypoint_x,
        keypoint_y,
        keypoint_z,
        frame_width=frame_width,
        roi_size=roi_size,
    )
    closures = landmarks_to_finger_closures(points, config=cfg)
    limits = _resolve_side_limits(resolved_side, joint_limits)

    targets: dict[str, float] = {}
    for closure_key, part, motion in _CLOSURE_TO_JOINT_PARTS:
        joint_key = f"{part}_{resolved_side}_{motion}"
        low, high = limits[joint_key]
        u = _snap_endpoint(closures[closure_key], cfg.endpoint_snap)
        targets[joint_key] = low + u * (high - low)
    return targets


class HandImitationMapper:
    """Stateful native joint-space hand mapper with per-joint EMA smoothing.

    Maintains independent smoothing state for the robot's ``left`` and ``right``
    hands and caches per-robot operational joint limits loaded once from
    ``backend`` (or :mod:`pib_sdk.joint_limits` when offline).
    """

    def __init__(
        self,
        *,
        config: HandImitationConfig | None = None,
        joint_limits: Mapping[str, tuple[float, float]] | None = None,
        backend: BackendClient | None = None,
    ) -> None:
        self.config = config if config is not None else HandImitationConfig()
        base_limits = load_hand_joint_limits(backend)
        if joint_limits is not None:
            for side in ("left", "right"):
                for key, pair in _resolve_side_limits(side, joint_limits).items():
                    if key in joint_limits:
                        base_limits[key] = pair
        self._joint_limits: dict[str, tuple[float, float]] = base_limits
        self._smoothed: dict[str, dict[str, float]] = {"left": {}, "right": {}}

    @property
    def joint_limits(self) -> dict[str, tuple[float, float]]:
        """Copy of the active ``(min_rad, max_rad)`` map for all 12 hand joints."""
        return dict(self._joint_limits)

    def reset(self, side: str | None = None) -> None:
        """Clear EMA filter state for ``'left'``, ``'right'``, or both sides."""
        if side is None:
            self._smoothed["left"].clear()
            self._smoothed["right"].clear()
            return
        resolved = _validate_side(side)
        self._smoothed[resolved].clear()

    def map_hand(
        self,
        keypoint_x: Sequence[float],
        keypoint_y: Sequence[float],
        keypoint_z: Sequence[float],
        *,
        side: str,
        frame_width: float,
        roi_size: float | None = None,
    ) -> dict[str, float]:
        """Map one detected hand frame into smoothed native joint radians."""
        resolved_side = _validate_side(side)
        points = isotropic_hand_landmarks(
            keypoint_x,
            keypoint_y,
            keypoint_z,
            frame_width=frame_width,
            roi_size=roi_size,
        )
        raw_closures = landmarks_to_finger_closures(points, config=self.config)

        alpha = self.config.ema_alpha
        state = self._smoothed[resolved_side]
        targets: dict[str, float] = {}
        for closure_key, part, motion in _CLOSURE_TO_JOINT_PARTS:
            raw_u = raw_closures[closure_key]
            prev_u = state.get(closure_key)
            filtered_u = raw_u if prev_u is None else (alpha * raw_u + (1.0 - alpha) * prev_u)
            state[closure_key] = filtered_u

            snapped_u = _snap_endpoint(filtered_u, self.config.endpoint_snap)
            joint_key = f"{part}_{resolved_side}_{motion}"
            low, high = self._joint_limits[joint_key]
            targets[joint_key] = low + snapped_u * (high - low)
        return targets


__all__ = [
    "CLOSURE_KEYS",
    "FINGER_CHAINS",
    "HAND_LANDMARK_COUNT",
    "PALM_LANDMARK_INDICES",
    "THUMB_CHAIN",
    "HandImitationConfig",
    "HandImitationMapper",
    "estimate_roi_size",
    "finger_flexion_rad",
    "hand_joint_keys",
    "isotropic_hand_landmarks",
    "landmarks_to_finger_closures",
    "landmarks_to_hand_joints",
    "load_hand_joint_limits",
    "thumb_flexion_rad",
    "thumb_opposition_ratio",
]
