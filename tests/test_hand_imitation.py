"""Unit tests for native joint-space hand and finger imitation mapping (PR-2443)."""

from __future__ import annotations

import math

import pytest

from pib_sdk.backend import BackendError
from pib_sdk.features.hand_imitation import (
    HAND_LANDMARK_COUNT,
    HandImitationConfig,
    HandImitationMapper,
    estimate_roi_size,
    finger_flexion_rad,
    hand_joint_keys,
    isotropic_hand_landmarks,
    landmarks_to_finger_closures,
    landmarks_to_hand_joints,
    load_hand_joint_limits,
    thumb_flexion_rad,
    thumb_opposition_ratio,
)
from pib_sdk.joint_limits import limits_rad


def _build_hand_3d(
    *,
    finger_angles_deg: dict[str, tuple[float, float, float]] | None = None,
    thumb_flex_deg: tuple[float, float] = (5.0, 5.0),
    thumb_opposed: float = 0.0,
) -> list[tuple[float, float, float]]:
    """Build a biomechanically proportioned 21-landmark 3D hand in normalized crop units.

    Palm lies in the X-Y plane facing +Z (camera):
      - wrist(0) at origin
      - fingers extend along +Y when straight and curl toward +Z (camera)
      - palm width ``dist(index_mcp, pinky_mcp) == 0.25`` crop units
      - ``thumb_opposed`` in ``[0.0, 1.0]`` sweeps the thumb from abducted radial
        position (``0.0``) across the palm toward the pinky MCP (``1.0``)
    """
    scale = 0.25  # 1 palm width = 0.25 crop units (realistic for 224x224 MediaPipe crop)
    pts: list[tuple[float, float, float]] = [(0.0, 0.0, 0.0)] * HAND_LANDMARK_COUNT

    # Wrist and MCP bases
    pts[0] = (0.0, 0.0, 0.0)
    mcps = {
        "index": (5, (0.50 * scale, 1.15 * scale, 0.0), (0.45, 0.28, 0.20)),
        "middle": (9, (0.17 * scale, 1.20 * scale, 0.0), (0.50, 0.32, 0.22)),
        "ring": (13, (-0.17 * scale, 1.15 * scale, 0.0), (0.46, 0.29, 0.20)),
        "pinky": (17, (-0.50 * scale, 1.05 * scale, 0.0), (0.36, 0.22, 0.16)),
    }
    default_angles = (0.0, 0.0, 0.0)

    for finger, (base_idx, mcp_pos, (l1, l2, l3)) in mcps.items():
        pts[base_idx] = mcp_pos
        mcp_d, pip_d, dip_d = (finger_angles_deg or {}).get(finger, default_angles)
        # Palm radial direction from wrist -> mcp in X-Y plane
        dx = mcp_pos[0] - pts[0][0]
        dy = mcp_pos[1] - pts[0][1]
        palm_len = math.hypot(dx, dy)
        ux, uy = dx / palm_len, dy / palm_len

        def _step(
            origin: tuple[float, float, float],
            length: float,
            cum_rad: float,
            dir_x: float = ux,
            dir_y: float = uy,
        ) -> tuple[float, float, float]:
            in_plane = length * math.cos(cum_rad)
            out_z = length * math.sin(cum_rad)
            return (origin[0] + in_plane * dir_x, origin[1] + in_plane * dir_y, origin[2] + out_z)

        a1 = math.radians(mcp_d)
        pip = _step(mcp_pos, l1 * scale, a1)
        a2 = a1 + math.radians(pip_d)
        dip = _step(pip, l2 * scale, a2)
        a3 = a2 + math.radians(dip_d)
        tip = _step(dip, l3 * scale, a3)
        pts[base_idx + 1] = pip
        pts[base_idx + 2] = dip
        pts[base_idx + 3] = tip

    # Thumb chain (CMC=1, MCP=2, IP=3, TIP=4)
    # Sweep thumb base direction smoothly from radial/abducted to across-palm opposed.
    cmc = (0.35 * scale, 0.25 * scale, 0.05 * scale)
    pts[1] = cmc
    # Azimuth in X-Y plane: abducted points toward (+0.85, +0.52), opposed toward (-0.65, +0.76)
    opp = max(0.0, min(1.0, float(thumb_opposed)))
    # Direction vector for CMC->MCP: abducted points radially (+X/+Y), opposed points across/up palm
    dir_open = (0.78, 0.60, 0.14)
    dir_closed = (-0.30, 0.88, 0.37)
    vx = (1.0 - opp) * dir_open[0] + opp * dir_closed[0]
    vy = (1.0 - opp) * dir_open[1] + opp * dir_closed[1]
    vz = (1.0 - opp) * dir_open[2] + opp * dir_closed[2]
    vn = math.sqrt(vx * vx + vy * vy + vz * vz)
    t_dir = (vx / vn, vy / vn, vz / vn)

    # Flexion axis perpendicular to t_dir: curls inward across the palm toward pinky/ring fingers
    bend_dir = (-0.95, 0.0, -0.31) if opp >= 0.5 else (-0.25, 0.0, 0.97)
    # Gram-Schmidt orthogonalize bend_dir against t_dir
    dot = sum(a * b for a, b in zip(bend_dir, t_dir))
    bx = bend_dir[0] - dot * t_dir[0]
    by = bend_dir[1] - dot * t_dir[1]
    bz = bend_dir[2] - dot * t_dir[2]
    bn = math.sqrt(bx * bx + by * by + bz * bz)
    b_dir = (bx / bn, by / bn, bz / bn)

    def _thumb_step(
        origin: tuple[float, float, float], length: float, angle_rad: float
    ) -> tuple[float, float, float]:
        c, s = math.cos(angle_rad), math.sin(angle_rad)
        return (
            origin[0] + length * (c * t_dir[0] + s * b_dir[0]),
            origin[1] + length * (c * t_dir[1] + s * b_dir[1]),
            origin[2] + length * (c * t_dir[2] + s * b_dir[2]),
        )

    mcp_t = _thumb_step(cmc, 0.42 * scale, 0.0)
    a_tmcp = math.radians(thumb_flex_deg[0])
    ip_t = _thumb_step(mcp_t, 0.34 * scale, a_tmcp)
    a_tip = a_tmcp + math.radians(thumb_flex_deg[1])
    tip_t = _thumb_step(ip_t, 0.28 * scale, a_tip)
    pts[2] = mcp_t
    pts[3] = ip_t
    pts[4] = tip_t
    return pts


def _project_to_fast_detection(
    crop_pts: list[tuple[float, float, float]],
    *,
    frame_width: float = 1280.0,
    frame_height: float = 720.0,
    roi_size: float = 0.25,
    center_xy: tuple[float, float] = (0.5, 0.5),
) -> tuple[list[float], list[float], list[float]]:
    """Simulate ``hand_tracking_fast`` output: full-frame pixel XY and crop-relative Z."""
    kx = [center_xy[0] * frame_width + p[0] * roi_size * frame_width for p in crop_pts]
    ky = [center_xy[1] * frame_height + p[1] * roi_size * frame_width for p in crop_pts]
    kz = [p[2] for p in crop_pts]
    return kx, ky, kz


def test_stretched_hand_reaches_exact_zero_open_endstop() -> None:
    # Naturally stretched human hand (small residual 5-8 deg bend per joint)
    natural_open = _build_hand_3d(
        finger_angles_deg={
            "index": (8.0, 7.0, 5.0),
            "middle": (6.0, 6.0, 4.0),
            "ring": (7.0, 8.0, 5.0),
            "pinky": (8.0, 8.0, 5.0),
        },
        thumb_flex_deg=(6.0, 6.0),
        thumb_opposed=0.0,
    )
    kx, ky, kz = _project_to_fast_detection(natural_open, roi_size=0.25)

    for side in ("left", "right"):
        targets = landmarks_to_hand_joints(
            kx, ky, kz, side=side, frame_width=1280.0, roi_size=0.25
        )
        assert set(targets) == set(hand_joint_keys(side))
        for joint_key, rad in targets.items():
            assert rad == pytest.approx(0.0, abs=1e-9), (joint_key, rad)


def test_closed_fist_reaches_exact_max_closed_endstop() -> None:
    fist = _build_hand_3d(
        finger_angles_deg={
            "index": (85.0, 95.0, 50.0),
            "middle": (90.0, 95.0, 55.0),
            "ring": (85.0, 90.0, 50.0),
            "pinky": (80.0, 90.0, 45.0),
        },
        thumb_flex_deg=(65.0, 60.0),
        thumb_opposed=1.0,
    )
    kx, ky, kz = _project_to_fast_detection(fist, roi_size=0.25)

    for side in ("left", "right"):
        targets = landmarks_to_hand_joints(
            kx, ky, kz, side=side, frame_width=1280.0, roi_size=0.25
        )
        for joint_key in hand_joint_keys(side):
            _, expected_max = limits_rad(joint_key)
            assert targets[joint_key] == pytest.approx(expected_max, abs=1e-9), (
                joint_key,
                targets[joint_key],
                expected_max,
            )


def test_distance_invariance_across_roi_size() -> None:
    half_curled = _build_hand_3d(
        finger_angles_deg={
            "index": (45.0, 35.0, 20.0),
            "middle": (50.0, 40.0, 25.0),
            "ring": (40.0, 30.0, 18.0),
            "pinky": (35.0, 25.0, 15.0),
        },
        thumb_flex_deg=(35.0, 30.0),
        thumb_opposed=0.5,
    )
    kx_far, ky_far, kz_far = _project_to_fast_detection(half_curled, roi_size=0.15)
    kx_near, ky_near, kz_near = _project_to_fast_detection(half_curled, roi_size=0.50)

    far_targets = landmarks_to_hand_joints(
        kx_far, ky_far, kz_far, side="right", frame_width=1280.0, roi_size=0.15
    )
    near_targets = landmarks_to_hand_joints(
        kx_near, ky_near, kz_near, side="right", frame_width=1280.0, roi_size=0.50
    )

    for key in hand_joint_keys("right"):
        assert abs(far_targets[key] - near_targets[key]) < 1e-6, (
            key,
            far_targets[key],
            near_targets[key],
        )


def test_roi_size_fallback_keeps_distance_invariance_within_tolerance() -> None:
    half_curled = _build_hand_3d(
        finger_angles_deg={"index": (45.0, 33.0, 20.0)},
        thumb_flex_deg=(30.0, 25.0),
        thumb_opposed=0.45,
    )
    kx_far, ky_far, kz_far = _project_to_fast_detection(half_curled, roi_size=0.18)
    kx_near, ky_near, kz_near = _project_to_fast_detection(half_curled, roi_size=0.45)

    # Without explicit roi_size, estimate_roi_size scales linearly with hand size in pixels
    est_far = estimate_roi_size(kx_far, ky_far, 1280.0)
    est_near = estimate_roi_size(kx_near, ky_near, 1280.0)
    assert est_near / est_far == pytest.approx(0.45 / 0.18, rel=1e-4)

    far_targets = landmarks_to_hand_joints(
        kx_far, ky_far, kz_far, side="left", frame_width=1280.0, roi_size=None
    )
    near_targets = landmarks_to_hand_joints(
        kx_near, ky_near, kz_near, side="left", frame_width=1280.0, roi_size=None
    )
    for key in hand_joint_keys("left"):
        assert abs(far_targets[key] - near_targets[key]) < 1e-4


def test_monotonic_finger_curl_sweep_and_mcp_only_tabletop_response() -> None:
    # Monotonic sweep from 0% to 100% of pib's coupled finger sweep (90/65/40 deg)
    previous = -1.0
    for frac in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0):
        hand = _build_hand_3d(
            finger_angles_deg={"index": (90.0 * frac, 65.0 * frac, 40.0 * frac)}
        )
        kx, ky, kz = _project_to_fast_detection(hand, roi_size=0.25)
        targets = landmarks_to_hand_joints(
            kx, ky, kz, side="right", frame_width=1280.0, roi_size=0.25
        )
        current = targets["index_right_stretch"]
        assert current >= previous - 1e-9
        previous = current

    # Tabletop pose: 90 deg MCP flexion with straight PIP/DIP (legacy _bend_angle was blind here)
    tabletop = _build_hand_3d(finger_angles_deg={"index": (90.0, 0.0, 0.0)})
    kx, ky, kz = _project_to_fast_detection(tabletop, roi_size=0.25)
    tabletop_targets = landmarks_to_hand_joints(
        kx, ky, kz, side="right", frame_width=1280.0, roi_size=0.25
    )
    _, max_rad = limits_rad("index_right_stretch")
    ratio = tabletop_targets["index_right_stretch"] / max_rad
    assert 0.35 <= ratio <= 0.55, (
        f"expected ~40-50% closure for tabletop MCP=90 deg, got {ratio:.3f}"
    )


def test_thumb_stretch_and_opposition_are_independent() -> None:
    # 1. Straight abducted thumb -> both stretch and opposition at 0.0
    open_thumb = _build_hand_3d(thumb_flex_deg=(5.0, 5.0), thumb_opposed=0.0)
    # 2. Flexed but abducted thumb -> stretch high, opposition stays low
    flexed_abducted = _build_hand_3d(thumb_flex_deg=(60.0, 55.0), thumb_opposed=0.0)
    # 3. Straight but opposed thumb -> stretch at 0.0, opposition high
    straight_opposed = _build_hand_3d(thumb_flex_deg=(5.0, 5.0), thumb_opposed=1.0)

    def _map(hand: list[tuple[float, float, float]]) -> dict[str, float]:
        kx, ky, kz = _project_to_fast_detection(hand, roi_size=0.30)
        return landmarks_to_hand_joints(
            kx, ky, kz, side="right", frame_width=1280.0, roi_size=0.30
        )

    t_open = _map(open_thumb)
    t_flex = _map(flexed_abducted)
    t_opp = _map(straight_opposed)

    assert t_open["thumb_right_stretch"] == pytest.approx(0.0, abs=1e-9)
    assert t_open["thumb_right_opposition"] == pytest.approx(0.0, abs=1e-9)

    assert t_flex["thumb_right_stretch"] == pytest.approx(math.pi / 2.0, abs=1e-4)
    assert t_flex["thumb_right_opposition"] < 0.6

    assert t_opp["thumb_right_stretch"] == pytest.approx(0.0, abs=1e-9)
    assert t_opp["thumb_right_opposition"] == pytest.approx(2.0944, abs=1e-4)


def test_left_and_right_hands_are_perfectly_symmetric() -> None:
    pose = _build_hand_3d(
        finger_angles_deg={
            "index": (40.0, 35.0, 20.0),
            "middle": (60.0, 50.0, 30.0),
            "ring": (20.0, 20.0, 10.0),
            "pinky": (75.0, 65.0, 35.0),
        },
        thumb_flex_deg=(40.0, 30.0),
        thumb_opposed=0.6,
    )
    kx, ky, kz = _project_to_fast_detection(pose, roi_size=0.30)
    left = landmarks_to_hand_joints(kx, ky, kz, side="left", frame_width=1280.0, roi_size=0.30)
    right = landmarks_to_hand_joints(kx, ky, kz, side="right", frame_width=1280.0, roi_size=0.30)

    for finger in ("index", "middle", "ring", "pinky", "thumb"):
        assert left[f"{finger}_left_stretch"] == pytest.approx(
            right[f"{finger}_right_stretch"], abs=1e-12
        )
    assert left["thumb_left_opposition"] == pytest.approx(
        right["thumb_right_opposition"], abs=1e-12
    )


def test_ema_smoothing_convergence_endpoint_snap_and_reset() -> None:
    cfg = HandImitationConfig(ema_alpha=0.5, endpoint_snap=0.03)
    mapper = HandImitationMapper(config=cfg)

    open_hand = _build_hand_3d(finger_angles_deg={"index": (0.0, 0.0, 0.0)})
    fist_hand = _build_hand_3d(finger_angles_deg={"index": (90.0, 90.0, 50.0)})
    kx_o, ky_o, kz_o = _project_to_fast_detection(open_hand, roi_size=0.25)
    kx_c, ky_c, kz_c = _project_to_fast_detection(fist_hand, roi_size=0.25)

    # First frame seeds EMA directly to 0.0
    out0 = mapper.map_hand(kx_o, ky_o, kz_o, side="right", frame_width=1280.0, roi_size=0.25)
    assert out0["index_right_stretch"] == pytest.approx(0.0, abs=1e-9)

    # Step to fist: first step should be halfway (alpha=0.5)
    out1 = mapper.map_hand(kx_c, ky_c, kz_c, side="right", frame_width=1280.0, roi_size=0.25)
    _, max_rad = limits_rad("index_right_stretch")
    assert out1["index_right_stretch"] == pytest.approx(0.5 * max_rad, abs=1e-6)

    # After 5 more frames (1 - 0.5^6 = 0.984 > 1 - 0.03), endpoint snap locks to exact max_rad
    out_n = out1
    for _ in range(5):
        out_n = mapper.map_hand(kx_c, ky_c, kz_c, side="right", frame_width=1280.0, roi_size=0.25)
    assert out_n["index_right_stretch"] == pytest.approx(max_rad, abs=1e-9)

    # Reset clears state so an open hand immediately jumps to 0.0 without EMA lag
    mapper.reset("right")
    out_reset = mapper.map_hand(kx_o, ky_o, kz_o, side="right", frame_width=1280.0, roi_size=0.25)
    assert out_reset["index_right_stretch"] == pytest.approx(0.0, abs=1e-9)

    # Resetting one side does not disturb the other side
    mapper.map_hand(kx_c, ky_c, kz_c, side="left", frame_width=1280.0, roi_size=0.25)
    mapper.reset("right")
    out_left = mapper.map_hand(kx_o, ky_o, kz_o, side="left", frame_width=1280.0, roi_size=0.25)
    assert out_left["index_left_stretch"] == pytest.approx(0.5 * max_rad, abs=1e-6)

    mapper.reset()
    out_left_after = mapper.map_hand(
        kx_o, ky_o, kz_o, side="left", frame_width=1280.0, roi_size=0.25
    )
    assert out_left_after["index_left_stretch"] == pytest.approx(0.0, abs=1e-9)


def test_load_hand_joint_limits_from_backend_and_fallback() -> None:
    class _FakeBackend:
        def list_joints(self) -> list[dict[str, object]]:
            return [
                {"key": "index_right_stretch", "minRad": 0.05, "maxRad": 1.40},
                {"key": "thumb_right_opposition", "minRad": 0.10, "maxRad": 1.90},
                {"key": "elbow_right", "minRad": 0.0, "maxRad": 2.35},  # non-hand ignored
                {"key": "pinky_right_stretch", "minRad": 2.0, "maxRad": 0.5},  # inverted ignored
            ]

    limits = load_hand_joint_limits(_FakeBackend())  # type: ignore[arg-type]
    assert limits["index_right_stretch"] == (0.05, 1.40)
    assert limits["thumb_right_opposition"] == (0.10, 1.90)
    assert limits["pinky_right_stretch"] == limits_rad("pinky_right_stretch")
    assert "elbow_right" not in limits

    mapper = HandImitationMapper(backend=_FakeBackend())  # type: ignore[arg-type]
    assert mapper.joint_limits["index_right_stretch"] == (0.05, 1.40)

    open_hand = _build_hand_3d(finger_angles_deg={"index": (0.0, 0.0, 0.0)}, thumb_opposed=0.0)
    fist_hand = _build_hand_3d(finger_angles_deg={"index": (90.0, 90.0, 50.0)}, thumb_opposed=1.0)
    kx_o, ky_o, kz_o = _project_to_fast_detection(open_hand, roi_size=0.25)
    kx_c, ky_c, kz_c = _project_to_fast_detection(fist_hand, roi_size=0.25)

    out_open = mapper.map_hand(kx_o, ky_o, kz_o, side="right", frame_width=1280.0, roi_size=0.25)
    assert out_open["index_right_stretch"] == pytest.approx(0.05, abs=1e-9)
    assert out_open["thumb_right_opposition"] == pytest.approx(0.10, abs=1e-9)

    mapper.reset()
    out_closed = mapper.map_hand(kx_c, ky_c, kz_c, side="right", frame_width=1280.0, roi_size=0.25)
    assert out_closed["index_right_stretch"] == pytest.approx(1.40, abs=1e-9)
    assert out_closed["thumb_right_opposition"] == pytest.approx(1.90, abs=1e-9)

    class _FailingBackend:
        def list_joints(self) -> list[dict[str, object]]:
            raise BackendError("offline")

    fallback = load_hand_joint_limits(_FailingBackend())  # type: ignore[arg-type]
    assert fallback["index_right_stretch"] == limits_rad("index_right_stretch")


def test_validation_errors_and_degenerate_inputs() -> None:
    with pytest.raises(ValueError, match="finger_open_rad"):
        HandImitationConfig(finger_open_rad=2.0, finger_closed_rad=1.0)
    with pytest.raises(ValueError, match="thumb_stretch_open_rad"):
        HandImitationConfig(thumb_stretch_open_rad=2.0, thumb_stretch_closed_rad=1.0)
    with pytest.raises(ValueError, match="thumb_opposition_closed_ratio"):
        HandImitationConfig(thumb_opposition_open_ratio=0.5, thumb_opposition_closed_ratio=1.0)
    with pytest.raises(ValueError, match="ema_alpha"):
        HandImitationConfig(ema_alpha=0.0)
    with pytest.raises(ValueError, match="endpoint_snap"):
        HandImitationConfig(endpoint_snap=0.3)

    with pytest.raises(ValueError, match="side"):
        hand_joint_keys("center")

    with pytest.raises(ValueError, match="frame_width"):
        isotropic_hand_landmarks([0.0] * 21, [0.0] * 21, [0.0] * 21, frame_width=0.0)
    with pytest.raises(ValueError, match="21"):
        isotropic_hand_landmarks([0.0] * 20, [0.0] * 20, [0.0] * 20, frame_width=1280.0)
    with pytest.raises(ValueError, match="roi_size"):
        isotropic_hand_landmarks(
            [0.0] * 21, [0.0] * 21, [0.0] * 21, frame_width=1280.0, roi_size=-0.1
        )
    with pytest.raises(ValueError, match="non-finite"):
        isotropic_hand_landmarks(
            [float("nan")] + [0.0] * 20, [0.0] * 21, [0.0] * 21, frame_width=1280.0, roi_size=0.2
        )

    # Coincident degenerate landmarks must not divide by zero or produce NaN
    zero_pts = [(0.0, 0.0, 0.0)] * 21
    assert finger_flexion_rad(zero_pts, "index") == 0.0
    assert thumb_flexion_rad(zero_pts) == 0.0
    assert thumb_opposition_ratio(zero_pts) == 0.0
    closures = landmarks_to_finger_closures(zero_pts)
    assert all(math.isfinite(v) and 0.0 <= v <= 1.0 for v in closures.values())
