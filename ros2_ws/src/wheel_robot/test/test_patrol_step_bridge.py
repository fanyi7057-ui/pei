from collections import deque
from types import SimpleNamespace
import threading
from unittest.mock import Mock

import numpy as np
import pytest

from patrol_contour_runtime import PatrolTuning, FixedSpeedController
from patrol_step_bridge import StepBridge
from test_patrol_contour import load_actual_vision_module


@pytest.fixture
def rig(monkeypatch):
    mod = load_actual_vision_module(monkeypatch)
    n = mod.PatrolTestNode.__new__(mod.PatrolTestNode)
    n.vision = mod.PatrolVision()
    n.patrol_controller = FixedSpeedController()
    n.patrol_tuning = PatrolTuning()
    n.phase = "SEEK_ROUNDABOUT"
    n._step_jump_confirm_event = threading.Event()
    n._step_depth_history = deque(maxlen=10)
    n._frame_lock = threading.Lock()
    n._odom_snapshot = lambda: (0., 0., 0.)
    n._last_command = (0., 0.)
    n._camera_healthy = True
    n._latest_frame = np.full((480, 640, 3), 240, dtype=np.uint8)
    n._latest_frame[:, 315:325] = 0
    n._frame_sequence = 0
    n._imu_yaw = None
    n._last_imu_time = 0.
    n.get_logger = Mock()
    for f in ('_publish_operator_status', '_publish_jump_false_only', '_publish_step_aux',
              '_publish_race_posture', '_publish_command', '_record_active_step_frame',
              '_write_race_log', '_set_patrol_posture', '_fault_stop'):
        setattr(n, f, Mock())
    n.step_bridge = StepBridge(n, mod.base)
    n.clock = 10.
    monkeypatch.setattr(mod.time, 'monotonic', lambda: n.clock)
    return n


def advance(n):
    n.clock += .05
    n._frame_sequence += 1
    n._latest_frame_time = n._last_odom_time = n.clock


def observation(**overrides):
    fields = dict(detected=True, height=.05, confidence=.96, distance=.8,
                  pose_valid=True, edge_angle_rad=0., lateral_offset_m=0.)
    return SimpleNamespace(**{**fields, **overrides})


def sample(n, **fields):
    advance(n)
    n._on_step_detection(observation(**fields))
    return n.step_bridge.inspect(n._latest_frame, n.clock)


def approach(n, distance=.8):
    for _ in range(14):
        assert sample(n, distance=distance)
        if n._step_state == "LOCKED" or distance < .5:
            return
    pytest.fail("step failed to acquire: "+n._step_align_last_reason)


@pytest.mark.parametrize("line", [True, False])
def test_jump_to_patrol_rearms_only_after_lap_change(rig, line):
    n = rig
    bridge = n.step_bridge
    router = n.vision.router
    assert not bridge.route_tuning(n.patrol_tuning, n.clock).roundabout_enabled
    approach(n)
    assert n._step_state == "LOCKED"
    states = set()
    for _ in range(200):
        advance(n)
        states.add(n._step_state)
        if not line and n._step_state == "POST_FORWARD":
            n._latest_frame[:] = 240
        assert bridge.tick(n.clock)
        if n._step_done_this_lap:
            break
    assert {"APPROACH","TAKEOFF_RUN","JUMP","LAND","POST_HEADING","POST_FORWARD"} <= states
    assert n._step_done_this_lap and n._last_command == (0., 0.)
    assert n._step_last_mode == ("step_post_line_reacquired" if line else "step_post_find_line_timeout_resume")
    assert router.course.steps == ["SEQUENCE_DONE","PENDING"]
    assert not any(router.course.rings) and not any(router.course.zebras)
    assert n._last_processed_sequence == n._frame_sequence
    assert not bridge.tick(n.clock)
    if line:
        assert bridge.route_tuning(n.patrol_tuning,n.clock).roundabout_enabled
    assert bridge.route_tuning(n.patrol_tuning, n.clock+5.) is n.patrol_tuning
    assert not bridge.inspect(n._latest_frame, n.clock)
    assert router.course.confirm_ring() and router.course.confirm_zebra()
    assert router.course.next_lap()
    assert bridge.tick(n.clock)
    assert not n._step_done_this_lap and n.lap_count == 1
    assert router.course.rings == [True,False] and router.course.zebras == [True,False]
    assert n._latest_step_detection is None
    n._latest_frame[:,315:325] = 0
    approach(n)
    assert n._step_state == "LOCKED"


def test_no_depth_no_motion_and_interruption_never_resumes_old_jump(rig):
    n = rig
    assert n.step_bridge.tick(n.clock)
    n._fault_stop.assert_called_once_with("step_depth_timeout", n.clock)
    approach(n)
    n.step_bridge.interrupt()
    assert n.step_bridge.interrupted and n._step_state == "IDLE"
    assert not n._step_execute_requested
    n._publish_jump_false_only.assert_called()
    n.vision.reset_course()
    n.step_bridge.reset()
    assert not n.step_bridge.interrupted and not n._step_done_this_lap


def test_out_of_window_cannot_trigger_jump(rig):
    rig._wait_for_operator = Mock()
    approach(rig,.42)
    rig._wait_for_operator.assert_called_once()
    rig._publish_step_aux.assert_not_called()


def test_step_slot_prevents_early_ring_and_finish(rig):
    course = rig.vision.router.course
    assert not course.confirm_ring()
    course.steps[0] = "SEQUENCE_DONE"
    assert course.confirm_ring() and course.confirm_zebra() and course.next_lap()
    assert not course.confirm_ring()
    course.steps[1] = "SEQUENCE_DONE"
    assert course.confirm_ring() and course.confirm_zebra() and course.finish_allowed


def test_stale_odom_before_takeoff_will_not_pulse(rig):
    approach(rig)
    rig._wait_for_operator = Mock()
    assert rig.step_bridge.tick(rig.clock + 1.)
    rig._wait_for_operator.assert_called_once()
    rig._publish_step_aux.assert_not_called()


def test_depth_alone_takes_ownership_without_blind_motion(rig):
    rig._latest_frame[:] = 240
    for _ in range(15):
        assert sample(rig, distance=.85)
        assert rig._last_command == (0., 0.)
    assert rig._step_state == "IDLE"
    rig._publish_step_aux.assert_not_called()


@pytest.mark.parametrize("recording", [False, True])
def test_real_control_timer_returns_to_tracking_after_landing(rig, recording):
    n = rig
    n._patrol_ready = True
    n._run_stand_gate = n._run_start_cue = lambda now: False
    n._last_processed_sequence = -1
    n._processed_count = n._displayed_count = n._stats_sequence = 0
    n._last_patrol_log = n._stats_at = n.clock
    n._last_display_at = float("inf")
    n._debug_window_ready = False
    n._capture_fps = n._process_fps = n._display_fps = 0.
    n._patrol_recorder = Mock() if recording else None
    if recording:
        del n._record_active_step_frame
        n._record_raw_frame = n._record_frame = Mock()
        n._patrol_recorder.error = None
    for _ in range(170):
        advance(n)
        n._on_step_detection(observation())
        n._run_control_cycle()
        if n._step_done_this_lap and n._last_command[0] > 0.:
            break
    assert n._step_done_this_lap and n._last_command[0] > 0.
    assert n.vision.router.phase == "SEEK"
    assert n.vision.source == "black"
    if recording:
        rows = [call.args[2] for call in n._patrol_recorder.submit.call_args_list]
        assert {"ALIGN","LOCKED","JUMP","LAND","POST_FORWARD"} <= {row["step_state"] for row in rows}
        assert rows[0]["step_pose_valid"] and rows[0]["step_height"] == .05
        locked = next(row for row in rows if row["step_state"] == "LOCKED")
        assert locked["step_align_frames"] == 5 and "5/5" in locked["step_reason"]
        assert rows[-1]["phase"] == "SEEK"
        assert len({row["sequence"] for row in rows}) == len(rows)


@pytest.mark.parametrize("distance,speed", [(1.03, .045), (.82, .03), (.74, .015), (.51, .015)])
def test_exclusive_alignment_uses_donor_speed_and_turn_cap(rig, distance, speed):
    rig._latest_frame[:] = 240
    rig._latest_frame[:, 215:225] = 0
    rig._last_command = (.65, -1.2)
    assert sample(rig, distance=distance)
    assert rig._last_command[0] == speed
    assert 0 < rig._last_command[1] <= .34
    rig._publish_step_aux.assert_not_called()


def test_repeated_header_and_invalid_rgb_break_streak(rig):
    n = rig
    n.get_clock = Mock()
    n.get_clock().now().nanoseconds = 2_000_000_000
    header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=500_000_000))
    assert not sample(n, header=header)  # arrived 0.5 seconds late
    for i in range(8):
        header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=920_000_000 + i*10_000_000))
        assert sample(n, header=header)
    assert n._step_align_frames == 4
    assert sample(n, header=header)
    assert n._step_align_frames == 4
    n._latest_frame[:] = 240
    assert sample(n, header=header)
    assert n._step_align_frames == 0 and n._last_command == (0., 0.)
    n._latest_frame[:, 315:325] = 0
    assert sample(n) and n._step_align_frames == 1 and n._step_state == "IDLE"


@pytest.mark.parametrize("overrides,allowed", [
    ({}, True), ({"pose_valid": False}, False), ({"confidence": .60}, False),
    ({"distance": .94}, False), ({"edge_angle_rad": .16}, False),
    ({"lateral_offset_m": -.09}, False), ({"edge_angle_rad": float("nan")}, False),
])
def test_far_band_disagreement_requires_pose_and_current_line(rig, overrides, allowed):
    n = rig
    real = n.vision.process(n._latest_frame, roundabout=False,
                            use_dynamic_offset=False, show_yellow_debug=False)
    real.far_error = .45
    n.vision.process = Mock(return_value=real)
    n._step_operator_straight_yaw = 0.
    n._step_operator_straight_time = n.clock
    for _ in range(8):
        assert sample(n, **overrides)
        assert n._step_state == "IDLE"
    if allowed:
        assert n._step_align_frames == 4 and "depth_near_mid" in n._step_align_last_reason
    assert sample(n, **overrides)
    assert (n._step_state == "LOCKED") == allowed
    if not allowed:
        assert n._step_align_frames == 0
        n._publish_step_aux.assert_not_called()


def test_near_and_mid_must_be_observed_even_with_perfect_pose(rig):
    n = rig
    real = n.vision.process(n._latest_frame, roundabout=False,
                            use_dynamic_offset=False, show_yellow_debug=False)
    n.vision._previous_band_x[3:5] = [None, None]
    n.vision.process = Mock(return_value=real)
    for _ in range(12):
        assert sample(n)
        assert n._last_command == (0., 0.) and n._step_align_frames == 0


def test_no_plane_stops_without_new_rgb_and_cannot_resume_blindly(rig):
    n = rig
    assert sample(n, distance=.51)
    advance(n)
    n._on_step_detection(observation(detected=False, distance=float("nan")))
    assert not n.step_bridge.tick(n.clock)
    assert n._last_command == (0., 0.)
    assert n.step_bridge.inspect(n._latest_frame, n.clock)
    n.clock += .81
    n._last_odom_time = n.clock
    assert n.step_bridge.tick(n.clock)
    assert n.step_bridge.interrupted and n._last_command == (0., 0.)
    assert n.vision.router.course.steps[0] == "INTERRUPTED"
    n._publish_step_aux.assert_not_called()


def test_two_depth_gaps_require_fresh_reconfirmation(rig):
    n = rig
    for _ in range(8):
        assert sample(n)
    assert n._step_align_frames == 4
    for _ in range(2):
        assert sample(n, detected=False, distance=float("nan"))
        assert n._step_align_frames == 0 and not n._step_depth_history
        for _ in range(3):
            assert sample(n)
            assert n._last_command == (0., 0.)
    for _ in range(5):
        assert sample(n) and n._step_state == "IDLE"
    assert sample(n) and n._step_state == "LOCKED"


def test_unstable_range_cannot_finish_an_existing_streak(rig):
    for _ in range(8):
        assert sample(rig)
    assert rig._step_align_frames == 4
    assert sample(rig, distance=.55)
    assert rig._step_align_frames == 0 and rig._step_state == "IDLE"


def test_align_timeout_or_camera_failure_requires_reset(rig):
    n = rig
    n._latest_frame[:] = 240
    assert sample(n)
    n.clock += 5.1
    assert sample(n)
    assert n.step_bridge.interrupted and n._last_command == (0., 0.)
    n.step_bridge.reset()
    assert sample(n)
    n._patrol_ready = True
    del n._fault_stop
    n._fault_stop("camera_timeout", n.clock)
    assert n.step_bridge.interrupted and n._last_command == (0., 0.)
