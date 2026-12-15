from collections import deque
from types import SimpleNamespace
import threading
from unittest.mock import Mock

import numpy as np
import pytest

from patrol_contour_runtime import PatrolTuning, FixedSpeedController
from patrol_step_bridge import StepBridge, li_511_motion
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
    n._patrol_odom_v = .55
    n._odom_snapshot = lambda: (getattr(n, "_step_commanded_traveled", 0.), 0., 0.)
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
    n._step_motion = li_511_motion(mod.base)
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
    return n.step_bridge.tick(n.clock) or n.step_bridge.inspect(n.clock)


def approach(n, distance=.8):
    for _ in range(14):
        sample(n, distance=distance)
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
    assert "TAKEOFF_RUN" in states
    assert {"APPROACH","JUMP","LAND","POST_HEADING","POST_FORWARD"} <= states
    assert n._step_done_this_lap and n._last_command == (0., 0.)
    assert n._step_last_mode == ("step_post_line_reacquired" if line else "step_post_find_line_timeout_resume")
    assert router.course.steps == ["SEQUENCE_DONE","PENDING"]
    assert not any(router.course.rings) and not any(router.course.zebras)
    assert n._last_processed_sequence == n._frame_sequence
    assert not bridge.tick(n.clock)
    if line:
        assert bridge.route_tuning(n.patrol_tuning,n.clock).roundabout_enabled
    assert bridge.route_tuning(n.patrol_tuning, n.clock+5.) is n.patrol_tuning
    assert not bridge.inspect(n.clock)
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
    assert n._last_command == (0., 0.)
    n._fault_stop.assert_not_called()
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


def start_timer(n, recording):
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


@pytest.mark.parametrize("recording", [False, True])
def test_real_control_timer_returns_to_tracking_after_landing(rig, recording):
    n = rig
    start_timer(n, recording)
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
        assert {"CHECK","LOCKED","JUMP","LAND","POST_FORWARD"} <= {row["step_state"] for row in rows}
        assert rows[0]["step_pose_valid"] and rows[0]["step_height"] == .05
        locked = next(row for row in rows if row["step_state"] == "LOCKED")
        assert locked["step_align_frames"] == 3 and "3/3" in locked["step_reason"]
        assert rows[-1]["phase"] == "SEEK"
        assert len({row["sequence"] for row in rows}) == len(rows)


def test_turn_exit_keeps_tracking_and_records_depth_pause(rig):
    n = rig
    start_timer(n, True)
    for _ in range(10):
        advance(n)
        n._on_step_detection(observation(edge_angle_rad=.61, lateral_offset_m=-.26))
        n._run_control_cycle()
    assert 0. < n._last_command[0] <= .18 and n.step_bridge.checking
    assert n._patrol_recorder.submit.call_args.args[2]["mode"] == "step_check_tracking"
    advance(n)
    n._on_step_detection(observation(detected=False, distance=float("nan")))
    n._run_control_cycle()
    row = n._patrol_recorder.submit.call_args.args[2]
    assert row["mode"] == "step_depth_hold" and row["step_depth_status"] == "no_step"
    assert row["cmd_v"] == row["cmd_w"] == 0.
    n._run_control_cycle()
    assert n._patrol_recorder.submit.call_count == 11
    for _ in range(5):
        advance(n)
        n._on_step_detection(observation())
        n._run_control_cycle()
    assert n._step_state == "LOCKED" and not n.step_bridge.holding_depth


def test_depth_gap_between_timer_callbacks_discards_old_votes(rig):
    n = rig
    for _ in range(4):
        assert not sample(n)
    assert n._step_aux_confirm_frames == 2
    n._on_step_detection(observation(detected=False))
    assert not sample(n)
    assert n._step_aux_confirm_frames == 0 and n._step_state == "IDLE"


def set_line(n, near=.05, mid=.02):
    n.vision.black_estimate = SimpleNamespace(valid=True, confidence=.9, near_error=near,
                                             mid_error=mid, rescue=False, handoff=False)


def test_turn_exit_retains_patrol_then_locks_on_three_good_samples(rig):
    n = rig
    set_line(n)
    for distance in (1.14, 1.09, 1.12, 1.08):
        assert not sample(n, distance=distance)
        assert not n.step_bridge.checking
    for _ in range(24):
        assert not sample(n, distance=1.01, edge_angle_rad=.61, lateral_offset_m=-.26)
        assert n.step_bridge.checking and n._step_state == "IDLE"
        assert n._step_aux_confirm_frames == 0
    n._publish_command.assert_not_called()
    for expected in (0, 0, 1, 2):
        assert not sample(n, distance=.99, edge_angle_rad=.16)
        assert n._step_aux_confirm_frames == expected
    assert sample(n, distance=.98, edge_angle_rad=.16)
    assert n._step_state == "LOCKED"


def test_black_line_alone_cannot_authorize_takeoff(rig):
    n = rig
    set_line(n, -.5, .1)
    for _ in range(7):
        assert not sample(n, pose_valid=False)
    set_line(n)
    for _ in range(2):
        assert not sample(n, pose_valid=False)
    assert not sample(n, pose_valid=False)
    assert n._step_state == "IDLE"


def test_stable_depth_only_cannot_authorize_takeoff(rig):
    for _ in range(20):
        assert not sample(rig, pose_valid=False)
    for _ in range(9):
        if sample(rig, pose_valid=False):
            break
    assert rig._step_state == "IDLE"


def test_repeated_header_late_frame_and_duplicate_timer_do_not_vote(rig):
    n = rig
    n.get_clock = Mock()
    n.get_clock().now().nanoseconds = 2_000_000_000
    def header(ns):
        return SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=ns))
    assert sample(n, header=header(450_000_000))
    assert n._latest_step_detection is None
    for t in (710, 720, 730, 740):
        assert not sample(n, header=header(t*1_000_000))
    assert n._step_aux_confirm_frames == 2
    for t in (740, 720):
        assert not sample(n, header=header(t*1_000_000))
        assert n._step_aux_confirm_frames == 2
    assert n.step_bridge.reject_count == 3
    assert sample(n, header=header(810_000_000))
    assert n._step_state == "LOCKED"


@pytest.mark.parametrize("bad", [dict(distance=.99), dict(edge_angle_rad=.45)])
def test_failed_auxiliary_vote_decays_before_new_confirmation(rig, bad):
    for _ in range(4):
        assert not sample(rig)
    assert rig._step_aux_confirm_frames == 2
    assert not sample(rig, **bad)
    assert rig._step_aux_confirm_frames == (0 if "edge_angle_rad" in bad else 1)
    assert not sample(rig)
    assert rig._step_state == "IDLE"


def test_return_of_depth_ends_loss_timer_before_reconfirmation(rig):
    n = rig
    for _ in range(4):
        assert not sample(n, distance=.78)
    n._last_command = (.18, .3)
    assert sample(n, detected=False, distance=float("nan"))
    assert n._last_command == (0., 0.)
    assert not n._step_depth_history
    n.clock += .65
    for _ in range(4):
        assert not sample(n, distance=.76)
    assert not n.step_bridge.interrupted
    assert sample(n, distance=.76) and n._step_state == "LOCKED"


def test_missing_depth_or_camera_never_authorizes_jump(rig):
    n = rig
    assert not sample(n, distance=.54)
    assert sample(n, detected=False, distance=float("nan"))
    n.clock += 1.51
    assert sample(n, detected=False, distance=float("nan"))
    assert n.step_bridge.interrupted and n._last_command == (0., 0.)
    assert n.vision.router.course.steps[0] == "INTERRUPTED"
    n._publish_step_aux.assert_not_called()
    n.step_bridge.reset()
    assert not sample(n)
    n._patrol_ready = True
    del n._fault_stop
    n._fault_stop("camera_timeout", n.clock)
    assert n.step_bridge.interrupted


def test_no_step_reports_are_not_missing_data_and_stale_keeps_line_history(rig):
    n = rig
    n.patrol_controller.last_valid_at = 9.8
    for _ in range(20):
        assert not sample(n, detected=False, distance=float("nan"))
    n.clock += .51
    assert n.step_bridge.tick(n.clock)
    assert n._last_command == (0., 0.)
    assert not n.step_bridge.interrupted
    assert n.patrol_controller.last_valid_at == 9.8
    assert not sample(n, detected=False, distance=float("nan"))
    n._fault_stop.assert_not_called()


@pytest.mark.parametrize("field", [dict(height=.10), dict(confidence=.35), dict(distance=float('nan'))])
def test_bad_candidate_never_triggers_or_claims_ownership(rig, field):
    for _ in range(10):
        assert not sample(rig, **field)
    assert not rig.step_bridge.checking and rig._step_state == "IDLE"
