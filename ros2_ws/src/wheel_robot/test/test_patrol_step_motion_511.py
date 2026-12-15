"""Exercise the 5.11 automatic step commands through the patrol timer, without ROS."""
import pytest

from test_patrol_step_bridge import rig, approach, advance


def _tick(n, at=None):
    """Advance the same fake camera/odometry clock, optionally to a boundary."""
    previous = n.clock
    advance(n)
    if at is not None:
        assert previous < at
        n.clock = n._last_odom_time = n._latest_frame_time = at
    n._publish_step_aux.reset_mock()
    n._publish_command.reset_mock()
    assert n.step_bridge.tick(n.clock)
    n._publish_step_aux.assert_called_once_with(n._step_state == "JUMP")
    n._publish_command.assert_called_once_with(*n._last_command)
    return n._last_command


def _start_approach(n):
    approach(n, .80)
    assert n._step_state == "LOCKED"
    assert n._step_target_travel == pytest.approx(.80 - .15)
    assert _tick(n) == (0., 0.)
    assert n._step_state == "APPROACH"


def _check_stage(n, state, speed, duration):
    """Check the commanded motion through the final millisecond of each stage."""
    end = n.clock + duration
    while True:
        assert n._step_state == state
        assert n._last_command == pytest.approx((speed, 0.))
        if n.clock >= end - .001:
            break
        _tick(n, min(n.clock + .05, end - .001))
    _tick(n, end)
    assert n._step_state != state


def test_511_command_integral_triggers_jump_with_delayed_run_and_hands_back(rig):
    n = rig
    _start_approach(n)
    # Command integral starts the final timed run.
    trigger = .80 - .15 - .015 - .055
    traveled = speed = 0.
    while traveled + .70 * .05 < trigger:
        speed = min(.70, speed + .65 * .05)
        traveled += speed * .05
        assert _tick(n) == pytest.approx((speed, 0.))
        assert n._step_state == "APPROACH"
        assert n._step_commanded_traveled == pytest.approx(traveled)
    assert speed == .70

    # Straddle 0.580 m by half a millimetre, rather than accepting any trigger
    # within a whole 50 ms control period (3.5 cm at the approach speed).
    before = n.clock + (trigger - .0005 - traveled) / speed
    assert _tick(n, before) == pytest.approx((.70, 0.))
    assert n._step_state == "APPROACH"
    assert n._step_trigger_traveled == pytest.approx(.5795)
    assert _tick(n, before + .001 / speed) == pytest.approx((.60, 0.))
    assert n._step_trigger_traveled == pytest.approx(.5805)
    _check_stage(n, "TAKEOFF_RUN", .60, .10)
    _check_stage(n, "JUMP", .60, .20)
    _check_stage(n, "LAND", .36, .50)
    _check_stage(n, "POST_HEADING", .12, 1.)
    assert n._step_state == "POST_FORWARD"
    assert _tick(n) == pytest.approx((.12, 0.))
    assert n._step_post_line_frames == 1
    assert _tick(n) == (0., 0.)
    assert n._step_done_this_lap and n._step_last_mode == "step_post_line_reacquired"


@pytest.mark.parametrize("imu_age,source,target", [
    (.01, "imu", -.20),
    (.60, "odom", .03),
])
def test_511_heading_captured_at_takeoff_not_at_lock(rig, imu_age, source, target):
    n = rig
    _start_approach(n)
    # Use distinct headings at lock, on the IMU and on the odometer.
    n._odom_snapshot = lambda: (n._step_commanded_traveled, 0., .03)
    n._imu_yaw = -.20
    for _ in range(40):
        n._last_imu_time = n.clock + .05 - imu_age
        _tick(n)
        if n._step_state == "JUMP":
            break
    assert n._step_state == "JUMP"
    assert n._step_jump_yaw_source == source
    assert n._step_jump_target_yaw == pytest.approx(target)
    # Opposite drifts ensure the correction uses the selected sensor.
    n._imu_yaw = -.15
    n._odom_snapshot = lambda: (0., 0., -.02)
    expected_turn = -.06 if source == "imu" else .06
    assert _tick(n) == pytest.approx((.60, expected_turn))


@pytest.mark.parametrize("speed,yaw", [(0., 0.), (.6, .3)])
def test_stationary_or_off_axis_blocks_jump(rig, speed, yaw):
    n = rig
    _start_approach(n)
    while n._step_state == "APPROACH":
        _tick(n)
    n._patrol_odom_v = speed
    n._odom_snapshot = lambda: (.56, 0., yaw)
    _tick_time = n._step_deadline
    n.clock = n._last_odom_time = _tick_time
    assert n.step_bridge.tick(n.clock)
    assert n.step_bridge.interrupted
    assert n._last_command == (0., 0.)
    n._publish_step_aux.assert_called_with(False)


@pytest.mark.parametrize("distance,travel,speed", [(.69,.086,.278),(.51,.101,.277),(.55,-.101,.092)])
def test_j5_measured_run_cases(rig, distance, travel, speed):
    n = rig
    approach(n, distance)
    for _ in range(45):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    n._patrol_odom_v = speed
    n._odom_snapshot = lambda: (travel, 0., 0.)
    n.clock = n._last_odom_time = n._step_deadline
    assert n.step_bridge.tick(n.clock)
    if travel < 0:
        assert n.step_bridge.interrupted
        return
    assert n._step_state == "TAKEOFF_RUN"
    for _ in range(22):
        travel += .05 * .55
        _tick(n)
        if n._step_state == "JUMP":
            break
    assert n._step_state == "JUMP"


def test_no_unbounded_extension(rig):
    n = rig
    _start_approach(n)
    for _ in range(45):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    n._odom_snapshot = lambda: (.12, 0., 0.)
    for _ in range(25):
        advance(n)
        n.step_bridge.tick(n.clock)
        if n.step_bridge.interrupted:
            break
    assert n.step_bridge.interrupted and n._last_command == (0., 0.)
