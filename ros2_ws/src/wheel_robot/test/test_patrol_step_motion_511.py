"""Exercise the 5.11 automatic step commands through the patrol timer, without ROS."""
import pytest

from patrol_step_bridge import li_511_motion
from test_patrol_step_bridge import rig, approach, advance, observation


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
    # Check commanded approach separately with odometry initially lagging.
    n._odom_snapshot = lambda: (min(.51, n._step_commanded_traveled), 0., 0.)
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
    n._odom_snapshot = lambda: (.54, 0., 0.)
    _tick(n)
    _check_stage(n, "TAKEOFF_RUN", .60, n._step_motion.takeoff_seconds)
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
    for _ in range(6):
        if n.step_bridge.interrupted:
            break
        advance(n)
        n.step_bridge.tick(n.clock)
        assert n._step_state != "JUMP"
    assert n.step_bridge.interrupted
    assert n._last_command == (0., 0.)
    n._publish_step_aux.assert_called_with(False)


@pytest.mark.parametrize("distance,travel,speed", [(.69,.086,.278),(.51,.101,.277),(.55,-.101,.092)])
def test_j5_measured_run_cases(rig, distance, travel, speed):
    n = rig
    approach(n, distance)
    # The measured displacement already lagged the integral before the timer expired.
    n._odom_snapshot = lambda: (travel, 0., 0.)
    for _ in range(45):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    n._patrol_odom_v = speed
    n.clock = n._last_odom_time = n.clock + .10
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


@pytest.mark.parametrize("delay", [0., .03, .07, .10, .15, .20, .25, .40, .80, 1.5])
def test_delay_with_moving_odometry(rig, delay, monkeypatch):
    n = rig
    n._step_motion = li_511_motion(n.step_bridge.base, takeoff_seconds=delay)
    for rate, distance in [(30, .50), (30, .51), (30, .55), (30, .61), (30, .65),
                           (30, .69), (30, .74), (30, .77), (30, .8), (30, 1.05),
                           (15, .51), (15, .74), (15, 1.05)]:
        n.vision.reset_course()
        n.step_bridge.reset()
        n._last_command = (0., 0.)
        monkeypatch.setattr(n.step_bridge.base, "CONTROL_RATE", rate)
        x = 0.
        n._odom_snapshot = lambda: (x, 0., 0.)
        approach(n, distance)
        start = None
        for _ in range(110):
            n._patrol_odom_v = n._last_command[0]
            x += n._patrol_odom_v / rate
            _tick(n, n.clock + 1. / rate)
            if n._step_state == "TAKEOFF_RUN" and start is None:
                start = n.clock
            if n._step_state == "JUMP":
                break
        assert start is not None and n._step_state == "JUMP"
        assert distance - .27 - 1e-8 <= x < distance - .11
        if n.clock - start + 1e-8 < delay:
            assert x >= distance - .165 - 1e-8
        assert n._last_command == (.60, 0.)


@pytest.mark.parametrize("delay", [0., .07, .10, .30])
def test_slow_start_then_measured_progress(rig, delay):
    n = rig
    n._step_motion = li_511_motion(n.step_bridge.base, takeoff_seconds=delay)
    approach(n, .51)
    x = .10
    n._odom_snapshot = lambda: (x, 0., 0.)
    for _ in range(40):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    n._patrol_odom_v = .07
    _tick(n, n.clock + .07)
    assert n._step_state == "TAKEOFF_RUN"
    n._patrol_odom_v = .45
    for _ in range(14):
        x += .05 * n._patrol_odom_v
        _tick(n)
        if n._step_state == "JUMP":
            break
    assert n._step_state == "JUMP" and x >= .24


@pytest.mark.parametrize("bad", [-.1, float("nan"), float("inf")])
def test_invalid_delay_rejected_before_motion(rig, bad):
    with pytest.raises(ValueError):
        li_511_motion(rig.step_bridge.base, takeoff_seconds=bad)


@pytest.mark.parametrize("delay", [0., .07, .5])
@pytest.mark.parametrize("failure", ["reverse", "angle", "overrun", "stale", "no_speed"])
def test_timer_never_bypasses_guards(rig, delay, failure):
    n = rig
    n._step_motion = li_511_motion(n.step_bridge.base, takeoff_seconds=delay)
    _start_approach(n)
    for _ in range(40):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    n._odom_snapshot = lambda: (.71 if failure == "overrun" else .64, 0., 0.)
    advance(n)
    if failure == "reverse":
        n._patrol_odom_v = -.15
    if failure == "angle":
        n._on_step_detection(observation(edge_angle_rad=.42))
    if failure == "stale":
        n._last_odom_time -= 2.
    if failure == "no_speed":
        n._patrol_odom_v = 0.
    assert n.step_bridge.tick(n.clock)
    assert n.step_bridge.interrupted and n._last_command == (0., 0.)
    assert not any(c.args[0] for c in n._publish_step_aux.call_args_list)


@pytest.mark.parametrize("delay", [0., .07, .10, .8, 2.])
def test_absolute_timeout_unchanged_by_delay(rig, delay):
    n = rig
    n._step_motion = li_511_motion(n.step_bridge.base, takeoff_seconds=delay)
    _start_approach(n)
    x = .01
    n._odom_snapshot = lambda: (x, 0., 0.)
    for _ in range(45):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    started = n.clock
    for i in range(1, 22):
        advance(n)
        x += .005
        n._patrol_odom_v = .10
        n.step_bridge.tick(n.clock)
        if n.step_bridge.interrupted:
            break
    assert n.step_bridge.interrupted
    assert 1. <= n.clock - started < 1.06
    assert not any(c.args[0] for c in n._publish_step_aux.call_args_list)


def test_measured_distance_can_start_run_ahead_of_integral(rig):
    n = rig
    _start_approach(n)
    n._odom_snapshot = lambda: (.59, 0., 0.)
    _tick(n)
    assert n._step_state == "TAKEOFF_RUN"
    assert n._step_commanded_traveled < .10
    n._odom_snapshot = lambda: (.64, 0., 0.)
    _tick(n)
    assert n._step_state == "JUMP"


@pytest.mark.parametrize("delay", [0., .04, .07])
def test_delay_starts_only_after_measured_threshold(rig, delay):
    n = rig
    n._step_motion = li_511_motion(n.step_bridge.base, takeoff_seconds=delay)
    _start_approach(n)
    x = .40
    n._odom_snapshot = lambda: (x, 0., 0.)
    for _ in range(50):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    assert n._step_deadline is None
    for x in (.43, .47, .49, .51, .529):
        _tick(n)
        assert n._step_deadline is None and n._step_state == "TAKEOFF_RUN"
    x = .531
    _tick(n)
    if delay:
        assert n._step_state == "TAKEOFF_RUN"
        end = n.clock + delay
        x = .531 + (delay - .001) * .55
        _tick(n, end - .001)
        assert n._step_state == "TAKEOFF_RUN"
        _tick(n, end)
    assert n._step_state == "JUMP"
    assert n.step_bridge.trigger == "delay"
    assert n.step_bridge.delay_actual == pytest.approx(delay)


def test_brief_stale_depth_holds_without_voting_or_forgetting(rig):
    n = rig
    for _ in range(4):
        advance(n)
        n._on_step_detection(observation())
        assert not n.step_bridge.inspect(n.clock)
    assert n._step_aux_confirm_frames == 2
    n.step_bridge._depth_delay = .45
    for _ in range(2):
        advance(n)
    assert n.step_bridge.tick(n.clock)
    assert n._last_command == (0., 0.) and n._step_aux_confirm_frames == 2
    advance(n)
    n._on_step_detection(observation())
    assert n.step_bridge.inspect(n.clock)
    assert n._step_state == "LOCKED"


def test_prolonged_stale_depth_clears_votes(rig):
    n = rig
    for _ in range(4):
        advance(n)
        n._on_step_detection(observation())
        assert not n.step_bridge.inspect(n.clock)
    assert n._step_aux_confirm_frames == 2
    for _ in range(18):
        advance(n)
        n.step_bridge.tick(n.clock)
    assert not n._step_depth_history and n._step_aux_confirm_frames == 0
    assert n._last_command == (0., 0.)


@pytest.mark.parametrize("speed", [.03, .09, .19, .2, .72])
def test_forward_speed_is_not_a_jump_threshold(rig, speed):
    n = rig
    _start_approach(n)
    x = .531
    n._odom_snapshot = lambda: (x, 0., 0.)
    n._patrol_odom_v = speed
    _tick(n)
    assert n._step_state == "TAKEOFF_RUN"
    x += speed * .04
    _tick(n)
    assert n._step_state == "JUMP"


def test_recorded_183310_distance_and_timing(rig):
    n = rig
    approach(n, .87)
    x = .1874
    n._odom_snapshot = lambda: (x, 0., 0.)
    for _ in range(60):
        _tick(n)
        if n._step_state == "TAKEOFF_RUN":
            break
    start = n.clock
    for at, x, v in [(.20,.286,.53),(.40,.401,.66),(.60,.535,.69),
                     (.662,.5799,.713),(.699,.6094,.711),(.729,.6248,.716)]:
        n._patrol_odom_v = v
        _tick(n, start+at)
        assert n._step_state == "TAKEOFF_RUN"
    x = .6473
    _tick(n, start+.763)
    assert n._step_state == "JUMP"
