"""Automatic li-5.11 step handoff for Two patrol (menu 8 and recorded 7/2)."""
from dataclasses import replace
import math
import time
from types import SimpleNamespace


STEP_ENTRY_MAX_M = 1.05
STEP_CHECK_SPEED_M_S = 0.18
DEPTH_LOSS_HOLD_S = 1.50
ALIGN_EDGE_RAD = 0.16
ALIGN_OFFSET_M = 0.09
TAKEOFF_ADVANCE_M = 0.05  # 提前开始计时的实测距离，单位米
RUN_TIMEOUT_S = 1.00  # 从进入助跑算起，独立于用户延迟
PROGRESS_WINDOW_S = 0.25
OVERRUN_M = 0.04
MAX_YAW_DRIFT = 0.14
DEPTH_HISTORY_GRACE_S = 0.30


# 菜单 8 和 7→2 的实测行程达标后延迟，单位秒。改后退出程序重新启动。
def li_511_motion(base, *, takeoff_seconds=0.04):
    if not math.isfinite(takeoff_seconds) or takeoff_seconds < 0:
        raise ValueError("takeoff_seconds 必须为非负有限秒数")
    return base.StepMotion(approach_speed=0.70, jump_speed=0.60, trigger_lead=0.055,
                           takeoff_seconds=takeoff_seconds, patrol_takeoff=True,
                           measured_advance_m=TAKEOFF_ADVANCE_M)


class StepBridge:
    check_speed = STEP_CHECK_SPEED_M_S

    def __init__(self, node, base):
        if not (base.ENABLE_MOTION and base.STEP_ENABLED and base.STEP_OPERATOR_TOPIC_MODE):
            raise ValueError("自动跳台需要实车模式和深度确认控制器")
        self.node = node
        self.base = base
        if not node._step_motion.patrol_takeoff:
            raise ValueError("跳台启动参数不匹配，需同时更新 J9 主控与跳台模块")
        self.reset()

    def reset(self):
        self.interrupted = False
        self.lap = None
        self.node._step_state = "IDLE"
        self._begin_lap()

    def _begin_lap(self):
        n = self.node
        course = n.vision.router.course
        self.lap = n.lap_count = course.lap
        course.steps_required = True
        course.steps[self.lap] = "PENDING"
        n._step_done_this_lap = False
        self._clear_candidates()
        self._masked_source = None
        n._reset_seek_roundabout_progress()
        n.vision.reset_tracking()
        n.get_logger().warn(f"PATROL_STEP_ARM J9 li-5.11 lap={self.lap+1} 接管上限={STEP_ENTRY_MAX_M:.2f}m "
                            f"delay={n._step_motion.takeoff_seconds:.3f}s run_limit={RUN_TIMEOUT_S:.2f}s")

    def _clear_candidates(self):
        n = self.node
        self.checking = False
        self._last_stamp = None
        self._last_used = None
        self.delay_started = None
        self.trigger = ""
        self.delay_actual = None
        self._lost_since = None
        self._next_log = 0.
        self._depth_delay = 0.
        self.reject_count = 0
        self.last_reject = ""
        n._reset_step_takeover_latches("patrol_step_reset")
        n._reset_step_turn_tracking("patrol_step_reset")
        n._latest_step_detection = None
        n._latest_step_detection_time = 0.

    def interrupt(self):
        n = self.node
        n._publish_jump_false_only()
        if self.checking or n._step_active():
            self.interrupted = True
            n.vision.router.course.steps[self.lap] = "INTERRUPTED"
            n._step_state = "IDLE"
        if not n._step_done_this_lap:
            self._clear_candidates()

    def route_tuning(self, tuning, now):
        # Keep the ordinary path controller alive without spending a ring
        # attempt on step edges, landing motion or a previous lap's markers.
        n = self.node
        if not n._step_done_this_lap or now < n._step_roundabout_enable_after:
            if self._masked_source is not tuning:
                self._masked = replace(tuning, roundabout_enabled=0, crosswalk_enabled=0)
                self._masked_source = tuning
            return self._masked
        return tuning

    def accept_depth(self, det):
        """Keep one live observation per source timestamp, including no-step messages."""
        stamp = getattr(getattr(det, "header", None), "stamp", None)
        delay = 0.
        if stamp is not None:
            key = stamp.sec * 1_000_000_000 + stamp.nanosec
            if not key or (self._last_stamp is not None and key <= self._last_stamp):
                self.last_reject = "duplicate_or_unordered"
                self.reject_count += 1
                return False
            # Compare two ROS stamps, then measure elapsed time on a monotonic clock.
            delay = (self.node.get_clock().now().nanoseconds - key) / 1e9
            if not 0. <= delay <= self.base.STEP_DETECTION_TIMEOUT_SECONDS:
                self.last_reject = f"stamp_age={delay:.3f}"
                self.reject_count += 1
                return False
            if (self.checking and self._last_stamp is not None
                    and (key - self._last_stamp) / 1e9 > self.base.STEP_DETECTION_TIMEOUT_SECONDS):
                self._clear_support("depth_gap")
            self._last_stamp = key
        # Two depth callbacks may run before the next RGB/control cycle.
        # A missed detection must still break the old confirmation history.
        if self.checking:
            if not det.detected:
                self._clear_support("no_step")
            elif self._lost_since is not None and time.monotonic() - self._lost_since > DEPTH_HISTORY_GRACE_S:
                self._clear_support("depth_gap")
        self._depth_delay = delay
        return True

    def age(self, now):
        if self.node._latest_step_detection is None:
            return math.inf
        return now - self.node._latest_step_detection_time + self._depth_delay

    @property
    def holding_depth(self):
        return self._lost_since is not None

    def depth_status(self, now):
        b = self.base
        det = self.node._latest_step_detection
        if not 0. <= self.age(now) <= b.STEP_DETECTION_TIMEOUT_SECONDS:
            return "stale"
        if not det.detected:
            return "no_step"
        if (not math.isfinite(det.distance) or det.distance <= 0.
                or not b.STEP_RACE_CANDIDATE_MIN_HEIGHT_M <= det.height <= b.STEP_RACE_CANDIDATE_MAX_HEIGHT_M
                or not math.isfinite(det.confidence) or det.confidence < b.STEP_RACE_CANDIDATE_MIN_CONFIDENCE):
            return "invalid"
        if det.distance > STEP_ENTRY_MAX_M:
            return "far"
        if det.distance < b.STEP_OPERATOR_MIN_LIVE_EXECUTE_DISTANCE_M:
            return "too_close"
        return "candidate"

    def _clear_support(self, reason):
        n = self.node
        n._step_aux_confirm_frames = 0
        n._step_aux_confirm_latched = False
        n._step_aux_confirm_started_at = 0.
        n._step_aux_confirm_reason = reason
        n._step_depth_history.clear()

    def _guard(self, now):
        """Only a real gap holds motion. A visible step outside 1.05 m is not a gap."""
        n = self.node
        status = self.depth_status(now)
        if status == "too_close":
            self.checking = True
            n._wait_for_operator("台阶距离过近，未锁定，请检查位置")
            return True
        if status == "candidate" and not self.checking:
            self.checking = True
            n.get_logger().info(f"PATROL_STEP_CHECK 沿线复核 d={n._latest_step_detection.distance:.3f}m")
        if self.checking and not n._step_odom_fresh(now):
            n._wait_for_operator("台阶接管前里程超时")
            return True
        if status == "stale" or (self.checking and status in ("no_step", "invalid")):
            if self._lost_since is None:
                self._lost_since = now
                n.get_logger().warn(f"PATROL_STEP_DEPTH_HOLD reason={status} age={self.age(now):.3f} "
                                    f"rejected={self.reject_count} last={self.last_reject}")
            # Stop immediately. Brief scheduling jitter may retain prior votes,
            # but a stale observation can never vote or start a jump.
            if status != "stale" or now - self._lost_since > DEPTH_HISTORY_GRACE_S:
                self._clear_support(status)
            n._publish_zero()
            n._publish_jump_false_only()
            n.patrol_controller.last_command = (0., 0.)
            if self.checking and now - self._lost_since >= DEPTH_LOSS_HOLD_S:
                n._wait_for_operator("台阶接近时持续缺少有效深度")
            return True
        if self._lost_since is not None:
            n.get_logger().info(f"PATROL_STEP_DEPTH_RESUME gap={now-self._lost_since:.3f}s")
            self._lost_since = None
        if status == "far" and self.checking:
            self._clear_support("far")
            self.checking = False
        return False

    @staticmethod
    def aligned(det):
        return (det.pose_valid and abs(det.edge_angle_rad) <= ALIGN_EDGE_RAD
                and abs(det.lateral_offset_m) <= ALIGN_OFFSET_M)

    def alignment_turn(self, current):
        det = self.node._latest_step_detection
        if (not det.pose_valid or not math.isfinite(det.edge_angle_rad)
                or not math.isfinite(det.lateral_offset_m)):
            return current
        return self.base.step_pose_turn(det)

    def inspect(self, now):
        """One auxiliary vote per new depth/RGB pair, without a second RGB pass."""
        n = self.node
        if n._step_done_this_lap:
            return False
        n._update_seek_roundabout_progress()
        if self._guard(now):
            return True
        if not self.checking or self._last_used == n._latest_step_detection_time:
            return False
        self._last_used = n._latest_step_detection_time
        det = n._latest_step_detection
        black = n.vision.black_estimate
        line = SimpleNamespace(line_valid=black.valid and not black.rescue and not black.handoff,
                               confidence=black.confidence, near_error=black.near_error,
                               mid_error=black.mid_error)
        if not self.aligned(det):
            self._clear_support("align_pose")
            if now >= self._next_log:
                self._next_log = now + .4
                n.get_logger().info(f"STEP_ALIGN pose={det.pose_valid} edge={det.edge_angle_rad:.3f} "
                                    f"offset={det.lateral_offset_m:.3f} d={det.distance:.3f}")
            return False
        if not n._step_aux_confirmation_ready(line, det, now, patrol=True):
            if now >= self._next_log:
                self._next_log = now + .4
                n.get_logger().info(f"PATROL_STEP_CHECK d={det.distance:.3f} "
                                    f"age={self.age(now):.3f} {n._step_aux_confirm_reason}")
            return False
        # Local equivalent of the donor console's automatic STEP_WAIT acknowledgement.
        # Only this same live observation may be used, never a pre-turn estimate.
        now = time.monotonic()
        if (det is not n._latest_step_detection or self.depth_status(now) != "candidate"
                or not n._step_odom_fresh(now) or n.phase not in self.base.STEP_TRIGGER_PHASES):
            n._wait_for_operator("台阶锁定瞬间深度、里程或任务阶段无效")
            return True
        n._step_wait_detection = det
        n._step_wait_distance = float(det.distance)
        n._step_wait_status_last_publish = now
        n._set_step_state("WAIT_TOPIC", "li-5.11 深度和辅助确认通过，自动执行")
        n._step_execute_requested = True
        n._step_align_last_reason = n._step_aux_confirm_reason
        n.vision.router.course.steps[self.lap] = "ACTIVE"
        n.patrol_controller.reset()
        n._run_active_step_cycle(now)
        if n._step_state != "LOCKED":
            n._wait_for_operator("台阶锁定失败")
        else:
            self.checking = False
            n.get_logger().warn(f"PATROL_STEP_CONFIRMED J9 d={det.distance:.3f}m "
                                f"{n._step_aux_confirm_reason}")
        return True

    def _update_delay(self, now, travel):
        n = self.node
        minimum = n._step_motion.delay_distance(n._step_target_travel)
        if travel < minimum:
            self.delay_started = n._step_deadline = None
        elif self.delay_started is None:
            self.delay_started = now
            n._step_deadline = now + n._step_motion.takeoff_seconds
            n.get_logger().info(f"STEP_DELAY_START travel={travel:.3f} need={minimum:.3f} "
                                f"delay={n._step_motion.takeoff_seconds:.3f}")
        return minimum

    def _stop_or_arm_jump(self, now, travel, drift):
        """Return True only on a stop. Otherwise the controller continues or jumps."""
        n = self.node
        n._step_run_ready = False
        elapsed = now - self._run_started
        speed = getattr(n, "_patrol_odom_v", math.nan)
        minimum = self._update_delay(now, travel)
        n._step_odom_traveled = n._step_trigger_traveled = travel
        n._step_remaining = n._step_target_travel - travel
        # Reserve one control period before the absolute overrun stop.
        reserve = max(self.base.STEP_POSITION_TOLERANCE_M,
                      max(speed, n._step_motion.jump_speed) / self.base.CONTROL_RATE - OVERRUN_M)
        near_end = travel >= n._step_target_travel - reserve
        due = n._step_deadline is not None and now >= n._step_deadline
        det = n._latest_step_detection
        mismatch = (self.depth_status(now) in ("candidate", "too_close")
                    and det.pose_valid and not self.aligned(det))
        status = (f"delay={n._step_motion.takeoff_seconds:.3f} elapsed={elapsed:.3f} "
                  f"speed={speed:.3f} travel={travel:.3f} need={minimum:.3f} drift={drift:.3f}")
        reason = None
        if not math.isfinite(speed):
            reason = "前进速度无效"
        elif travel < 0. or speed < 0.:
            reason = "里程显示后退"
        elif elapsed >= RUN_TIMEOUT_S:
            reason = "助跑超时"
        elif mismatch:
            reason = "台阶姿态偏离"
        elif now - self._progress_at >= PROGRESS_WINDOW_S:
            if travel <= self._progress_m:
                reason = "助跑里程没有持续增加"
            self._progress_at, self._progress_m = now, travel

        if reason is None and self.delay_started is not None and speed == 0.:
            reason = "已到起跳位置但底盘停住，停止前推"
        if reason:
            n._wait_for_operator(reason + " " + status)
            return True

        if self.delay_started is not None and (due or near_end):
            n._step_run_ready = True
            self.trigger = "delay" if due else "position"
            self.delay_actual = now - self.delay_started
            n.get_logger().warn(f"STEP_TAKEOFF_CHECK trigger={self.trigger} "
                                f"actual_delay={self.delay_actual:.3f} " + status)
        elif not self._waiting_logged and self.delay_started is None:
            n.get_logger().info("STEP_RUN_EXTEND " + status)
            self._waiting_logged = True
        return False

    def tick(self, now):
        n = self.node
        router = n.vision.router
        if router.course.lap != self.lap:
            self._begin_lap()
        if not n._step_active():
            return not n._step_done_this_lap and self._guard(now)
        if (n._step_state in ("LOCKED", "APPROACH", "TAKEOFF_RUN") and not n._step_odom_fresh(now)):
            n._wait_for_operator("起跳前里程超时")
            return True
        if n._step_state in ("APPROACH", "TAKEOFF_RUN"):
            pose = n._odom_snapshot()
            if pose is None or n._step_target_yaw is None or not math.isfinite(pose[2]):
                n._wait_for_operator("跳台航向缺失")
                return True
            drift = abs(self.base.wrap_pi(pose[2] - n._step_target_yaw))
            travel = n._step_forward_travel()
            if not math.isfinite(drift + travel) or drift > MAX_YAW_DRIFT:
                n._wait_for_operator(f"跳台航向或里程异常 drift={drift:.3f} travel={travel:.3f}")
                return True
            if travel >= n._step_target_travel + OVERRUN_M:
                n._wait_for_operator(f"超过助跑位置 travel={travel:.3f} target={n._step_target_travel:.3f}")
                return True
            if n._step_state == "TAKEOFF_RUN" and self._stop_or_arm_jump(now, travel, drift):
                return True
        if n._step_state in ("POST_HEADING", "POST_FORWARD") and (
                not n._camera_healthy or now-n._latest_frame_time > n.patrol_tuning.image_timeout_seconds):
            n._wait_for_operator("落地后相机超时")
            return True
        previous = n._step_state
        _, _, mode = n._run_active_step_cycle(now)
        if previous != "TAKEOFF_RUN" and n._step_state == "TAKEOFF_RUN":
            self._run_started = now
            self._progress_at = now
            self._progress_m = n._step_forward_travel()
            self._waiting_logged = False
            self.delay_started = None
            self._update_delay(now, self._progress_m)
        if n._step_state in ("STOPPED", "CALIB_HOLD", "WAIT_TOPIC"):
            n._wait_for_operator("跳台异常 " + mode)
        elif n._step_done_this_lap and not n._step_active():
            router.course.steps[self.lap] = "SEQUENCE_DONE"
            router.last_time = router.last_pose = None
            if mode == "step_post_line_reacquired":
                # Two new line observations already ended the landing guard.
                # Do not blind the second bend for the rest of the old timer.
                n._step_roundabout_enable_after = now
            router.retry_started_at = max(now, n._step_roundabout_enable_after)
            n.vision.reset_path()
            n.patrol_controller.reset()
            n._search_side_memory = None
            n._search_side_direction = None
            for attr in ("_approach_recovery", "_pre_loss_bend"):
                if hasattr(n, attr):
                    getattr(n, attr).reset()
            # Never replay the pre-jump frame/command. The next new frame
            # belongs to patrol, even if post-line confirmation timed out.
            with n._frame_lock:
                n._last_processed_sequence = n._frame_sequence
            n._set_patrol_posture()
            n.get_logger().warn(f"PATROL_STEP_RETURN lap={self.lap+1} mode={mode} phase={router.phase}")
        return True
