"""Exclusive step control in automatic patrol (menu 8 and recorded 7/2)."""
from dataclasses import replace
import math
import time


ALIGN_TIMEOUT_S = 5.0
DEPTH_LOSS_HOLD_S = 0.80
ALIGN_SAMPLE_AGE_S = 0.25
POSE_ASSIST_MIN_CONFIDENCE = 0.75


class StepBridge:
    def __init__(self, node, base):
        if not (base.ENABLE_MOTION and base.STEP_ENABLED and base.STEP_OPERATOR_TOPIC_MODE):
            raise ValueError("自动跳台需要实车模式和深度确认控制器")
        self.node = node
        self.base = base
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
        n.get_logger().warn(f"PATROL_STEP_ARM lap={self.lap+1} 等待深度确认和黑线对正")

    def _clear_candidates(self):
        n = self.node
        self.aligning = False
        self._last_stamp = None
        self._depth_delay = 0.
        self._last_used = None
        self._lost_since = None
        self._pose_count = 0
        n._reset_step_takeover_latches("patrol_step_reset")
        n._reset_step_turn_tracking("patrol_step_reset")
        n._latest_step_detection = None
        n._latest_step_detection_time = 0.

    def interrupt(self):
        n = self.node
        n._publish_jump_false_only()
        if self.aligning or n._step_active():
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

    def _valid_depth(self, det):
        b = self.base
        return (det is not None and det.detected
                and 0.0 < det.distance <= b.STEP_OPERATOR_WAIT_MAX_DISTANCE_M
                and b.STEP_RACE_CANDIDATE_MIN_HEIGHT_M <= det.height <= b.STEP_RACE_CANDIDATE_MAX_HEIGHT_M
                and math.isfinite(det.confidence) and det.confidence >= b.STEP_RACE_CANDIDATE_MIN_CONFIDENCE)

    def accept_depth(self, det):
        """Do not refresh timestamps or increment evidence for repeated images."""
        stamp = getattr(getattr(det, "header", None), "stamp", None)
        delay = 0.
        if stamp is not None:
            key = stamp.sec * 1_000_000_000 + stamp.nanosec
            if not key or (self._last_stamp is not None and key <= self._last_stamp):
                return False
            # Astra publishes node.now() in the original depth image header.
            delay = (self.node.get_clock().now().nanoseconds - key) / 1e9
            if not 0. <= delay <= ALIGN_SAMPLE_AGE_S:
                return False
            self._last_stamp = key
        if self.aligning:
            now = time.monotonic()
            if not self._valid_depth(det) or not self._recent(now):
                self._lose_depth(now)
        self._depth_delay = delay
        return True

    def _recent(self, now):
        return 0 <= now - self.node._latest_step_detection_time + self._depth_delay <= ALIGN_SAMPLE_AGE_S

    def _lose_depth(self, now):
        if self._lost_since is None:
            self._lost_since = now
            self.node.get_logger().warn("PATROL_STEP_DEPTH_HOLD 对正时深度中断，停止并重新确认")
        if self._last_used is not None or self.node._step_depth_history:
            self._last_used = None
            self._pose_count = 0
            self.node._reset_step_takeover_latches("step_align_depth_lost")

    def _guard(self, now):
        """Also runs on repeated RGB frames before any old command can be sent."""
        n = self.node
        det = n._latest_step_detection
        candidate = self._valid_depth(det)
        valid = candidate and self._recent(now)
        if not self.aligning:
            if (not candidate or n.phase not in self.base.STEP_TRIGGER_PHASES
                    or not n._step_arm_window_ready()[0]):
                return False
            self.aligning = True
            self._started = now
            self._next_log = now
            n.patrol_controller.reset()
            n._publish_zero()
            n.get_logger().warn(f"PATROL_STEP_ALIGN J3 对正接管 d={det.distance:.3f}m")

        reason = None
        if not n._step_odom_fresh(now):
            reason = "台阶对正里程超时"
        elif valid and det.distance < self.base.STEP_OPERATOR_MIN_LIVE_EXECUTE_DISTANCE_M:
            reason = "台阶距离过近，未完成对正，请检查位置"
        elif self._lost_since is not None and now - self._lost_since >= DEPTH_LOSS_HOLD_S:
            reason = "台阶对正深度未恢复"
        elif now - self._started >= ALIGN_TIMEOUT_S:
            reason = "台阶对正超时"
        if reason:
            n._wait_for_operator(reason)
            return True
        if not valid:
            self._lose_depth(now)
        if self._lost_since is not None and n._last_command != (0., 0.):
            n._publish_zero()
            n._publish_jump_false_only()
        return False

    def _support(self, result, det, fresh_pair):
        """A fitted value without a measured near/mid band cannot authorize takeoff."""
        b = self.base
        bands = self.node.vision._previous_band_x

        def measured(section):
            return any(x is not None for x in section)

        line = (result.line_valid and result.confidence >= b.STEP_OPERATOR_ALIGN_MIN_CONFIDENCE
                and result.valid_bands >= b.STEP_OPERATOR_ALIGN_MIN_VALID_BANDS
                and measured(bands[:3]) and measured(bands[3:5])
                and math.isfinite(result.near_error) and math.isfinite(result.mid_error))
        pose_ok = (det.pose_valid and abs(det.edge_angle_rad) <= b.STEP_DEPTH_ALIGN_MAX_EDGE_ANGLE_RAD
                   and abs(det.lateral_offset_m) <= b.STEP_DEPTH_ALIGN_MAX_LATERAL_OFFSET_M)
        assist = (pose_ok and det.confidence >= POSE_ASSIST_MIN_CONFIDENCE
                  and det.distance <= b.STEP_DEPTH_POSE_JUMP_POINT_DISTANCE_M)
        if fresh_pair:
            self._pose_count = self._pose_count + 1 if assist else 0
        far_ok = (measured(bands[5:]) and
                  abs(result.mid_error - result.far_error) <= b.STEP_OPERATOR_ALIGN_MAX_MID_FAR_DELTA)
        support = "blocked"
        if line and (pose_ok or not det.pose_valid):
            if far_ok:
                support = "visual"
            elif self._pose_count >= b.STEP_DEPTH_ALIGN_CONFIRM_FRAMES:
                support = "depth_assisted"
        return support, line, far_ok, pose_ok

    def _command(self, result, det, line, far_ok, pose_ok):
        b = self.base
        if det.pose_valid and not pose_ok:
            if math.isfinite(det.edge_angle_rad) and math.isfinite(det.lateral_offset_m):
                return 0., b.step_pose_turn(det), "step_depth_pose_align"
            return 0., 0., "step_invalid_pose_hold"
        if not line:
            return 0., 0., "step_line_hold"
        speed, mode = b.step_alignment_speed(det.distance)
        return speed, b.step_alignment_turn(result, near_mid_only=not far_ok), mode

    def inspect(self, frame, captured_at):
        n = self.node
        if n._step_done_this_lap:
            return False
        n._update_seek_roundabout_progress()
        if not self.aligning and self._guard(time.monotonic()):
            return True
        if not self.aligning:
            return False
        det = n._latest_step_detection
        result = n.vision.process(frame, roundabout=False, use_dynamic_offset=False,
                                  show_yellow_debug=False)
        now = time.monotonic()
        if now-captured_at > n.patrol_tuning.image_timeout_seconds:
            n._wait_for_operator("台阶对正图像处理超时")
            return True
        if self._guard(now):
            return True
        if det is not n._latest_step_detection or not self._valid_depth(det) or not self._recent(now):
            linear, angular, mode = 0., 0., "step_depth_hold"
        else:
            fresh_pair = self._last_used != n._latest_step_detection_time
            self._last_used = n._latest_step_detection_time
            support, line, far_ok, pose_ok = self._support(result, det, fresh_pair)
            if n._try_operator_gated_step(result, now, patrol_alignment=support, fresh_pair=fresh_pair):
                confirmed = n._step_align_last_reason
                self._lock(det, now)
                if n._step_state == "LOCKED":
                    n._report_step_alignment(frame, captured_at, result, "step_alignment_complete",
                                             now, confirmation=confirmed)
                return True
            if not n._step_aux_confirm_latched:
                n._step_align_last_reason = n._step_aux_confirm_reason
            elif support == "blocked":
                n._step_align_last_reason = (
                    f"line={int(line)} far={int(far_ok)} pose={int(pose_ok)} "
                    f"pose_streak={self._pose_count} edge={det.edge_angle_rad:.3f} "
                    f"lateral={det.lateral_offset_m:.3f}")
            if self._lost_since is not None and not n._step_aux_confirm_latched:
                linear, angular, mode = 0., 0., "step_depth_reconfirm"
            else:
                self._lost_since = None
                linear, angular, mode = self._command(result, det, line, far_ok, pose_ok)
        n._publish_jump_false_only()
        n._publish_command(linear, angular)
        n._last_command = (linear, angular)
        n._last_motion_update_time = now
        if now >= self._next_log:
            self._next_log = now + .40
            n.get_logger().info(
                f"PATROL_STEP_ALIGN {mode} v={linear:.3f} w={angular:+.3f} "
                f"align={n._step_align_frames}/{self.base.STEP_OPERATOR_ALIGN_CONFIRM_FRAMES} "
                f"{n._step_align_last_reason}")
        n._report_step_alignment(frame, captured_at, result, mode, now)
        return True

    def _lock(self, det, now):
        n = self.node
        # Same acknowledgement as the donor's automatic race console, only
        # for this freshly confirmed WAIT_TOPIC. Never accept an old command.
        b = self.base
        if (n._step_state != "WAIT_TOPIC" or not self._recent(time.monotonic())
                or n._latest_step_detection is not det
                or not n._step_odom_fresh(now) or n._step_wait_detection is not det
                or not b.STEP_OPERATOR_MIN_LIVE_EXECUTE_DISTANCE_M <= det.distance <= b.STEP_OPERATOR_WAIT_MAX_DISTANCE_M):
            n._wait_for_operator("台阶执行窗口或里程无效")
            return
        self.aligning = False
        n.get_logger().info(f"PATROL_STEP_CONFIRMED d={det.distance:.3f}m {n._step_align_last_reason}")
        n._step_execute_requested = True
        n.vision.router.course.steps[self.lap] = "ACTIVE"
        n.patrol_controller.reset()
        n._run_active_step_cycle(now)
        if n._step_state != "LOCKED":
            n._wait_for_operator("台阶锁定失败")

    def tick(self, now):
        n = self.node
        router = n.vision.router
        if router.course.lap != self.lap:
            self._begin_lap()
        if not n._step_active():
            if n._step_done_this_lap:
                return False
            if self._guard(now):
                return True
            if not self.aligning and not n._step_detection_fresh(now):
                n._fault_stop("step_depth_timeout", now)
                return True
            return False
        if (n._step_state in ("LOCKED", "APPROACH", "TAKEOFF_RUN") and not n._step_odom_fresh(now)):
            n._wait_for_operator("起跳前里程超时")
            return True
        if n._step_state in ("POST_HEADING", "POST_FORWARD") and (
                not n._camera_healthy or now-n._latest_frame_time > n.patrol_tuning.image_timeout_seconds):
            n._wait_for_operator("落地后相机超时")
            return True
        _, _, mode = n._run_active_step_cycle(now)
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
