"""Opt-in li-5.39 step ownership for the Two patrol node (menu 8 only)."""
from dataclasses import replace
import time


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
        n._reset_step_takeover_latches("patrol_step_reset")
        n._reset_step_turn_tracking("patrol_step_reset")
        n._latest_step_detection = None
        n._latest_step_detection_time = 0.

    def interrupt(self):
        n = self.node
        n._publish_jump_false_only()
        if n._step_active():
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

    def inspect(self, frame, captured_at):
        n = self.node
        if n._step_done_this_lap:
            return False
        n._update_seek_roundabout_progress()
        # Run the original full-frame alignment estimator only near candidates.
        det = n._latest_step_detection
        if det is None or not det.detected:
            n._step_align_frames = 0
            n._step_waiting_alignment = False
            n._step_aux_confirm_latched = False
            n._step_aux_confirm_frames = 0
            n._step_aux_confirm_started_at = 0.
            return False
        result = n.vision.process(frame, roundabout=False, use_dynamic_offset=True,
                                  show_yellow_debug=False)
        now = time.monotonic()
        if now-captured_at > n.patrol_tuning.image_timeout_seconds:
            n._fault_stop("step_processing_timeout", now)
            return True
        if not n._step_detection_fresh(now):
            n._fault_stop("step_depth_timeout", now)
            return True
        if not n._try_operator_gated_step(result, now):
            # A confirmed step already inside the minimum distance cannot
            # safely be treated as an ordinary stretch of road.
            if (n._step_waiting_alignment and n._step_aux_confirm_latched
                    and 0. < det.distance < self.base.STEP_OPERATOR_MIN_LIVE_EXECUTE_DISTANCE_M):
                n._wait_for_operator("台阶距离过近，未完成对正，请检查位置")
                return True
            return False
        # Same acknowledgement as the donor's automatic race console, only
        # for this freshly confirmed WAIT_TOPIC. Never accept an old command.
        b = self.base
        if (n._step_state != "WAIT_TOPIC" or not n._step_detection_fresh(now)
                or not n._step_odom_fresh(now) or n._step_wait_detection is not det
                or not b.STEP_OPERATOR_MIN_LIVE_EXECUTE_DISTANCE_M <= det.distance <= b.STEP_OPERATOR_WAIT_MAX_DISTANCE_M):
            n._wait_for_operator("台阶执行窗口或里程无效")
            return True
        n._step_execute_requested = True
        n.vision.router.course.steps[self.lap] = "ACTIVE"
        n.patrol_controller.reset()
        n._run_active_step_cycle(now)
        if n._step_state != "LOCKED":
            n._wait_for_operator("台阶锁定失败")
        return True

    def tick(self, now):
        n = self.node
        router = n.vision.router
        if router.course.lap != self.lap:
            self._begin_lap()
        if not n._step_active():
            if not n._step_done_this_lap and not n._step_detection_fresh(now):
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
