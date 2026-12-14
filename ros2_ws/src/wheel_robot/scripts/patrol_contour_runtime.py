#!/usr/bin/env python3
"""ROS-free helpers for the opt-in fixed-speed patrol experiment.

7.25 reference sequence: road binary -> contour -> row edges -> short-gap
repair -> row midpoints. V14 retains V11 near-priority NORMALIZED errors and
separates tracking from ordered ring/crosswalk tasks. No servo/PWM copied.
"""
from dataclasses import dataclass, fields, replace
import hashlib
import math
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import yaml


@dataclass(frozen=True)
class PatrolTuning:
    enabled: int = 1
    fixed_speed_m_s: float = 0.65
    pre_loss_bend_enabled: int = 0
    steering_gain: float = 1.08
    steering_kd: float = 0.018
    error_filter_alpha: float = 0.48
    max_error_derivative: float = 3.0
    max_turn_rad_s: float = 2.0
    linear_accel_m_s2: float = 0.65
    angular_accel_rad_s2: float = 3.0
    corner_start_error: float = 0.25
    corner_full_error: float = 0.70
    # 急弯权限的置信度门控。低置信度的大误差通常是画面在两块黑结构之间跳动，
    # 不是真急弯；旧写法把它们当满权限急弯处理，观测跳一次车就甩一次。
    corner_min_confidence: float = 0.45
    corner_full_confidence: float = 0.75
    # 急弯时的误差滤波上限。旧写法在 corner_strength=1 时把 alpha 升到 1.0，
    # 也就是“越急弯越不滤波”，与抑制抖动正好相反。
    corner_filter_alpha_ceiling: float = 0.88
    corner_angular_accel_rad_s2: float = 10.0
    unwind_angular_accel_rad_s2: float = 10.0
    rescue_corner_confidence: float = 0.55
    path_jump_error: float = 0.65
    path_jump_confirm_frames: int = 2
    target_x_ratio: float = 0.50
    black_enabled: int = 1
    black_min_confidence: float = 0.26
    contour_enabled: int = 1
    contour_order_enabled: int = 0
    black_return_frames: int = 3
    handoff_seconds: float = 0.15
    road_max_near_jump_ratio: float = 0.25
    road_single_edge_hold_seconds: float = 0.40
    road_width_probe_seconds: float = 0.20
    loss_hold_seconds: float = 0.80
    search_enabled: int = 1
    search_max_seconds: float = 3.0
    search_max_distance_m: float = 1.8
    search_degraded_enabled: int = 1
    search_degraded_speed_m_s: float = 0.12
    search_hard_max_seconds: float = 8.0
    search_hard_max_distance_m: float = 2.6
    ring_entry_advance_m: float = 0.12
    ring_approach_handoff_enabled: int = 0
    ring_approach_main_hold_seconds: float = 0.30
    ring_approach_recovery_speed_m_s: float = 0.15
    ring_entry_approach_max_m: float = 0.60
    # 2026-11-23：有的入环位姿根本没有“分叉左支”，只有一条向左弯的主虚线链
    # （vv main valid、branch=0）。允许主链连续左弯作为探左证据，否则环岛永远
    # 识别不到。仍受 advance/approach/探左时长和失败释放约束。
    ring_entry_main_curve_enabled: int = 1
    # 主链 near/mid 误差上限（负数=向左），默认 -0.03/-0.08。
    ring_entry_main_curve_near: float = -0.03
    ring_entry_main_curve_mid: float = -0.08
    # 连续满足帧数，1..20，默认2。
    ring_entry_main_curve_frames: int = 2
    # 主链不能已经偏到画面边（否则是车自己偏了，不是入环线）；|near|/|mid| 上限。
    ring_entry_main_curve_max_near: float = 0.25
    ring_entry_main_curve_max_mid: float = 0.30
    # 虚线链近端至少到画面多低（0..1），默认0.75；太远不算。
    ring_entry_main_curve_min_near_ratio: float = 0.75
    ring_dash_recovery_speed_m_s: float = 0.12
    ring_dash_recovery_turn_rad_s: float = 0.40
    ring_dash_recovery_turn_seconds: float = 0.80
    ring_entry_evidence_seconds: float = 0.35
    ring_entry_latch_max_distance_m: float = 0.20
    ring_entry_preview_gain: float = 2.0
    ring_entry_preview_heading_gain: float = 0.80
    ring_entry_preview_y_ratio: float = 0.40
    ring_entry_probe_seconds: float = 0.30
    ring_entry_probe_extend_enabled: int = 1
    ring_entry_probe_max_seconds: float = 0.90
    ring_entry_probe_max_turn_deg: float = 60.0
    corner_exit_confirm_frames: int = 3
    corner_exit_error: float = 0.12
    ring_candidate_hold_seconds: float = 0.60
    bounded_recovery_enabled: int = 0
    search_recovery_speed_m_s: float = 0.30
    search_turn_rad_s: float = 0.80
    search_default_direction: int = 1
    reacquire_confirm_frames: int = 3
    maintain_cruise_during_search: int = 1
    image_timeout_seconds: float = 0.35
    crop_left_ratio: float = 0.0
    crop_right_ratio: float = 0.0
    crop_top_ratio: float = 0.0
    roi_top_ratio: float = 0.25
    roi_bottom_ratio: float = 0.98
    blue_h_min: int = 90
    blue_h_max: int = 140
    blue_s_min: int = 90
    blue_v_min: int = 35
    blue_weak_s_min: int = 25
    blue_weak_br_delta: int = 8
    blue_weak_min_area_ratio: float = 0.005
    blue_context_radius_ratio: float = 0.10
    road_blue_contrast_gray: int = 25
    white_s_max: int = 110
    white_v_min: int = 90
    close_kernel_px: int = 3
    black_gap_fill_px: int = 12
    road_max_row_step_ratio: float = 0.08
    road_history_weight: float = 0.25
    min_road_area_ratio: float = 0.04
    seed_bottom_ratio: float = 0.85
    seed_half_width_ratio: float = 0.15
    min_road_width_ratio: float = 0.12
    min_observed_rows_ratio: float = 0.20
    max_repair_gap_rows: int = 6
    road_near_y_ratio: float = 0.86
    road_near_gap_ratio: float = 0.18
    road_mid_y_ratio: float = 0.60
    road_far_y_ratio: float = 0.38
    display_fps: float = 10.0
    posture_height_m: float = 0.15
    posture_roll_deg: float = 0.0
    posture_pitch_deg: float = 25.0
    posture_slide_m: float = 0.0
    roundabout_enabled: int = 1
    roundabout_arm_seconds: float = 6.0
    roundabout_arm_distance_m: float = 1.0
    roundabout_timeout_enabled: int = 1
    roundabout_first_timeout_seconds: float = 30.0
    roundabout_second_timeout_seconds: float = 45.0
    roundabout_gate_strong_score: float = 0.82
    roundabout_gate_weak_score: float = 0.78
    roundabout_gate_evidence: float = 2.4
    roundabout_approach_distance_m: float = 0.05
    vv_dash_min_blocks: int = 4
    vv_dash_confirm_frames: int = 1
    vv_dash_roi_top_ratio: float = 0.22
    vv_dash_roi_bottom_ratio: float = 0.90
    vv_dash_max_x_spread_px80: float = 18.0
    vv_dash_min_gap_rows56: float = 3.0
    vv_dash_entry_near_ratio: float = 0.66
    roundabout_first_marker_cooldown_seconds: float = 1.0
    roundabout_first_marker_pass_distance_m: float = 0.20
    roundabout_entry_gate_near_ratio: float = 0.72
    roundabout_entry_confirm_frames: int = 2
    roundabout_entry_near_hold_seconds: float = 0.25
    roundabout_entry_observe_seconds: float = 0.35
    roundabout_entry_near_advance_ratio: float = 0.03
    roundabout_entry_left_gap_ratio: float = 0.025
    roundabout_entry_branch_divergence_ratio: float = 0.015
    roundabout_retry_seconds: float = 2.0
    roundabout_retry_distance_m: float = 0.50
    roundabout_entry_branch_rearm_enabled: int = 1
    roundabout_approach_memory_seconds: float = 0.80
    roundabout_approach_gap_seconds: float = 0.30
    roundabout_approach_route_delta: float = 0.30
    roundabout_path_dropout_seconds: float = 0.25
    roundabout_observed_exit_seconds: float = 0.35
    roundabout_observed_exit_agreement: float = 0.12
    roundabout_approach_max_seconds: float = 8.0
    roundabout_entry_min_seconds: float = 0.6
    roundabout_entry_distance_m: float = 0.45
    roundabout_entry_min_yaw_rad: float = 0.35
    roundabout_path_confirm_frames: int = 3
    roundabout_follow_min_seconds: float = 2.0
    roundabout_follow_min_distance_m: float = 0.50
    roundabout_exit_min_yaw_rad: float = 1.5
    roundabout_exit_solid_score: float = 0.65
    roundabout_exit_left_max_ratio: float = 0.65
    roundabout_follow_max_seconds: float = 28.0
    roundabout_exit_distance_m: float = 0.45
    roundabout_route_max_seconds: float = 10.0
    roundabout_rearm_seconds: float = 12.0
    roundabout_rearm_distance_m: float = 3.0
    roundabout_search_turn_rad_s: float = 0.8
    roundabout_path_agreement: float = 0.30
    roundabout_heading_gain: float = 0.60
    roundabout_left_preview_enabled: int = 1
    roundabout_entry_stable_seconds: float = 0.20
    roundabout_entry_path_delta: float = 0.18
    roundabout_path_max_gap_seconds: float = 0.20
    # 左探失败释放后的立即左找窗口。探左结束后旧逻辑会先按最后一次
    # 任务命令(0,0)直行/停车约0.5s，再等普通找线0.8s才开始左转；
    # 这段空档让车离开环口。窗口内直接以左找方向进入普通找线。
    roundabout_entry_search_seconds: float = 0.80
    # 同一环岛连续左探失败的最大次数；达到后报 ring_entry_unconfirmed 并等人工，
    # 不再无限绕环重试。0=不限制。失败计数在真实出环/重置课程/人工恢复时清零。
    roundabout_max_failed_entries: int = 2
    roundabout_route_memory_seconds: float = 1.20
    roundabout_route_max_delta: float = 0.30
    roundabout_gate_tracking_enabled: int = 1
    roundabout_gate_track_min_score: float = 0.70
    roundabout_gate_track_frames: int = 4
    roundabout_gate_track_max_gap_seconds: float = 0.20
    roundabout_gate_track_max_x_ratio: float = 0.10
    roundabout_partial_gate_enabled: int = 1
    roundabout_partial_gate_min_blocks: int = 3
    roundabout_partial_gate_min_left_blocks: int = 2
    roundabout_partial_gate_left_ratio: float = 0.55
    roundabout_partial_gate_min_span_ratio: float = 0.16
    roundabout_partial_gate_frames: int = 4
    roundabout_partial_gate_min_seconds: float = 0.10
    roundabout_exit_corner_enabled: int = 0
    roundabout_exit_corner_min_span_ratio: float = 0.12
    roundabout_exit_corner_min_shift_ratio: float = 0.08
    roundabout_entry_turn_rad_s: float = 1.20
    roundabout_entry_acquire_yaw_deg: float = 55.0
    roundabout_entry_commit_enabled: int = 1
    roundabout_entry_min_observed_span_ratio: float = 0.16
    roundabout_entry_check_seconds: float = 2.0
    roundabout_entry_required_turn_deg: float = 30.0
    roundabout_entry_acquire_max_seconds: float = 3.0
    roundabout_heading_enabled: int = 1
    roundabout_heading_source: int = 0  # 0 valid IMU then odom; 1 IMU only; 2 odom only
    roundabout_heading_timeout_seconds: float = 0.35
    roundabout_heading_max_rate_rad_s: float = 6.0
    roundabout_heading_disagreement_deg: float = 45.0
    roundabout_require_exit_route: int = 1
    roundabout_exit_acquire_max_seconds: float = 2.5
    roundabout_exit_commit_enabled: int = 1
    roundabout_exit_commit_seconds: float = 5.0
    roundabout_exit_commit_distance_m: float = 3.5
    roundabout_exit_commit_max_delta: float = 0.28
    roundabout_exit_commit_straight_frames: int = 3
    roundabout_exit_recovery_seconds: float = 0.40
    roundabout_post_exit_guard_enabled: int = 1
    roundabout_post_exit_guard_seconds: float = 3.0
    roundabout_post_exit_left_limit_rad_s: float = 0.20
    # ----- 轮廓/拐点巡线（patrol_contour_line.py）-----
    # 0/1，默认0；开启后每帧用连通域道路掩膜计算左右边线/中线，并在检测到
    # 入环左上拐点或出环右侧折角时，对当前路径做短时有界横向拉线。
    contour_corner_enabled: int = 0
    # 0/1，默认0；开启后黑线/道路路径都无效时，用连通域道路中线做短时接管。
    contour_takeover_enabled: int = 0
    # 轮廓接管最长时间，秒(0,2]，默认0.60；只接管短时丢线，不能长期替代黑线巡线。
    contour_takeover_max_seconds: float = 0.60
    # 距最近一次黑线有效最长时间，秒(0,1]，默认0.35；超过就按真正丢线去搜索。
    contour_takeover_max_gap_seconds: float = 0.35
    # 轮廓接管与最近黑线路径的 near/mid 允许差，0..1，默认0.30；防止接管到另一条线。
    contour_takeover_agree_delta: float = 0.30
    # 轮廓观测最小间隔，秒(0,1]，默认0.15；轮廓是辅助，不能拖慢主控制环。
    contour_update_seconds: float = 0.15
    # 道路/轮廓兜底路径的置信度低于此值时降速到 search_recovery_speed_m_s，
    # 0=关闭。2026-11-23 19:15：road conf 0.23~0.34 仍以 0.65 走 S 弯导致丢线。
    road_low_confidence_cap: float = 0.45
    # SEEK 弯前降速门：线到边缘/转向接近饱和时先降到 search_recovery_speed_m_s。
    # 2026-11-23 19:32：原 0.55 门太晚，0.65m/s 入弯减速不及丢线。
    search_edge_cap_error: float = 0.40
    # 上一帧转向达到该比例 max_turn_rad_s 且误差>=0.30 时也降速。
    search_edge_cap_prev_ratio: float = 0.60
    # 换向帧降速：上一帧转向与当前误差方向相反（正在反向）时降到该速度；0=关闭。
    reversal_speed_m_s: float = 0.22
    # 判定“正在反向”的上一帧转向阈值比例，0..1，默认0.50。
    reversal_angular_ratio: float = 0.50
    # 入环拐点后至少多少秒才允许出环拐点，秒(0,5]，默认1.5；防止刚进就误出。
    contour_corner_min_ring_seconds: float = 1.50
    # 连通域道路掩膜：不确定灰色最低亮度V，0..255，默认70；蓝区仍排除。
    contour_corner_gray_v_min: float = 70.0
    # 连通域最小面积占ROI比例，(0,1]，默认0.04；滤掉碎块。
    contour_corner_min_area_ratio: float = 0.04
    # 拐点判定最小转角，度(20,150]，默认55；越小越敏感。
    contour_corner_min_angle_deg: float = 55.0
    # 入环拐点横向拉线量（归一化误差），(0,1]，默认0.28；正值使车向左。
    contour_corner_entry_pull: float = 0.28
    # 入环拉线持续时间，秒(0,3]，默认0.80。
    contour_corner_entry_seconds: float = 0.80
    # 出环右拐点横向拉线量，默认0.22。
    contour_corner_exit_pull: float = 0.22
    # 出环拉线持续时间，默认0.90。
    contour_corner_exit_seconds: float = 0.90
    # 同一类拐点重复触发最小间隔，秒>=0，默认2.0。
    contour_corner_cooldown_seconds: float = 2.0
    roundabout_loop_min_turn_deg: float = 300.0
    roundabout_loop_return_tolerance_deg: float = 35.0
    roundabout_loop_min_distance_m: float = 1.0
    roundabout_loop_min_coherence: float = 0.65
    roundabout_visual_exit_min_turn_deg: float = 240.0
    roundabout_follow_speed_multiplier: float = 1.30
    roundabout_follow_boost_delay_seconds: float = 1.0
    roundabout_follow_boost_min_turn_deg: float = 100.0
    roundabout_scale_tracking_turn: int = 1
    roundabout_yaw_exit_recovery_seconds: float = 0.80
    roundabout_yaw_exit_heading_gain: float = 1.40
    crosswalk_enabled: int = 1
    crosswalk_independent_stop_enabled: int = 0
    crosswalk_preview_enabled: int = 0
    crosswalk_preview_speed_m_s: float = 0.20
    crosswalk_preview_confirm_frames: int = 2
    crosswalk_preview_roi_top_ratio: float = 0.20
    crosswalk_preview_roi_bottom_ratio: float = 0.55
    crosswalk_preview_hold_seconds: float = 0.50
    crosswalk_confirm_frames: int = 2
    crosswalk_min_stripes: int = 4
    crosswalk_good_rows: int = 3
    crosswalk_roi_top_ratio: float = 0.24
    crosswalk_roi_bottom_ratio: float = 0.82
    crosswalk_min_span_ratio: float = 0.35
    crosswalk_delay_after_roundabout: float = 1.5
    crosswalk_first_min_seconds: float = 0.0
    crosswalk_repeat_min_seconds: float = 0.0
    crosswalk_visual_release_enabled: int = 0
    crosswalk_visual_release_seconds: float = 18.0
    crosswalk_visual_release_frames: int = 3
    crosswalk_visual_release_min_stripes: int = 5
    crosswalk_approach_distance_m: float = 0.25
    crosswalk_stop_seconds: float = 3.0
    crosswalk_clear_seconds: float = 3.0
    crosswalk_clear_speed_m_s: float = 0.0
    crosswalk_resume_tracking: int = 1
    crosswalk_ignore_after_stop_seconds: float = 5.0
    crosswalk_heading_gain: float = 1.2
    finish_after_second_crosswalk: int = 1
    second_crosswalk_finish_distance_m: float = 1.0
    crosswalk_task_max_seconds: float = 12.0

    def validate(self):
        """Reject an entire bad save; never silently clip a requested speed."""
        for field in fields(self):
            value = getattr(self, field.name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{field.name} 必须是数值（开关用0/1）")
            if not math.isfinite(value):
                raise ValueError(f"{field.name} 必须是有限数")
        for name in ("roundabout_approach_memory_seconds","roundabout_approach_gap_seconds","roundabout_path_dropout_seconds","roundabout_observed_exit_seconds"):
            if not 0<getattr(self,name)<=2:
                raise ValueError(f"{name} 必须在(0,2]秒")
        if self.roundabout_approach_gap_seconds>self.roundabout_approach_memory_seconds:
            raise ValueError("入口短缺帧窗口不能大于独立主路记忆窗口")
        for name in ("roundabout_approach_route_delta","roundabout_observed_exit_agreement"):
            if not 0<getattr(self,name)<=1:
                raise ValueError(f"{name} 必须在(0,1]")
        if self.crosswalk_visual_release_enabled!=0 or self.crosswalk_resume_tracking!=1:
            raise ValueError("V14禁止横道越级放行/盲直行：visual_release_enabled须0，resume_tracking须1")
        for name,low,high in (("vv_dash_min_blocks",2,12),("vv_dash_confirm_frames",1,10)):
            value=getattr(self,name)
            if int(value)!=value or not low<=value<=high:
                raise ValueError(f"{name} 必须为{low}..{high}整数")
        if not 0<=self.vv_dash_roi_top_ratio<self.vv_dash_roi_bottom_ratio<=1:
            raise ValueError("VV虚线ROI上下界必须有序且位于0..1")
        if not self.vv_dash_roi_top_ratio<self.vv_dash_entry_near_ratio<=self.vv_dash_roi_bottom_ratio:
            raise ValueError("VV入口近端比例必须位于虚线ROI内")
        if not 0<self.vv_dash_max_x_spread_px80<=40 or not 0<=self.vv_dash_min_gap_rows56<=10:
            raise ValueError("VV虚线列宽/间隙超出80x56参考网格范围")
        if self.roundabout_first_marker_cooldown_seconds<=0 or self.roundabout_first_marker_pass_distance_m<=0:
            raise ValueError("首次标记冷却时间和通过距离必须为正数")
        if self.roundabout_first_marker_cooldown_seconds>=self.roundabout_approach_max_seconds:
            raise ValueError("首次标记冷却必须短于入口搜寻最长时间，避免永远等不到入环")
        for name in ("roundabout_entry_observe_seconds", "roundabout_retry_seconds"):
            if not math.isfinite(getattr(self,name)) or getattr(self,name)<=0:
                raise ValueError(f"{name} 必须为有限正数")
        for name in ("roundabout_entry_near_advance_ratio", "roundabout_entry_left_gap_ratio", "roundabout_entry_branch_divergence_ratio"):
            if not 0<getattr(self,name)<.5:
                raise ValueError(f"{name} 必须在(0,0.5)")
        if not math.isfinite(self.roundabout_retry_distance_m) or self.roundabout_retry_distance_m<0:
            raise ValueError("环岛重找距离必须有限非负")
        for name in ("roundabout_partial_gate_enabled", "roundabout_require_exit_route", "roundabout_exit_commit_enabled", "roundabout_entry_commit_enabled", "roundabout_post_exit_guard_enabled"):
            if getattr(self,name) not in (0,1):
                raise ValueError(f"{name} 必须为0或1")
        if not 0<self.roundabout_post_exit_guard_seconds<=10:
            raise ValueError("出环后航向保护时间必须在(0,10]秒")
        if not 0<=self.roundabout_post_exit_left_limit_rad_s<=self.max_turn_rad_s:
            raise ValueError("出环后左转角上限必须在0..max_turn_rad_s")
        if self.roundabout_follow_boost_delay_seconds<0 or not 0<=self.roundabout_follow_boost_min_turn_deg<=360:
            raise ValueError("环内倍率延迟须>=0、累计实测转角门须在0..360度")
        if not 0<self.roundabout_exit_recovery_seconds<=2:
            raise ValueError("出口弱路径恢复窗口须在(0,2]秒，不能靠弱观测无限续期")
        for name in ("roundabout_partial_gate_min_seconds", "roundabout_exit_acquire_max_seconds", "roundabout_exit_commit_seconds", "roundabout_exit_commit_distance_m"):
            if getattr(self,name)<=0:
                raise ValueError(f"{name} 必须>0，关闭功能请使用对应开关")
        for name in ("roundabout_partial_gate_left_ratio", "roundabout_partial_gate_min_span_ratio", "roundabout_exit_commit_max_delta"):
            if not 0<getattr(self,name)<=1:
                raise ValueError(f"{name} 必须在(0,1]")
        for name in ("roundabout_partial_gate_frames", "roundabout_exit_commit_straight_frames"):
            if int(getattr(self,name))!=getattr(self,name) or not 1<=getattr(self,name)<=20:
                raise ValueError(f"{name} 必须是1..20整数")
        if not 0<self.roundabout_heading_disagreement_deg<=180:
            raise ValueError("heading_disagreement须在(0,180]度，冲突时禁止偏航证明而非盲信IMU")
        if (int(self.roundabout_partial_gate_min_blocks)!=self.roundabout_partial_gate_min_blocks
                or not 3<=self.roundabout_partial_gate_min_blocks<=10
                or int(self.roundabout_partial_gate_min_left_blocks)!=self.roundabout_partial_gate_min_left_blocks
                or not 2<=self.roundabout_partial_gate_min_left_blocks<=self.roundabout_partial_gate_min_blocks):
            raise ValueError("部分入口须3..10块，左侧块数为2..总块数整数")
        for name in ("enabled", "black_enabled", "contour_enabled", "search_enabled", "roundabout_enabled", "roundabout_timeout_enabled", "roundabout_left_preview_enabled", "maintain_cruise_during_search", "crosswalk_enabled", "crosswalk_visual_release_enabled", "finish_after_second_crosswalk"):
            if getattr(self, name) not in (0, 1):
                raise ValueError(f"{name} 必须为0或1")
        for name in ("roundabout_gate_tracking_enabled", "roundabout_exit_corner_enabled"):
            if getattr(self, name) not in (0, 1):
                raise ValueError(f"{name} 必须为0或1")
        for name in ("search_degraded_enabled", "roundabout_heading_enabled", "roundabout_scale_tracking_turn", "crosswalk_resume_tracking", "roundabout_entry_branch_rearm_enabled", "ring_entry_probe_extend_enabled"):
            if getattr(self,name) not in (0,1):
                raise ValueError(f"{name} 必须为0或1")
        if self.pre_loss_bend_enabled not in (0,1):
            raise ValueError("pre_loss_bend_enabled must be 0 or 1")
        if self.ring_approach_handoff_enabled not in (0,1):
            raise ValueError("ring_approach_handoff_enabled must be 0 or 1")
        if not 0 < self.ring_approach_main_hold_seconds <= .5:
            raise ValueError("approach main hold must be in (0,0.5]")
        if not 0 < self.ring_approach_recovery_speed_m_s <= self.search_recovery_speed_m_s:
            raise ValueError("approach recovery speed exceeds approach speed")
        if not (0 < self.ring_dash_recovery_speed_m_s <= self.search_recovery_speed_m_s):
            raise ValueError("ring dash recovery speed exceeds approach speed")
        if not (0 < self.ring_dash_recovery_turn_rad_s <= self.max_turn_rad_s):
            raise ValueError("ring dash recovery turn exceeds angular limit")
        if not 0 < self.ring_dash_recovery_turn_seconds <= 2.:
            raise ValueError("ring dash blind recovery duration must be in (0, 2]")
        if not 0 < self.ring_entry_latch_max_distance_m <= self.ring_entry_approach_max_m:
            raise ValueError("entry latch travel must be positive and within approach budget")
        if not 0 < self.ring_entry_preview_heading_gain <= 3.:
            raise ValueError("entry preview heading gain must be in (0, 3]")
        if not .2 <= self.ring_entry_preview_y_ratio <= .7:
            raise ValueError("entry preview target row must be in [0.2, 0.7]")
        if not 0 < self.ring_entry_preview_gain <= 5.:
            raise ValueError("entry preview gain must be in (0, 5]")
        if not 0 < self.ring_entry_evidence_seconds <= .5:
            raise ValueError("entry evidence lifetime must be in (0, 0.5]")
        if not 0 < self.ring_entry_probe_max_turn_deg <= 180:
            raise ValueError("ring_entry_probe_max_turn_deg 必须在(0,180]度")
        if self.roundabout_heading_source not in (0,1,2):
            raise ValueError("roundabout_heading_source必须为0自动/1IMU/2odom")
        for name in ("search_recovery_speed_m_s", "search_degraded_speed_m_s", "roundabout_entry_turn_rad_s", "roundabout_entry_check_seconds", "roundabout_entry_acquire_max_seconds", "roundabout_heading_timeout_seconds", "roundabout_heading_max_rate_rad_s", "roundabout_follow_speed_multiplier", "roundabout_yaw_exit_heading_gain"):
            if getattr(self,name)<=0:
                raise ValueError(f"{name} 必须大于0")
        if self.search_hard_max_seconds<=self.search_max_seconds or self.search_hard_max_distance_m<=self.search_max_distance_m:
            raise ValueError("最终定位保护边界必须大于低速恢复起点")
        if self.roundabout_entry_acquire_max_seconds<=self.roundabout_entry_check_seconds:
            raise ValueError("入环路线获取期限必须大于早期转向检查时间")
        for name in ("roundabout_entry_min_observed_span_ratio", "roundabout_loop_min_coherence"):
            if not 0<getattr(self,name)<=1:
                raise ValueError(f"{name} 必须在(0,1]")
        if not 0<self.roundabout_loop_return_tolerance_deg<90 or not 180<=self.roundabout_loop_min_turn_deg<=360:
            raise ValueError("环行回向容差须在0..90度，最少累计转角在180..360度")
        for name in ("roundabout_entry_acquire_yaw_deg", "roundabout_entry_required_turn_deg", "roundabout_visual_exit_min_turn_deg"):
            if not 0<=getattr(self,name)<=360:
                raise ValueError(f"{name} 必须在0..360度")
        if self.roundabout_loop_min_distance_m<=0 or self.crosswalk_ignore_after_stop_seconds<0:
            raise ValueError("环行最小实测行程必须>0，横道冷却时间必须>=0")
        if not all(math.isfinite(value*self.roundabout_follow_speed_multiplier) for value in (self.fixed_speed_m_s,self.steering_gain,self.steering_kd,self.angular_accel_rad_s2)):
            raise ValueError("环内倍率与速度/增益相乘必须仍为有限数；不是额外限速")
        if not 0<=self.roundabout_yaw_exit_recovery_seconds<=2.:
            raise ValueError("回向后无路线短恢复时间必须在0..2秒；0关闭")
        for name in ("roundabout_entry_stable_seconds", "roundabout_path_max_gap_seconds", "roundabout_route_memory_seconds", "roundabout_gate_track_max_gap_seconds"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} 必须大于0")
        for name in ("roundabout_entry_path_delta", "roundabout_route_max_delta", "roundabout_gate_track_max_x_ratio", "roundabout_exit_corner_min_span_ratio", "roundabout_exit_corner_min_shift_ratio"):
            if not 0 < getattr(self, name) <= 1:
                raise ValueError(f"{name} 必须在(0,1]")
        if not 0 <= self.roundabout_gate_track_min_score <= self.roundabout_gate_weak_score:
            raise ValueError("跨帧入口最低分数必须在0..weak之间")
        if int(self.roundabout_gate_track_frames) != self.roundabout_gate_track_frames or not 2 <= self.roundabout_gate_track_frames <= 20:
            raise ValueError("跨帧入口确认数必须为2..20整数")
        if self.roundabout_entry_stable_seconds >= self.roundabout_route_max_seconds:
            raise ValueError("入环稳定观察时间必须小于入环超时")
        if int(self.corner_exit_confirm_frames) != self.corner_exit_confirm_frames or not 2 <= self.corner_exit_confirm_frames <= 10:
            raise ValueError("corner_exit_confirm_frames must be integer 2..10")
        if not 0 < self.corner_exit_error <= .25 or not 0 < self.ring_candidate_hold_seconds <= 1:
            raise ValueError("invalid corner/candidate limits")
        if not 0 < self.ring_entry_advance_m <= self.ring_entry_approach_max_m <= 1:
            raise ValueError("invalid entry advance/probe limits")
        if self.ring_entry_main_curve_enabled not in (0,1):
            raise ValueError("ring_entry_main_curve_enabled 必须为0或1")
        if not -1 <= self.ring_entry_main_curve_near <= 0 or not -1 <= self.ring_entry_main_curve_mid <= 0:
            raise ValueError("ring_entry_main_curve_near/mid 必须在[-1,0]")
        if not 1 <= int(self.ring_entry_main_curve_frames) <= 20:
            raise ValueError("ring_entry_main_curve_frames 必须在1..20")
        for name in ("ring_entry_main_curve_max_near", "ring_entry_main_curve_max_mid"):
            if not 0 < getattr(self, name) <= 1:
                raise ValueError(f"{name} 必须在(0,1]")
        if not 0 <= self.ring_entry_main_curve_min_near_ratio <= 1:
            raise ValueError("ring_entry_main_curve_min_near_ratio 必须在0..1")
        if not 0 < self.ring_entry_probe_seconds <= self.ring_entry_probe_max_seconds <= 2:
            raise ValueError("entry probe base/max seconds must satisfy 0<base<=max<=2")
        if not 0 < self.roundabout_entry_search_seconds <= 2:
            raise ValueError("roundabout_entry_search_seconds 必须在(0,2]秒")
        if int(self.roundabout_max_failed_entries) != self.roundabout_max_failed_entries:
            raise ValueError("roundabout_max_failed_entries 必须为整数")
        if not 0 <= self.roundabout_max_failed_entries <= 10:
            raise ValueError("roundabout_max_failed_entries 必须在0..10")
        if self.contour_order_enabled not in (0,1):
            raise ValueError("contour_order_enabled must be 0 or 1")
        if self.bounded_recovery_enabled not in (0, 1):
            raise ValueError("bounded_recovery_enabled must be 0 or 1")
        if not self.black_enabled and not self.contour_enabled:
            raise ValueError("黑线与轮廓不能同时关闭；停车请设enabled=0")
        for name in ("fixed_speed_m_s", "max_turn_rad_s", "steering_gain", "steering_kd", "max_error_derivative", "handoff_seconds", "loss_hold_seconds", "road_single_edge_hold_seconds", "search_turn_rad_s", "roundabout_arm_seconds", "roundabout_arm_distance_m", "roundabout_entry_min_seconds", "roundabout_entry_distance_m", "roundabout_entry_min_yaw_rad", "roundabout_follow_min_seconds", "roundabout_exit_distance_m", "roundabout_rearm_seconds", "roundabout_rearm_distance_m", "roundabout_search_turn_rad_s"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} 必须非负")
        for name in ("linear_accel_m_s2", "angular_accel_rad_s2", "corner_angular_accel_rad_s2", "unwind_angular_accel_rad_s2", "search_max_seconds", "search_max_distance_m", "image_timeout_seconds", "display_fps", "roundabout_gate_evidence", "roundabout_follow_max_seconds", "roundabout_route_max_seconds"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} 必须大于0")
        for name in ("target_x_ratio", "black_min_confidence", "roi_top_ratio", "roi_bottom_ratio", "min_road_area_ratio", "seed_bottom_ratio", "seed_half_width_ratio", "min_road_width_ratio", "min_observed_rows_ratio", "road_near_y_ratio", "road_mid_y_ratio", "road_far_y_ratio", "road_max_row_step_ratio", "road_history_weight", "road_max_near_jump_ratio", "error_filter_alpha"):
            if not 0 <= getattr(self, name) <= 1:
                raise ValueError(f"{name} 必须在0..1")
        if not (0 <= self.crop_left_ratio < 1 and 0 <= self.crop_right_ratio < 1 and 0 <= self.crop_top_ratio < 1) or self.crop_left_ratio+self.crop_right_ratio >= .9 or self.crop_top_ratio >= .9:
            raise ValueError("crop must retain at least 10% of width and height")
        if not 0 <= self.roi_top_ratio < self.roi_bottom_ratio <= 1:
            raise ValueError("ROI上下界必须有序且有面积")
        if not self.roi_top_ratio <= self.road_far_y_ratio < self.road_mid_y_ratio < self.road_near_y_ratio <= self.roi_bottom_ratio:
            raise ValueError("道路远/中/近采样行必须有序且位于ROI内")
        if self.error_filter_alpha <= 0:
            raise ValueError("error_filter_alpha必须大于0")
        for name in ("rescue_corner_confidence", "path_jump_error", "roundabout_path_agreement", "blue_weak_min_area_ratio", "blue_context_radius_ratio"):
            if not 0 < getattr(self, name) <= 1:
                raise ValueError(f"{name} 必须在(0,1]")
        if not 0 <= self.roundabout_gate_weak_score <= self.roundabout_gate_strong_score <= 1:
            raise ValueError("环岛证据阈值必须满足0<=weak<=strong<=1")
        if self.roundabout_gate_evidence > 5 or not 0 <= self.roundabout_heading_gain <= 1:
            raise ValueError("环岛证据触发值须<=5，航向预瞄权重须在0..1")
        if self.roundabout_follow_min_seconds >= self.roundabout_follow_max_seconds:
            raise ValueError("环内最短观察时间必须小于故障超时")
        if self.roundabout_entry_min_seconds >= self.roundabout_route_max_seconds:
            raise ValueError("入环最短时间必须小于路线锁定超时")
        for name in ("roundabout_approach_distance_m", "roundabout_follow_min_distance_m", "roundabout_exit_min_yaw_rad", "crosswalk_delay_after_roundabout", "crosswalk_first_min_seconds", "crosswalk_repeat_min_seconds", "crosswalk_approach_distance_m", "crosswalk_stop_seconds", "crosswalk_clear_seconds", "crosswalk_clear_speed_m_s", "crosswalk_heading_gain", "second_crosswalk_finish_distance_m"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} 必须非负")
        if self.roundabout_approach_max_seconds <= 0 or self.crosswalk_task_max_seconds <= 0:
            raise ValueError("接近环岛/横道运动任务的故障时间必须大于0")
        if self.roundabout_entry_near_hold_seconds <= 0:
            raise ValueError("近场入口证据保留时间必须大于0")
        if self.roundabout_first_timeout_seconds <= 0 or self.roundabout_second_timeout_seconds <= 0:
            raise ValueError("两次环岛兜底时间必须大于0；关闭请用roundabout_timeout_enabled=0")
        if self.road_width_probe_seconds<=0 or self.crosswalk_visual_release_seconds<0:
            raise ValueError("路宽采样间隔必须>0，横道视觉兜底时间必须>=0")
        for name,low,high in (("crosswalk_visual_release_frames",2,20),("crosswalk_visual_release_min_stripes",4,12)):
            value=getattr(self,name)
            if int(value)!=value or not low<=value<=high:
                raise ValueError(f"{name} 必须为{low}..{high}整数")
        if int(self.roundabout_entry_confirm_frames) != self.roundabout_entry_confirm_frames or not 1 <= self.roundabout_entry_confirm_frames <= 20:
            raise ValueError("近场入口确认帧数必须为1..20整数")
        for name in ("roundabout_entry_gate_near_ratio", "roundabout_exit_solid_score", "roundabout_exit_left_max_ratio", "crosswalk_min_span_ratio"):
            if not 0 < getattr(self, name) <= 1:
                raise ValueError(f"{name} 必须在(0,1]")
        if not 0 <= self.crosswalk_roi_top_ratio < self.crosswalk_roi_bottom_ratio <= 1:
            raise ValueError("横道ROI必须有序且有面积")
        if self.crosswalk_preview_enabled not in (0, 1):
            raise ValueError("crosswalk_preview_enabled must be 0 or 1")
        if not 0 < self.crosswalk_preview_speed_m_s <= 1.:
            raise ValueError("crosswalk preview speed must be in (0,1]; the applied cap never exceeds cruise")
        if not (int(self.crosswalk_preview_confirm_frames)==self.crosswalk_preview_confirm_frames
                and 2 <= self.crosswalk_preview_confirm_frames <= 10):
            raise ValueError("crosswalk preview needs 2..10 frames")
        if not 0 <= self.crosswalk_preview_roi_top_ratio < self.crosswalk_preview_roi_bottom_ratio <= 1:
            raise ValueError("invalid crosswalk preview ROI")
        if not 0 < self.crosswalk_preview_hold_seconds <= 1.:
            raise ValueError("crosswalk preview hold must be in (0,1]")
        if self.crosswalk_independent_stop_enabled not in (0, 1):
            raise ValueError("crosswalk_independent_stop_enabled must be 0 or 1")
        if self.crosswalk_independent_stop_enabled and (
                self.crosswalk_min_stripes < 5 or self.crosswalk_confirm_frames < 3
                or self.crosswalk_stop_seconds <= 0):
            raise ValueError("independent zebra parking needs >=5 bars, >=3 frames and positive stop time")
        if self.crosswalk_stop_seconds > 15 or self.crosswalk_clear_seconds > 6:
            raise ValueError("横道停车应在0..15秒，清线在0..6秒")
        for name, lo, hi in (("crosswalk_confirm_frames",1,20),("crosswalk_min_stripes",2,12),("crosswalk_good_rows",1,40)):
            value=getattr(self,name)
            if int(value) != value or not lo <= value <= hi:
                raise ValueError(f"{name} 必须是{lo}..{hi}整数")
        if not 0 <= self.corner_start_error < self.corner_full_error <= 1:
            raise ValueError("急弯起始/满转向误差必须满足0<=start<full<=1")
        if not 0 <= self.corner_min_confidence < self.corner_full_confidence <= 1:
            raise ValueError("急弯置信度门控必须满足0<=min<full<=1")
        if self.contour_corner_enabled not in (0,1):
            raise ValueError("contour_corner_enabled 必须为0或1")
        if self.contour_takeover_enabled not in (0,1):
            raise ValueError("contour_takeover_enabled 必须为0或1")
        if not 0 < self.contour_takeover_max_seconds <= 2:
            raise ValueError("contour_takeover_max_seconds 必须在(0,2]秒")
        if not 0 < self.contour_takeover_max_gap_seconds <= 1:
            raise ValueError("contour_takeover_max_gap_seconds 必须在(0,1]秒")
        if not 0 < self.contour_takeover_agree_delta <= 1:
            raise ValueError("contour_takeover_agree_delta 必须在(0,1]")
        if not 0 < self.contour_update_seconds <= 1:
            raise ValueError("contour_update_seconds 必须在(0,1]秒")
        if not 0 <= self.road_low_confidence_cap <= 1:
            raise ValueError("road_low_confidence_cap 必须在0..1")
        if not 0 < self.search_edge_cap_error <= 1:
            raise ValueError("search_edge_cap_error 必须在(0,1]")
        if not 0 < self.search_edge_cap_prev_ratio <= 1:
            raise ValueError("search_edge_cap_prev_ratio 必须在(0,1]")
        if not 0 <= self.reversal_speed_m_s <= 1:
            raise ValueError("reversal_speed_m_s 必须在0..1")
        if not 0 <= self.reversal_angular_ratio <= 1:
            raise ValueError("reversal_angular_ratio 必须在0..1")
        if not 0 < self.contour_corner_min_ring_seconds <= 5:
            raise ValueError("contour_corner_min_ring_seconds 必须在(0,5]秒")
        if not 0 <= self.contour_corner_gray_v_min <= 255:
            raise ValueError("contour_corner_gray_v_min 必须在0..255")
        if not 0 < self.contour_corner_min_area_ratio <= 1:
            raise ValueError("contour_corner_min_area_ratio 必须在(0,1]")
        if not 20 < self.contour_corner_min_angle_deg <= 150:
            raise ValueError("contour_corner_min_angle_deg 必须在(20,150]")
        for name in ("contour_corner_entry_pull","contour_corner_exit_pull"):
            if not 0 < getattr(self,name) <= 1:
                raise ValueError(f"{name} 必须在(0,1]")
        for name in ("contour_corner_entry_seconds","contour_corner_exit_seconds"):
            if not 0 < getattr(self,name) <= 3:
                raise ValueError(f"{name} 必须在(0,3]秒")
        if not self.contour_corner_cooldown_seconds >= 0:
            raise ValueError("contour_corner_cooldown_seconds 必须>=0")
        if not self.error_filter_alpha < self.corner_filter_alpha_ceiling <= 1:
            raise ValueError("corner_filter_alpha_ceiling 必须大于 error_filter_alpha 且不超过1")
        if not 0 <= self.road_near_gap_ratio <= self.road_near_y_ratio-self.road_mid_y_ratio:
            raise ValueError("道路近端缺口必须在0..(近端行-中端行)")
        if self.search_default_direction not in (-1, 1):
            raise ValueError("search_default_direction必须为-1右或1左")
        if int(self.reacquire_confirm_frames) != self.reacquire_confirm_frames or not 1 <= self.reacquire_confirm_frames <= 20:
            raise ValueError("reacquire_confirm_frames必须为1..20整数")
        if self.min_observed_rows_ratio <= 0 or self.min_road_width_ratio <= 0 or self.road_max_row_step_ratio <= 0:
            raise ValueError("有效边界行比例和最小路宽必须大于0")
        for name, lo, hi in (("blue_h_min", 0, 179), ("blue_h_max", 0, 179), ("blue_s_min", 0, 255), ("blue_v_min", 0, 255), ("blue_weak_s_min", 0, 255), ("blue_weak_br_delta", 0, 255), ("road_blue_contrast_gray", 0, 255), ("path_jump_confirm_frames", 1, 20), ("roundabout_path_confirm_frames", 1, 20), ("white_s_max", 0, 255), ("white_v_min", 0, 255), ("black_return_frames", 1, 20), ("close_kernel_px", 1, 9), ("max_repair_gap_rows", 0, 40), ("black_gap_fill_px", 0, 40)):
            value = getattr(self, name)
            if int(value) != value or not lo <= value <= hi:
                raise ValueError(f"{name} 必须是{lo}..{hi}整数")
        if self.close_kernel_px % 2 != 1 or self.blue_h_min > self.blue_h_max:
            raise ValueError("闭运算核必须是奇数，蓝色H上下界必须有序")
        for name, lo, hi in (("posture_height_m", .14, .36), ("posture_roll_deg", -15, 15), ("posture_pitch_deg", -35, 35), ("posture_slide_m", -.08, .08)):
            if not lo <= getattr(self, name) <= hi:
                raise ValueError(f"{name} 超出底盘接口范围{lo}..{hi}")
        return self


class PatrolFileWatcher:
    """Read a complete file snapshot, including atomic replace saves."""
    def __init__(self, path: Path):
        self.path = Path(path)
        self.signature = None

    def poll(self):
        try:
            data = self.path.read_bytes()
        except OSError as error:
            signature = ("missing", str(error))
            if signature == self.signature:
                return None, ""
            self.signature = signature
            return None, f"参数文件不可读，保留上一套：{error}"
        signature = hashlib.sha256(data).hexdigest()
        if signature == self.signature:
            return None, ""
        self.signature = signature
        try:
            document = yaml.safe_load(data.decode("utf-8-sig"))
            values = document["patrol_test"]
            if not isinstance(values, dict):
                raise ValueError("patrol_test 必须为参数表")
            names = {field.name for field in fields(PatrolTuning)}
            if set(values) != names:
                raise ValueError(f"参数名/完整性错误，缺少{sorted(names-set(values))}，未知{sorted(set(values)-names)}")
            tuning = PatrolTuning(**values).validate()
        except (ValueError, TypeError, KeyError, yaml.YAMLError) as error:
            return None, f"参数保存未生效，整套保留上一值：{error}"
        return tuning, "已完整加载 patrol_test.yaml"


@dataclass
class PathEstimate:
    valid: bool
    error: float = 0.0  # NORMALIZED lateral error: +right; NOT radians
    confidence: float = 0.0
    points: Optional[np.ndarray] = None
    mask: Optional[np.ndarray] = None
    reason: str = ""
    near_error: float = 0.0
    mid_error: float = 0.0
    far_error: float = 0.0
    rescue: bool = False
    source: str = ""
    handoff: bool = False
    widths: Optional[np.ndarray] = None  # [visible dual-edge width, full-frame y]
    dual_fraction: float = 0.0
    single_edge: bool = False
    near_gap_ratio: float = 0.0
    branch_rows: int = 0
    route_locked: bool = False
    route_observed: bool = False  # near+mid geometry actually observed, not a lock flag
    exit_boundary: Optional[np.ndarray] = None  # validated virtual RIGHT boundary


class GateChainTracker:
    """Associate the SAME longitudinal chain across fresh frames, SEEK only.

    Raw detector score is never rewritten. A lower-score chain must independently
    satisfy span/spacing/shape and temporal association; no blue visibility gate.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = self.at = self.since = None
        self.frames = 0
        self.reason = "no_chain"

    def update(self, components, score, width, height, now, tuning):
        if not tuning.roundabout_gate_tracking_enabled or score < tuning.roundabout_gate_track_min_score or len(components) < 5:
            self.reset()
            return False
        values = np.asarray(components, dtype=float)
        xs, ys = values[:, 0]/width, values[:, 1]/height
        order = np.argsort(ys)
        xs, ys = xs[order], ys[order]
        gaps = np.diff(ys)
        span = float(np.ptp(ys))
        if span < .22 or np.min(gaps) < .018 or np.max(gaps) > .19 or np.std(gaps)/max(np.mean(gaps), 1e-6) > 1.05:
            self.reset()
            self.reason = "chain_spacing_or_span"
            return False
        coeff = np.polyfit(ys, xs, 1)
        if np.sqrt(np.mean((xs-np.polyval(coeff, ys))**2)) > .06:
            self.reset()
            self.reason = "chain_shape"
            return False
        anchor = (float(np.polyval(coeff, .60)), float(np.max(ys)), len(xs))
        related = (self.anchor is not None and self.at is not None and 0 < now-self.at <= tuning.roundabout_gate_track_max_gap_seconds
                   and abs(anchor[0]-self.anchor[0]) <= tuning.roundabout_gate_track_max_x_ratio
                   and abs(anchor[1]-self.anchor[1]) <= .15 and abs(anchor[2]-self.anchor[2]) <= 2)
        if not related:
            self.frames, self.since = 0, now
        self.frames += 1
        self.anchor, self.at = anchor, now
        ready = self.frames >= tuning.roundabout_gate_track_frames and now-self.since >= .08
        self.reason = "tracked_chain" if ready else "tracking_chain"
        return ready


class PartialGateTracker:
    """Entry-only close/partial dashed chain; never three arbitrary black blobs.

    Components still come from the baseline neutral/bright-surround filter.
    Search a small, bounded family of longitudinal chains, then associate the
    same chain over fresh frames. A zebra's horizontal row cannot pass.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor=self.at=self.since=None
        self.frames=0
        self.chain=[]
        self.reason="partial_no_chain"

    def update(self,components,width,height,now,tuning):
        if not tuning.roundabout_partial_gate_enabled:
            self.reset()
            return False
        if self.at is not None and now<=self.at:
            return False
        items=sorted(components,key=lambda c:c[4],reverse=True)[:24]
        items=sorted(items,key=lambda c:c[1])
        chains=[[c] for c in items]
        best=[]
        for i,c in enumerate(items):
            for j,p in enumerate(items[:i]):
                dy=(c[1]-p[1])/height
                if .025<=dy<=.22 and abs(c[0]-p[0])/width<=.075+.35*dy:
                    proposal=chains[j]+[c]
                    if len(proposal)>len(chains[i]):
                        chains[i]=proposal
            chain=chains[i]
            if len(chain)<tuning.roundabout_partial_gate_min_blocks:
                continue
            a=np.asarray(chain,float)
            xs,ys=a[:,0]/width,a[:,1]/height
            gaps=np.diff(ys)
            coeff=np.polyfit(ys,xs,1)
            rmse=float(np.sqrt(np.mean((xs-np.polyval(coeff,ys))**2)))
            if (np.ptp(ys)<tuning.roundabout_partial_gate_min_span_ratio
                    or np.count_nonzero(xs<tuning.roundabout_partial_gate_left_ratio)<tuning.roundabout_partial_gate_min_left_blocks
                    or ys[-1]<.45 or np.std(gaps)/max(np.mean(gaps),1e-6)>.90
                    or rmse>.035 or xs[0]>xs[-1]+.04
                    or np.max(a[:,2])/max(np.min(a[:,2]),1)>3.5
                    or np.max(a[:,3])/max(np.min(a[:,3]),1)>3.5):
                continue
            if len(chain)>len(best):
                best=chain
        if not best:
            self.reset()
            return False
        xs=np.array([c[0] for c in best])/width
        ys=np.array([c[1] for c in best])/height
        anchor=(float(np.polyval(np.polyfit(ys,xs,1),.60)),float(ys[-1]))
        related=(self.anchor is not None and 0<now-self.at<=tuning.roundabout_gate_track_max_gap_seconds
                 and abs(anchor[0]-self.anchor[0])<=tuning.roundabout_gate_track_max_x_ratio
                 and abs(anchor[1]-self.anchor[1])<=.15)
        if not related:
            self.frames,self.since=0,now
        self.frames+=1
        self.anchor,self.at,self.chain=anchor,now,best
        ready=self.frames>=tuning.roundabout_partial_gate_frames and now-self.since>=tuning.roundabout_partial_gate_min_seconds
        self.reason="partial_tracked" if ready else "partial_confirming"
        return ready


class EntryApproachProof:
    """A moving SAME left branch, not a distant/parallel exit dashed chain.

    This is a conservative geometric cue, not a physical entrance classifier.
    Coordinates are component CENTERS from the original detector.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor=self.at=self.since=self.first_near=None
        self.frames=0
        self.advance=self.left_gap=self.divergence=0.
        self.reason="entry_no_chain"

    def update(self,chain,reference,width,height,now,tuning,moving=True):
        if self.at is not None and now==self.at:
            return False  # duplicate image never adds a frame or renews proof
        if not moving:
            self.reset();self.reason="entry_not_moving";return False
        if len(chain)<3 or reference is None or len(reference)<2:
            # A brief real-observation dropout neither proves entry nor
            # destroys an otherwise associated chain. It never renews age.
            if self.at is None or now-self.at>tuning.roundabout_approach_gap_seconds or now<self.at:
                self.reset()
            self.reason="entry_missing_chain" if len(chain)<3 else "entry_missing_independent_reference"
            return False
        a=np.asarray(chain,float)
        order=np.argsort(a[:,1]); a=a[order]
        ref=np.asarray(reference,float);ref=ref[np.argsort(ref[:,1])]
        xs,ys=a[:,0]/width,a[:,1]/height
        if np.ptp(ys)<tuning.roundabout_partial_gate_min_span_ratio:
            self.reset();self.reason="entry_chain_span";return False
        # Never extrapolate a remembered route into unseen far-field geometry.
        inside=(a[:,1]>=ref[0,1])&(a[:,1]<=ref[-1,1])
        if np.count_nonzero(inside)<2:
            self.reset();self.reason="entry_reference_span";return False
        offsets=(np.interp(a[inside,1],ref[:,1],ref[:,0])-a[inside,0])/width
        self.left_gap=float(np.median(offsets))
        self.divergence=float(offsets[0]-offsets[-1])
        if (self.left_gap<tuning.roundabout_entry_left_gap_ratio
                or self.divergence<tuning.roundabout_entry_branch_divergence_ratio):
            self.reset();self.reason="entry_not_left_opening_branch";return False
        anchor=(float(np.polyval(np.polyfit(ys,xs,1),.60)),float(np.max(ys+a[:,3]/height*.5)))
        related=(self.anchor is not None and 0<now-self.at<=tuning.roundabout_approach_gap_seconds
                 and abs(anchor[0]-self.anchor[0])<=tuning.roundabout_gate_track_max_x_ratio
                 and -.12<=anchor[1]-self.anchor[1]<=.15)
        if not related:
            self.frames=0;self.since=now;self.first_near=anchor[1]
        self.frames+=1
        self.advance=max(0.,anchor[1]-self.first_near)
        self.anchor,self.at=anchor,now
        ready=(now-self.since>=tuning.roundabout_entry_observe_seconds
               and self.frames>=tuning.roundabout_entry_confirm_frames
               and self.advance>=tuning.roundabout_entry_near_advance_ratio
               and anchor[1]>=tuning.roundabout_entry_gate_near_ratio)
        self.reason="entry_left_branch_ready" if ready else "entry_wait_approaching_branch"
        return ready


class ApproachRouteMemory:
    """Bounded independent main-route reference and candidate-only ownership.

    A dashed chain cannot refresh the road against which it is evaluated.
    No fabricated path is returned on missing observations.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.path=None
        self.at=None
        self.reason="approach_no_reference"

    def reference(self,now,tuning):
        if self.at is None or not 0<=now-self.at<=tuning.roundabout_approach_memory_seconds:
            self.reset()
            return None
        return self.path

    @staticmethod
    def independent(path,chain,width):
        if not chain:
            return True
        pts=path.points[np.argsort(path.points[:,1])]
        overlapping=[c for c in chain if pts[0,1]<=c[1]<=pts[-1,1]]
        if len(overlapping)<2:
            return False
        delta=[abs(np.interp(c[1],pts[:,1],pts[:,0])-c[0])/width for c in overlapping]
        return float(np.median(delta))>.025

    def remember(self,path,chain,width,now,tuning):
        if (not path.valid or not path.route_observed or path.rescue or path.handoff
                or path.points is None or len(path.points)<2
                or not self.independent(path,chain,width)):
            return False
        previous=self.reference(now,tuning)
        if previous is not None and max(abs(path.near_error-previous.near_error),abs(path.mid_error-previous.mid_error))>tuning.roundabout_approach_route_delta:
            return False
        self.path=replace(path,points=path.points.copy(),mask=None)
        self.at=now
        self.reason="approach_independent_reference"
        return True

    def select(self,black,road,now,tuning):
        ref=self.reference(now,tuning)
        if ref is None:
            return None
        candidates=[p for p in (black,road) if p.valid and p.route_observed and not p.rescue and p.points is not None
                    and max(abs(p.near_error-ref.near_error),abs(p.mid_error-ref.mid_error))<=tuning.roundabout_approach_route_delta]
        if not candidates:
            self.reason="approach_missing_current_route"
            if now-self.at<=tuning.roundabout_approach_gap_seconds:
                # Let the unchanged V11 short-loss recovery bridge this gap,
                # not a just-appeared opposite branch. No fabricated pixels.
                return PathEstimate(False,reason="approach_route_gap")
            return None  # bounded wait only; never lock out ordinary rescue
        chosen=min(candidates,key=lambda p:max(abs(p.near_error-ref.near_error),abs(p.mid_error-ref.mid_error)))
        self.reason="approach_same_route"
        return replace(chosen)  # caller retains original normal estimates


class ExitRouteCommit:
    """Prefer the confirmed EXIT road, not five seconds of blind straight yaw.

    Does not mint a path, renew its deadline or require positive steering.
    Black fallback must agree with the same route; ordinary bends remain valid.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.path=None
        self.started_at=None
        self.last_at=None
        self.observed_at=None
        self.distance=0.
        self.straight_frames=0
        self.reason="inactive"

    def begin(self,path,now,tuning):
        self.reset()
        if not tuning.roundabout_exit_commit_enabled or not path.valid or not path.route_observed or path.rescue:
            self.reason="no_confirmed_exit_geometry"
            return False
        self.started_at=self.last_at=now
        self.observed_at=now
        self.path=replace(path,mask=None,exit_boundary=None)
        self.reason="exit_contour_priority"
        return True

    def active(self,now,tuning):
        return (bool(tuning.roundabout_exit_commit_enabled) and self.started_at is not None
                and 0<=now-self.started_at<tuning.roundabout_exit_commit_seconds
                and self.distance<tuning.roundabout_exit_commit_distance_m)

    def select(self,black,road,now,command_speed,tuning):
        if not self.active(now,tuning):
            self.reason="expired" if self.started_at is not None else "inactive"
            return None
        if self.last_at is not None:
            self.distance+=abs(command_speed)*min(.1,max(0.,now-self.last_at))
        self.last_at=now
        if not self.active(now,tuning):
            self.reason="distance_expired"
            return None
        def agrees(p):
            if not p.valid or self.path is None:
                return False
            weak=p.rescue or not p.route_observed
            if weak and (self.observed_at is None or now-self.observed_at>tuning.roundabout_exit_recovery_seconds
                         or p.points is None or len(p.points)<1):
                return False
            # A single near band has no independently observed middle row.
            delta=abs(p.near_error-self.path.near_error)
            if not p.rescue:
                delta=max(delta,abs(p.mid_error-self.path.mid_error))
            return delta<=tuning.roundabout_exit_commit_max_delta
        # An unbranched observed contour is preferred, not the largest region.
        if agrees(road):
            candidate=replace(road,source="road")
            self.reason="exit_contour_priority"
        elif black_usable(black,tuning) and agrees(black):
            candidate=replace(black,source="black")
            self.reason="exit_same_route_black_fallback"
        else:
            self.straight_frames=0
            if self.observed_at is not None and now-self.observed_at>tuning.roundabout_exit_recovery_seconds:
                self.reset()
                self.reason="exit_unobservable_release"
                return None
            self.reason="exit_route_missing"
            return PathEstimate(False,reason=self.reason)
        straight=(candidate.branch_rows==0 and abs(candidate.near_error)<.18
                  and abs(candidate.mid_error-candidate.near_error)<.18)
        self.straight_frames=self.straight_frames+1 if straight else 0
        if self.straight_frames>=tuning.roundabout_exit_commit_straight_frames:
            self.reason+="_straight"
        # Only stable observations move the anchor; a pending branch cannot
        # repeatedly inch the route identity back onto the roundabout.
        if candidate.branch_rows==0 and candidate.route_observed and not candidate.rescue:
            self.path=replace(candidate,mask=None,exit_boundary=None)
            self.observed_at=now
        return candidate


class RingRouteMemory:
    """Preserve route ownership across ENTRY/FOLLOW and temporary path loss.

    This stores geometry, not a forced yaw sign. A continuous right correction
    remains valid. Expired memory does not authorize any arbitrary outside line.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.path = self.at = None

    def agrees(self, path, now, tuning):
        if self.path is None or self.at is None or now-self.at > tuning.roundabout_route_memory_seconds:
            return None
        return max(abs(path.near_error-self.path.near_error), abs(path.mid_error-self.path.mid_error)) <= tuning.roundabout_route_max_delta

    def remember(self, path, now):
        if path.valid and path.route_locked and path.route_observed and not path.handoff:
            self.path = replace(path, points=None if path.points is None else path.points.copy(), mask=None, exit_boundary=None)
            self.at = now


def observed_route(path, width, height, tuning):
    """Multi-row near geometry; do not require the exact 60% row to be visible.

    At a tight entry the far half may leave frame while 3 real near bands still
    show the bend. Their actual vertical span matters; one rescue band cannot
    acquire ownership. Width-based single-edge estimates are separately gated.
    """
    if not path.valid or path.rescue or path.points is None or path.near_gap_ratio > .02:
        return False
    points = np.asarray(path.points).reshape(-1, 2)
    points = points[np.isfinite(points).all(axis=1)]
    return bool(len(points) >= 2 and np.ptp(points[:,1]) >= tuning.roundabout_entry_min_observed_span_ratio*height
                and np.max(points[:, 1]) >= (tuning.road_near_y_ratio-.08)*height)


class MeasuredRingTurn:
    """Unwrap fresh MEASURED yaw, never integrate commanded angular velocity.

    Source changes/gaps/jumps invalidate loop proof for this attempt. A return
    to the original heading without net rotation is not a completed circle.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.source="none"
        self.angle=self.absolute=self.travel=0.
        self.observed_seconds=0.
        self.last_yaw=self.stamp=None
        self.reliable=True
        self.reason="waiting_measured_yaw"

    @property
    def available(self):
        return self.stamp is not None and self.reliable

    def fresh(self,now,tuning):
        return self.available and 0<=now-self.stamp<=tuning.roundabout_heading_timeout_seconds

    def update(self,sample,now,moving,measured_travel,tuning):
        if not tuning.roundabout_heading_enabled:
            return
        if moving:
            self.travel+=max(0.,measured_travel)
        if sample is None or not moving:
            if self.stamp is not None and now-self.stamp>tuning.roundabout_heading_timeout_seconds:
                self.reliable=False
                self.reason="heading_gap"
            return
        source,yaw,stamp=sample
        if source not in ("imu","odom") or not all(math.isfinite(x) for x in (yaw,stamp)) or not 0<=now-stamp<=tuning.roundabout_heading_timeout_seconds:
            return
        if self.stamp is None:
            self.source,self.last_yaw,self.stamp=source,yaw,stamp
            self.reason="measured_turn"
            return
        if stamp<=self.stamp:
            return
        dt=stamp-self.stamp
        delta=(yaw-self.last_yaw+math.pi)%(2*math.pi)-math.pi
        if source!=self.source or dt>tuning.roundabout_heading_timeout_seconds or abs(delta)>tuning.roundabout_heading_max_rate_rad_s*dt+.05:
            self.reliable=False
            self.reason="heading_source_gap_or_jump"
        elif self.reliable:
            self.angle+=delta
            self.absolute+=abs(delta)
            self.observed_seconds+=dt
        self.source,self.last_yaw,self.stamp=source,yaw,stamp

    def loop_ready(self,now,tuning):
        if not self.fresh(now,tuning):
            return False
        tolerance=math.radians(tuning.roundabout_loop_return_tolerance_deg)
        returned=abs((self.angle+math.pi)%(2*math.pi)-math.pi)<=tolerance
        return (self.angle>=math.radians(tuning.roundabout_loop_min_turn_deg)
                and self.angle<=2*math.pi+tolerance and returned
                and self.travel>=tuning.roundabout_loop_min_distance_m
                and self.angle/max(self.absolute,1e-6)>=tuning.roundabout_loop_min_coherence)


def path_errors(points, width, height, tuning):
    """Near-dominant normalized road geometry; never average away near lines.

    Black uses the BASELINE extractor's own error, including its curve and
    single-band semantics. Road errors use the same units, not an angle.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 1:
        return None
    points = points[np.argsort(points[:, 1])]
    ys, unique = np.unique(points[:, 1], return_index=True)
    xs = points[unique, 0]
    # np.interp clamps to nearest observation; no polynomial extrapolation.
    near, mid, far = [float(np.clip((np.interp(r*height, ys, xs)-width*tuning.target_x_ratio)/(width*.5), -1., 1.))
                      for r in (tuning.road_near_y_ratio, tuning.road_mid_y_ratio, tuning.road_far_y_ratio)]
    shape = max(abs(mid-near), .8*abs(far-mid), .65*abs(far-near))
    if near*mid < -.015:
        error = .98*near+.02*mid
    elif shape >= .12:
        error = .96*near+.04*mid+.02*(mid-near)
    elif abs(near) >= .52:
        error = .90*near+.10*mid
    else:
        error = .78*near+.22*mid+.06*(mid-near)
    return float(np.clip(error, -1., 1.)), near, mid, far


def center_error(points, width, height, tuning):
    errors = path_errors(points, width, height, tuning)
    return None if errors is None else errors[0]


def black_usable(path, tuning):
    return bool(tuning.black_enabled and path.valid and
                (path.rescue or path.confidence >= tuning.black_min_confidence))


def _repair_short_gaps(values, max_gap):
    result = values.copy()
    valid = np.flatnonzero(np.isfinite(values))
    for start, end in zip(valid[:-1], valid[1:]):
        gap = end - start - 1
        if 0 < gap <= max_gap:
            result[start:end + 1] = np.linspace(values[start], values[end], end-start+1)
    return result


def crop_patrol_frame(frame, tuning):
    """Crop source pixels once; all following coordinates belong to this view."""
    h,w=frame.shape[:2]
    left=int(w*tuning.crop_left_ratio)
    right=w-int(w*tuning.crop_right_ratio)
    top=int(h*tuning.crop_top_ratio)
    if right-left<2 or h-top<2:
        raise ValueError("crop leaves no usable image")
    return frame[top:h,left:right]


def road_masks(hsv, tuning):
    """Strong blue plus sufficiently large/connected low-saturation blue.

    Weak blue still needs blue hue and B-R chroma, not brightness alone.
    Warm white and neutral glare are not globally relabelled blue.
    """
    blue = cv2.inRange(hsv, (int(tuning.blue_h_min), int(tuning.blue_s_min), int(tuning.blue_v_min)), (int(tuning.blue_h_max), 255, 255))
    weak = cv2.inRange(hsv, (int(tuning.blue_h_min), int(tuning.blue_weak_s_min), int(tuning.blue_v_min)), (int(tuning.blue_h_max), 255, 255))
    bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR).astype(np.int16)
    weak[(bgr[:, :, 0]-bgr[:, :, 2] < tuning.blue_weak_br_delta) |
         (bgr[:, :, 0] < bgr[:, :, 1]-8)] = 0
    count, labels, stats, _ = cv2.connectedComponentsWithStats(weak)
    if count > 1:
        keep = stats[:, cv2.CC_STAT_AREA] >= tuning.blue_weak_min_area_ratio*hsv.shape[0]*hsv.shape[1]
        keep[np.unique(labels[blue > 0])] = True
        keep[0] = False
        blue[keep[labels]] = 255
    white = cv2.inRange(hsv, (0, 0, int(tuning.white_v_min)), (179, int(tuning.white_s_max), 255))
    # Neutral glare INSIDE blue may have H=0/S=0, so hue alone cannot fix it.
    # Compare to nearby observed blue, not an absolute scene brightness.
    # Ambiguous low-contrast pixels are forbidden/unknown, never filled back.
    if tuning.road_blue_contrast_gray:
        radius = max(1, int(hsv.shape[1]*tuning.blue_context_radius_ratio))
        kernel = (2*radius+1, 2*radius+1)
        known = (blue > 0).astype(np.float32)
        coverage = cv2.boxFilter(known, -1, kernel)
        gray = (.114*bgr[:, :, 0]+.587*bgr[:, :, 1]+.299*bgr[:, :, 2]).astype(np.float32)
        brightness = cv2.boxFilter(known*gray, -1, kernel)/np.maximum(coverage, 1e-6)
        ambiguous = (white > 0) & (coverage >= .20) & (gray < brightness+tuning.road_blue_contrast_gray)
        blue[ambiguous] = 255
    return blue, white


def exit_corner_guide(road, blue, starts, ends, offsets, seed, full_height, tuning):
    """Virtual right edge: observed inner-right corner -> upper-left edge.

    EXIT caller only. The corner is the last left-channel right edge at an
    observed split, NOT an arbitrary image corner. Both the connector and every
    returned center sample must stay on connected observed white road. No
    inpainted blue, no global leftmost point from an unrelated contour.
    """
    height, width = road.shape
    empty = np.full(height, np.nan)
    near_x = int(np.clip(round(seed*width), 0, width-1))
    bottom = height-1
    if not road[bottom, near_x]:
        return empty, None
    min_width = tuning.min_road_width_ratio*width

    def runs(y):
        return [(int(starts[i]), int(ends[i])-1) for i in range(offsets[y], offsets[y+1])
                if ends[i]-starts[i]-1 >= min_width]

    for cy in range(height-2, 0, -1):
        channels = runs(cy)
        if len(channels) < 2:
            continue
        left, right = min(channels)
        # A real corner: the narrow left channel opens into a wider connected
        # near region on the next rows. Reject detached left patches/straight
        # parallel lanes without any observed opening.
        opening = next((r for r in runs(cy+1) if r[0] <= left+2 and r[1] >= right+tuning.roundabout_exit_corner_min_shift_ratio*width), None)
        if opening is None or left <= 0:
            continue
        cx = right-1
        far_left, far_right, far_y = left, right, cy
        for y in range(cy-1, -1, -1):
            connected = [r for r in runs(y) if r[0] <= far_right and r[1] >= far_left and r[1] <= cx+.08*width and r[0] > 0]
            if not connected:
                break
            far_left, far_right = min(connected)
            far_y = y
        tx = far_left+1
        if cy-far_y < tuning.roundabout_exit_corner_min_span_ratio*full_height or cx-tx < tuning.roundabout_exit_corner_min_shift_ratio*width:
            continue
        ys = np.arange(far_y, cy+1)
        virtual_right = np.interp(ys, [far_y, cy], [tx, cx])
        pixels = np.clip(np.rint(virtual_right).astype(int), 0, width-1)
        if np.any(road[ys, pixels] == 0) or np.any(blue[ys, pixels] > 0):
            continue
        guide = empty.copy()
        boundary = []
        for y, x in zip(ys, virtual_right):
            local = [r for r in runs(y) if r[0] <= x <= r[1]]
            if not local:
                continue
            l, _ = min(local)
            if x-l >= min_width:
                guide[y] = (l+x)/2
                boundary.append((float(x), float(y)))
        # Preview the selected exit from the current near anchor so the
        # controller does not wait for the blue tip to reach its near row.
        near_ys = np.arange(cy, bottom+1)
        near_xs = np.interp(near_ys, [cy, bottom], [(left+cx)/2, near_x])
        near_pixels = np.clip(np.rint(near_xs).astype(int), 0, width-1)
        if len(boundary) < 3 or np.any(road[near_ys, near_pixels] == 0) or np.any(blue[near_ys, near_pixels] > 0):
            continue
        guide[near_ys] = near_xs
        return guide, np.asarray(boundary)
    return empty, None


def contour_order_reference(mask, blue, full_h, y0, tuning):
    """Ordered boundary arcs from a bottom-connected, hole-free component.

    Document adaptation: pair rows, interpolate only short bounded gaps,
    never replace missing sides by the image border. Invalid topology falls
    back to the pre-existing row tracer.
    """
    h,w=mask.shape
    runs=np.flatnonzero(np.diff(np.pad((mask[-1]>0).astype(np.int8),(1,1))))
    if len(runs)!=2 or runs[1]-runs[0]<tuning.min_road_width_ratio*w:
        return None
    contours,hierarchy=cv2.findContours(mask,cv2.RETR_CCOMP,cv2.CHAIN_APPROX_NONE)
    if hierarchy is None:return None
    candidates=[i for i,c in enumerate(contours) if hierarchy[0,i,3]==-1 and np.any(c[:,0,1]==h-1)]
    if len(candidates)!=1 or hierarchy[0,candidates[0],2]!=-1:return None
    pts=contours[candidates[0]][:,0,:];n=len(pts)
    bottom=np.flatnonzero(pts[:,1]==h-1);top=np.flatnonzero(pts[:,1]==pts[:,1].min())
    if not len(bottom) or not len(top):return None
    il=int(bottom[np.argmin(pts[bottom,0])]);ir=int(bottom[np.argmax(pts[bottom,0])])
    fl=int(top[np.argmin(pts[top,0])]);fr=int(top[np.argmax(pts[top,0])])
    def arc(a,b,avoid):
        forward=np.arange(a,a+(b-a)%n+1)%n
        backward=np.arange(a,a-(a-b)%n-1,-1)%n
        choices=[v for v in (forward,backward) if avoid not in v[1:-1]]
        return pts[min(choices,key=len)] if choices else None
    left,right=arc(il,fl,ir),arc(ir,fr,il)
    if left is None or right is None:return None
    l=np.full(h,np.nan);rr=np.full(h,np.nan)
    for x,y in left:l[y]=max(l[y],float(x)) if np.isfinite(l[y]) else x
    for x,y in right:rr[y]=min(rr[y],float(x)) if np.isfinite(rr[y]) else x
    observed=np.isfinite(l)&np.isfinite(rr)
    l=_repair_short_gaps(l,tuning.max_repair_gap_rows);rr=_repair_short_gaps(rr,tuning.max_repair_gap_rows)
    ys=np.arange(h)
    valid=np.isfinite(l)&np.isfinite(rr)&(l>0)&(rr<w-1)&(rr-l>=tuning.min_road_width_ratio*w)
    valid[:int(pts[top,1].max())+1]=False
    yi=np.flatnonzero(valid)
    if len(yi)<max(3,int(h*tuning.min_observed_rows_ratio)):return None
    xs=(l[yi]+rr[yi])/2
    # Check whole row segment, not only center, to preserve forbidden blue holes.
    safe=np.array([np.all(mask[y,int(l[y]):int(rr[y])+1]>0) and not np.any(blue[y,int(l[y]):int(rr[y])+1]>0) for y in yi])
    yi,xs=yi[safe],xs[safe]
    if len(yi)<max(3,int(h*tuning.min_observed_rows_ratio)):return None
    if np.max(np.diff(yi),initial=0)>tuning.max_repair_gap_rows+1:return None
    points=np.column_stack((xs,yi+y0));near_gap=max(0.,tuning.road_near_y_ratio-float(points[-1,1])/full_h)
    if near_gap>.02:return None
    # Multi-row local aggregation reduces single-row jitter while preserving
    # existing near/mid/far normalized error semantics and controller units.
    smooth=points.copy()
    for i,y in enumerate(points[:,1]):
        selected=np.abs(points[:,1]-y)<=2
        smooth[i,0]=np.mean(points[selected,0])
    errors=path_errors(smooth,w,full_h,tuning)
    if errors is None:return None
    widths=np.column_stack((rr[yi]-l[yi],yi+y0))
    return PathEstimate(True,errors[0],min(1.,np.count_nonzero(observed[yi])/h),smooth,mask,
                        "road_contour_order",*errors[1:],widths=widths,dual_fraction=len(yi)/h,
                        route_observed=True,near_gap_ratio=near_gap)


def road_centerline(hsv, tuning, seed_x_ratio=None, previous_points=None, previous_widths=None, branch="nearest", masks=None, exit_guide=False):
    """Preserve blue holes; trace ONE continuous white run per row.

    Uses the 7.25 edge/midpoint sequence without its unsafe whole-outer-fill
    shortcut. Both returned points and steering geometry use full-frame y.
    """
    full_h, width = hsv.shape[:2]
    y0 = int(full_h * tuning.roi_top_ratio)
    y1 = max(y0 + 1, int(full_h * tuning.roi_bottom_ratio))
    roi = hsv[y0:y1]
    height = len(roi)
    full_blue, full_white = road_masks(hsv, tuning) if masks is None else masks
    blue, white = full_blue[y0:y1], full_white[y0:y1]
    binary = cv2.bitwise_and(cv2.bitwise_not(blue), white)
    kernel = np.ones((int(tuning.close_kernel_px),) * 2, np.uint8)
    binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
    if tuning.black_gap_fill_px:
        # Only close narrow NEUTRAL-DARK paint gaps, never blue islands or a
        # large arbitrary hole. Inverting/filling an outer contour is unsafe.
        paint_kernel = np.ones((1, int(tuning.black_gap_fill_px)+1), np.uint8)
        bridged = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, paint_kernel)
        neutral_dark = (roi[:, :, 1] <= tuning.white_s_max) & (roi[:, :, 2] < tuning.white_v_min)
        binary[(bridged > 0) & neutral_dark] = 255
    binary[blue > 0] = 0  # reapply AFTER every morphology/repair operation
    contours, hierarchy = cv2.findContours(binary, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    seed = tuning.target_x_ratio if seed_x_ratio is None else float(np.clip(seed_x_ratio, 0, 1))
    sx0 = int(max(0, seed - tuning.seed_half_width_ratio) * width)
    sx1 = max(sx0 + 1, int(min(1, seed + tuning.seed_half_width_ratio) * width))
    # Permit a REAL dual-edge channel ending slightly above the requested
    # near row, anchored against the recent route. Never invent a white road.
    sy0 = min(int(tuning.seed_bottom_ratio * height), max(0, int((tuning.road_near_y_ratio-tuning.road_near_gap_ratio)*full_h)-y0))
    best = None
    best_score = None
    anchor_y=int(np.clip(tuning.road_near_y_ratio*full_h-y0,0,height-1))
    for i, contour in enumerate(contours):
        if hierarchy[0, i, 3] != -1:
            continue
        area = cv2.contourArea(contour)
        if area < tuning.min_road_area_ratio * width * height:
            continue
        filled = np.zeros_like(binary)
        cv2.drawContours(filled, [contour], -1, 255, cv2.FILLED)
        child = hierarchy[0, i, 2]
        while child != -1:
            cv2.drawContours(filled, [contours[child]], -1, 0, cv2.FILLED)
            child = hierarchy[0, child, 0]
        # Component selection may use an outer polygon, but its drivable
        # pixels MUST remain exactly within the repaired, non-blue road mask.
        filled = cv2.bitwise_and(filled, binary)
        seed_pixels = int(np.count_nonzero(filled[sy0:, sx0:sx1]))
        if seed_pixels == 0:
            continue
        # A large reflection outside a blue separator is not our road. Rank
        # by the nearest observed row's distance to the recent route anchor,
        # NOT contour area or number of seed-band pixels. Area is only a
        # minimum-noise rejection above, never a route preference.
        ys,xs=np.nonzero(filled[sy0:])
        if not len(xs):
            continue
        ys=ys+sy0
        dy=np.abs(ys-anchor_y)
        nearest=dy==dy.min()
        anchor_x=int(np.clip(round(seed*width),0,width-1))
        available=xs[nearest]
        nearest_x=int(available[np.argmin(np.abs(available-anchor_x))])
        row=int(ys[nearest][0])
        if np.any(blue[row,min(anchor_x,nearest_x):max(anchor_x,nearest_x)+1]>0):
            continue  # do not cross a visible blue stripe to another white patch
        score=(abs(nearest_x-anchor_x),int(dy.min()),-int(np.count_nonzero(filled[:,anchor_x])))
        if best_score is None or score < best_score:
            best, best_score = filled, score
    if best is None:
        return PathEstimate(False, mask=binary, reason="no_near_connected_road")
    if tuning.contour_order_enabled and branch=="nearest" and not exit_guide:
        ordered=contour_order_reference(best,blue,full_h,y0,tuning)
        if ordered is not None:
            return ordered
    # Precompute all row runs in one vectorized pass. Taking the extrema of
    # two separate white runs would put their average INSIDE a blue island.
    delta = np.diff(np.pad((best > 0).astype(np.int8), ((0, 0), (1, 1))), axis=1)
    run_y, starts = np.where(delta == 1)
    _, ends = np.where(delta == -1)  # exclusive right bounds
    offsets = np.concatenate(([0], np.cumsum(np.bincount(run_y, minlength=height))))
    branch_guide=np.full(height,np.nan)
    if branch=="left" and tuning.roundabout_left_preview_enabled:
        # Preview a REAL observed split before reaching its last row. A
        # greedy row-only trace otherwise reaches the blue tip centrally,
        # cannot move into the left run within max_step and rejects all road.
        # This connector is a center guide, not invented traversable pixels:
        # every guide sample must remain inside the observed non-blue mask.
        bottom=height-1
        near_x=int(np.clip(round(seed*width),0,width-1))
        if best[bottom,near_x]:
            for y in range(height-2,-1,-1):
                runs=[(int(starts[i]),int(ends[i])-1) for i in range(offsets[y],offsets[y+1])
                      if ends[i]-starts[i]-1>=tuning.min_road_width_ratio*width]
                if len(runs)<2:
                    continue
                left_run=min(runs)
                target=(left_run[0]+left_run[1])/2
                ys=np.arange(y,bottom+1)
                xs=np.interp(ys,[y,bottom],[target,near_x])
                pixels=np.clip(np.rint(xs).astype(int),0,width-1)
                if np.all(best[ys,pixels]>0) and np.all(blue[ys,pixels]==0):
                    branch_guide[ys]=xs
                    break
    exit_boundary = None
    if exit_guide and branch == "left" and tuning.roundabout_exit_corner_enabled:
        corner_guide, exit_boundary = exit_corner_guide(best, blue, starts, ends, offsets, seed, full_h, tuning)
        if exit_boundary is not None:
            branch_guide = corner_guide
            exit_boundary = exit_boundary+np.array([0, y0])
    references = np.full(height, np.nan)
    if previous_points is not None:
        previous = np.asarray(previous_points, dtype=float).reshape(-1, 2)
        previous = previous[np.isfinite(previous).all(axis=1)]
        if len(previous) >= 2:
            previous = previous[np.argsort(previous[:, 1])]
            references = np.interp(np.arange(y0, y1), previous[:, 1], previous[:, 0], left=np.nan, right=np.nan)
    center = np.full(height, np.nan)
    observed = np.zeros(height, dtype=bool)
    dual = np.zeros(height, dtype=bool)
    widths = np.full(height, np.nan)
    width_reference = np.full(height, np.nan)
    if previous_widths is not None and len(previous_widths) >= 2:
        wp = np.asarray(previous_widths, dtype=float)
        wp = wp[np.isfinite(wp).all(axis=1)]
        if len(wp) >= 2:
            wp = wp[np.argsort(wp[:, 1])]
            width_reference = np.interp(np.arange(y0, y1), wp[:, 1], wp[:, 0], left=np.nan, right=np.nan)
    last_x = seed * width
    max_step = tuning.road_max_row_step_ratio * width
    missing = 0
    found = False
    last_run = None
    branch_rows = 0
    for y in range(height-1, -1, -1):
        candidates = []
        historical = float(references[y])
        has_history = math.isfinite(historical)
        reference = .65*last_x+.35*historical if has_history else last_x
        for index in range(offsets[y], offsets[y+1]):
            left, right = int(starts[index]), int(ends[index])-1
            if right-left < tuning.min_road_width_ratio * width:
                continue
            both_edges = left > 0 and right < width-1
            one_edge = (left > 0) != (right < width-1)
            # A frame edge is not a measured road boundary. Only estimate the
            # missing side from a recent, explicitly dual-edge road width.
            if not both_edges:
                if not one_edge or not math.isfinite(width_reference[y]):
                    continue
                midpoint = left+width_reference[y]/2 if left > 0 else right-width_reference[y]/2
                if not left <= midpoint <= right:
                    continue  # estimated center is outside the visible road
            else:
                midpoint = (left+right)/2
            distance = max(left-reference, reference-right, 0.)
            if last_run is not None:
                # A branch must overlap the previous row's reachable road;
                # choosing the leftmost disconnected island is forbidden.
                if left > last_run[1]+1 or right < last_run[0]-1:
                    continue
            score = distance + .25*abs(midpoint-reference)
            candidates.append((score, left, right, midpoint))
        if not candidates:
            missing += 1
            if found and missing > tuning.max_repair_gap_rows:
                break
            continue
        if branch == "left" and found and len(candidates) > 1:
            _, left, right, midpoint = min(candidates, key=lambda item: item[3])
            branch_rows += 1
        else:
            _, left, right, midpoint = min(candidates)
        margin = min(2., (right-left)/4)
        desired = midpoint
        if math.isfinite(branch_guide[y]):
            desired=float(branch_guide[y])
        elif has_history:
            # A broad near-road region may connect two channels farther up.
            # Preserve the recent route instead of recentering between them.
            desired = (1-tuning.road_history_weight)*midpoint+tuning.road_history_weight*reference
        # Scalar min/max avoids hundreds of NumPy dispatches per image row.
        value = min(max(desired, last_x-max_step*(missing+1)), last_x+max_step*(missing+1))
        value = min(max(value, left+margin), right-margin)
        if found and abs(value-last_x) > max_step*(missing+1)+1:
            break  # a disconnected lateral jump is not a valid continuation
        center[y] = value
        observed[y] = left > 0 or right < width-1
        dual[y] = left > 0 and right < width-1
        if dual[y]:
            widths[y] = right-left
        last_x, missing, found = value, 0, True
        last_run = (left, right)
    if np.count_nonzero(observed) < max(3, tuning.min_observed_rows_ratio * height):
        return PathEstimate(False, mask=best, reason="all_white_or_insufficient_boundary")
    center = _repair_short_gaps(center, int(tuning.max_repair_gap_rows))
    valid = np.isfinite(center)
    # Interpolation must not create a path through a known blue forbidden area.
    valid_y = np.flatnonzero(valid)
    valid_x = np.clip(np.rint(center[valid]).astype(int), 0, width-1)
    forbidden_y = valid_y[blue[valid_y, valid_x] > 0]
    if len(forbidden_y):
        # Truncate, rather than letting the angle fitter interpolate back
        # across a rejected blue row toward far-side points.
        center[:int(np.max(forbidden_y))+1] = np.nan
    valid = np.isfinite(center)
    observed &= valid
    if np.count_nonzero(observed) < max(3, tuning.min_observed_rows_ratio * height):
        return PathEstimate(False, mask=best, reason="blue_blocked_or_short_channel")
    points = np.column_stack((center[valid], np.flatnonzero(valid)))
    global_points = points + np.array([0, y0])
    errors = path_errors(global_points, width, full_h, tuning)
    near_gap = max(0., tuning.road_near_y_ratio-float(np.max(global_points[:, 1]))/full_h)
    if errors is None or near_gap > tuning.road_near_gap_ratio:
        return PathEstimate(False, points=global_points, mask=best, reason="no_center_in_error_rows")
    if near_gap > 0:
        # Missing near pixels may be neutral/occluded, but never silently
        # bridge a visibly BLUE forbidden strip to a distant white island.
        closest = int(np.argmax(global_points[:, 1]))
        anchor_x = int(np.clip(round(global_points[closest, 0]), 0, width-1))
        gap_start = int(global_points[closest, 1])-y0+1
        gap_end = min(height, int(tuning.road_near_y_ratio*full_h)-y0+1)
        if np.any(blue[gap_start:gap_end, anchor_x] > 0):
            return PathEstimate(False, points=global_points, mask=best, reason="blue_blocks_near_gap", near_gap_ratio=near_gap)
    dual &= valid
    dual_fraction = np.count_nonzero(dual)/height
    confidence = min(1., (np.count_nonzero(dual)+.5*np.count_nonzero(observed & ~dual))/height)
    width_y = np.flatnonzero(np.isfinite(widths) & valid)
    width_points = np.column_stack((widths[width_y], width_y+y0))
    near_y = int(min(tuning.road_near_y_ratio*full_h,np.max(global_points[:, 1])))-y0
    # Mixed scenes are single-edge fallback if the control-near row lacks
    # dual boundaries, even when distant rows have both edges.
    single_edge = dual_fraction < tuning.min_observed_rows_ratio or not dual[min(max(near_y, 0), height-1)]
    return PathEstimate(True, errors[0], confidence, global_points, best,
                        "road_single_edge_width" if single_edge else "road_dual_edge",
                        *errors[1:], widths=width_points, dual_fraction=dual_fraction, single_edge=single_edge, near_gap_ratio=near_gap,
                        branch_rows=branch_rows, route_locked=branch == "left" and (branch_rows > 0 or errors[0] < -.10 or errors[2] < errors[1]-.10),
                        route_observed=bool(not single_edge and near_gap <= .02 and np.min(global_points[:,1]) <= (tuning.road_mid_y_ratio+.04)*full_h),
                        exit_boundary=exit_boundary)


def detect_crosswalk(dark, hsv, tuning, diagnostics=None):
    """Multiple regular dark bars with bright gaps; never a lone track line."""
    h,w=dark.shape
    x0,x1=int(.07*w),int(.93*w)
    y0,y1=int(tuning.crosswalk_roi_top_ratio*h),int(tuning.crosswalk_roi_bottom_ratio*h)
    good=maximum=0
    for y in range(y0,y1,3):
        strip=dark[max(y0,y-2):min(y1,y+3),x0:x1]
        occupied=np.mean(strip>0,axis=0)>=.38
        delta=np.diff(np.pad(occupied.astype(np.int8),(1,1)))
        starts,ends=np.flatnonzero(delta==1),np.flatnonzero(delta==-1)
        runs=[(int(l),int(r)) for l,r in zip(starts,ends) if 3<=r-l<=.15*w]
        maximum=max(maximum,len(runs))
        if len(runs)<tuning.crosswalk_min_stripes:
            continue
        widths=np.array([r-l for l,r in runs],dtype=float)
        centers=np.array([(r+l)/2 for l,r in runs])
        if np.ptp(centers)<tuning.crosswalk_min_span_ratio*(x1-x0) or np.std(widths)/np.mean(widths)>.65:
            continue
        spacing=np.diff(centers)
        if tuning.crosswalk_independent_stop_enabled and np.std(spacing)/np.mean(spacing) > .55:
            continue
        gaps=[(r,l) for (_,r),(l,_) in zip(runs,runs[1:]) if l-r>=2]
        bright=[np.mean((hsv[y,x0+l:x0+r,2]>=90)&(hsv[y,x0+l:x0+r,1]<=185)) for l,r in gaps]
        if len(bright)<tuning.crosswalk_min_stripes-1 or np.mean(bright)<.60:
            continue
        good+=1
    if diagnostics is not None:
        diagnostics.update(stripes=maximum, good_rows=good)
    score=min(1.,.55*maximum/max(1,tuning.crosswalk_min_stripes)+.45*good/max(1,tuning.crosswalk_good_rows))
    return good>=tuning.crosswalk_good_rows,score


class CrosswalkPreview:
    """Short speed-only preview; never records a zebra or owns steering."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.frames=0
        self.last_at=None
        self.until=-math.inf

    def observe(self,detected,now,tuning,allowed):
        if not (allowed and tuning.crosswalk_enabled and tuning.crosswalk_independent_stop_enabled
                and tuning.crosswalk_preview_enabled):
            self.reset()
            return
        if self.last_at is not None and now <= self.last_at:
            return
        consecutive=self.last_at is not None and now-self.last_at <= tuning.roundabout_path_max_gap_seconds
        self.frames=(self.frames+1 if consecutive else 1) if detected else 0
        self.last_at=now
        if self.frames >= tuning.crosswalk_preview_confirm_frames:
            self.until=now+tuning.crosswalk_preview_hold_seconds

    def active(self,now,tuning):
        return bool(tuning.crosswalk_enabled and tuning.crosswalk_independent_stop_enabled
                    and tuning.crosswalk_preview_enabled and self.last_at is not None
                    and self.last_at <= now <= self.until)


class CourseProgress:
    """Per-lap receipts. No timeout, visual zebra, or numeric counter mints one.

    Menu 4 skips steps. Menu 8 requires this lap's sequence to hand
    motion back to patrol before accepting ring and finish receipts.
    """
    def __init__(self):
        self.lap=0
        self.steps=["SKIPPED_TEST","PENDING"]
        self.steps_required=False
        self.rings=[False,False]
        self.zebras=[False,False]

    def confirm_ring(self):
        if self.steps_required and self.steps[self.lap] != "SEQUENCE_DONE":
            return False
        if self.rings[self.lap] or (self.lap==1 and not self.zebras[0]):
            return False
        self.rings[self.lap]=True
        return True

    def confirm_zebra(self):
        if not self.rings[self.lap] or self.zebras[self.lap]:
            return False
        self.zebras[self.lap]=True
        return True

    def next_lap(self):
        if self.lap!=0 or not self.zebras[0]:
            return False
        self.lap=1
        self.steps[1]="PENDING" if self.steps_required else "SKIPPED_TEST"
        return True

    @property
    def finish_allowed(self):
        return (self.lap==1 and all(self.rings) and all(self.zebras)
                and (not self.steps_required or self.steps==["SEQUENCE_DONE"]*2))


class RoundaboutRouter:
    """Strict per-lap receipts: step slot -> ring -> zebra, twice -> finish."""
    def __init__(self):
        self.phase="SEEK"
        self.started_at=self.last_time=self.phase_at=None
        self.distance=self.phase_distance=self.left_yaw=self.ring_yaw=0.
        self.evidence=0.
        self.clear_frames=self.path_streak=self.near_frames=self.solid_frames=0
        self.crosswalk_frames=self.crosswalk_count=0
        self.parking_frames=self.parking_stop_count=0
        self.parking_observed_at=None
        self.crosswalk_unordered_stop=False
        self.crosswalk_finish_pending=False
        self.gate_cleared=self.branch_acquired=False
        self.fault=""
        self.last_pose=None
        self.progress_source="command_estimate"
        self.completed=0
        self.after_ring_at=self.last_crosswalk_at=None
        self.entry_block_until=self.entry_block_distance=0.
        self.paused_at=None
        self.heading_target=None
        self.near_seen_at=None
        self.release_cycle=-1
        self.ring_release_source="none"
        self.timed_releases=0
        self.navigation_reset_serial=0
        self.visual_release_frames=0
        self.visual_release_at=None
        self.visual_releases=0
        self.route_status="seeking_gate"
        self.path_stable_since=self.last_path_observation=None
        self.last_path_errors=None
        self.measured_turn=MeasuredRingTurn()
        self.yaw_releases=self.aborted_rings=0
        self.crosswalk_block_until=0.
        self.yaw_exit_recovery_until=0.
        self.yaw_exit_heading=None
        self.post_exit_until=0.
        self.post_exit_heading=None
        self.last_heading=None
        self.entry_search_until=0.
        self.entry_search_side=0
        self.failed_entries=0
        self.loop_candidate_at=None
        self.release_serial=0
        self.follow_stable_since=None
        self.course=CourseProgress()
        self.ring_route_acquired=False
        self.retry_started_at=None
        self.retry_origin_distance=None
        self.crosswalk_observed_at=None
        self.finish_authorized=False
        self.exit_observed_since=None
        self.last_good_path_at=None

        self.entry_started_in_grace = False
        self.entry_left_seen_at = None
        self.entry_left_seen_distance = None
        self.entry_main_curve_frames = 0
        # Rolling ~1s commanded-yaw magnitude, entry pose classifier evidence.
        self.turn_window_start = None
        self.recent_turn_abs = 0.
        self.first_marker_at=None
        self.first_marker_distance=0.
        self.marker_moving_seconds=0.
        self.vv_streak=0
        self.vv_entry_streak=0
        self.vv_last_at=None
        self.entry_detection_reason="vv_wait_first_marker"

    @property
    def task_name(self):
        if self.phase in ("FINISH_RUN","FINISHED"):
            return self.phase
        return f"L{self.course.lap+1}_"+("ZEBRA" if self.course.rings[self.course.lap] else "RING")

    @property
    def left_lock(self):
        return self.phase in ("ENTRY","EXIT")

    @property
    def ring_tracking(self):
        return self.phase in ("ENTRY", "FOLLOW", "EXIT")

    @property
    def search_left(self):
        # FOLLOW keeps task identity too; ordinary tracking can still steer
        # right on valid geometry. This only selects the LOST-path direction.
        return self.ring_tracking

    @property
    def active(self):
        return self.phase in ("APPROACH","ENTRY","FOLLOW","EXIT","RING_WAIT_DEADLINE")

    def ring_deadline(self,tuning):
        if not tuning.roundabout_enabled or not tuning.roundabout_timeout_enabled:
            return None
        if self.retry_started_at is not None:
            budget=tuning.roundabout_first_timeout_seconds if self.course.lap==0 else tuning.roundabout_second_timeout_seconds
            return self.retry_started_at+budget
        if self.course.lap==0 and self.started_at is not None:
            return self.started_at+tuning.roundabout_first_timeout_seconds
        if self.course.lap==1 and self.last_crosswalk_at is not None:
            return self.last_crosswalk_at+tuning.roundabout_second_timeout_seconds
        return None

    def _release_ring(self,now,tuning,source):
        if source=="visual_exit":
            if (self.phase!="EXIT" or not self.ring_route_acquired
                    or not self.course.confirm_ring()):
                self.route_status="exit_without_ordered_acquisition"
                return False
        self.release_serial+=1
        self.loop_candidate_at=None
        self.yaw_exit_recovery_until=0.
        self.yaw_exit_heading=None
        if source=="yaw_loop_release" and self.measured_turn.last_yaw is not None:
            reference=(self.measured_turn.last_yaw-self.measured_turn.angle+math.pi)%(2*math.pi)-math.pi
            self.yaw_exit_heading=(self.measured_turn.source,reference)
            self.yaw_exit_recovery_until=now+tuning.roundabout_yaw_exit_recovery_seconds
        self.ring_release_source=source
        if source!="visual_exit":
            if source=="time_fallback":
                self.timed_releases+=1
                # A lap-scale deadline release starts a NEW attempt epoch.
                # Probe failures in an earlier epoch/area must not accumulate
                # into a hard stop on a later, unrelated ring encounter (the
                # car otherwise freezes after one bad lap and needs operator 1).
                self.failed_entries=0
            elif source=="zebra_evidence_fallback":
                self.visual_releases+=1
            elif source=="yaw_loop_release":
                self.yaw_releases+=1
            else:
                self.aborted_rings+=1
            self.navigation_reset_serial+=1
            # Release CONTROL, not the ring task. A failed attempt cannot
            # authorize zebra or finish, nor loop an expired global timer.
            self.after_ring_at=None
            self.entry_block_until=now+tuning.roundabout_retry_seconds
            self.entry_block_distance=self.distance+tuning.roundabout_retry_distance_m
            self.retry_started_at=now
            self.retry_origin_distance=self.distance
            self.ring_route_acquired=False
            self.post_exit_until=0.
            self.post_exit_heading=None
            # A failed left probe must continue as a real left search, not a
            # 0.5s straight/stop that carries the car away from the ring mouth.
            probe_failed=source in ("entry_probe_no_route","entry_confirm_timeout",
                                    "entry_probe_turn_limit","entry_tracking_lost")
            if probe_failed:
                self.failed_entries+=1
            if (probe_failed and tuning.roundabout_max_failed_entries
                    and self.failed_entries>=tuning.roundabout_max_failed_entries):
                # Do not retry the same ring forever: the car otherwise circles
                # inside the roundabout and re-probes every lap. Stop and report.
                self.fault="ring_entry_unconfirmed"
                self.entry_search_until=0.
                self.entry_search_side=0
            elif source.startswith("entry"):
                self.entry_search_until=now+tuning.roundabout_entry_search_seconds
                self.entry_search_side=1
            else:
                self.entry_search_until=0.
                self.entry_search_side=0
            self._phase("SEEK",now)
            self.route_status=("ring_entry_unconfirmed" if self.fault
                               else "retry_current_ring:"+source)
            return False
        else:
            self.completed=sum(self.course.rings)
        self.release_cycle=self.course.lap
        self.after_ring_at=now
        self.retry_started_at=None
        self.retry_origin_distance=None
        self.entry_block_until=now+tuning.roundabout_rearm_seconds
        self.entry_block_distance=self.distance+tuning.roundabout_rearm_distance_m
        # Only a real visual exit arms the post-exit heading guard. Failed
        # entries, time fallbacks and unconfirmed exits never do.
        self.post_exit_until=now+tuning.roundabout_post_exit_guard_seconds
        self.post_exit_heading=self.last_heading
        self.entry_search_until=0.
        self.entry_search_side=0
        self.failed_entries=0
        self._phase("SEEK_CROSSWALK",now)
        return True

    def crosswalk_visual_release_allowed(self,now,tuning):
        # Retired compatibility fields remain loadable, never an authorization.
        return False

    def observe_crosswalk_visual_release(self,detected,now,tuning):
        self.visual_release_frames=0
        self.visual_release_at=None
        return False  # compatibility API: no zebra evidence can complete a ring

    def apply_time_fallback(self,now,tuning):
        # A scheduled handoff is not a physical exit and cannot clear faults,
        # restart a paused robot, consume a zebra, or advance a finished course.
        if self.fault or self.paused_at is not None or self.course.rings[self.course.lap]:
            return False
        if self.phase not in ("SEEK","APPROACH","ENTRY","FOLLOW","EXIT","RING_WAIT_DEADLINE"):
            return False
        deadline=self.ring_deadline(tuning)
        if deadline is None or now<deadline:
            return False
        if self.ring_tracking and self.entry_started_in_grace:
            return False  # ENTRY/FOLLOW/EXIT still have their own hard deadlines
        # Finish observing a live fork even when the lap-wide search clock
        # expires just before its left branch comes into view.
        if (self.phase == "APPROACH" and self.phase_at is not None
            and self.distance-self.first_marker_distance >= tuning.ring_entry_advance_m
            and now < min(deadline+1.20, self.phase_at+tuning.roundabout_approach_max_seconds)):
            return False
        self._release_ring(now,tuning,"time_fallback")
        return True

    def _phase(self,name,now):
        self.exit_observed_since=None
        self.last_good_path_at=None
        self.follow_stable_since=None
        self.crosswalk_frames=0
        self.crosswalk_observed_at=None
        preserve = self.phase in ("ENTRY", "FOLLOW") and name in ("FOLLOW", "EXIT")
        acquired, cleared = self.branch_acquired, self.gate_cleared
        self.phase,self.phase_at=name,now
        if name == "ENTRY":
            self.entry_visual_tracking = False
            self.entry_visual_frames = 0
            self.entry_visual_at = None
            self.entry_visual_errors = None
            self.entry_lost_at = None
            self.entry_probe_extended = False
            self.entry_dash_proven = False
            self.entry_follow_only = False
        self.phase_distance=self.left_yaw=self.evidence=0.
        self.path_streak=self.clear_frames=self.near_frames=self.solid_frames=0
        self.gate_cleared=self.branch_acquired=False
        if preserve:
            self.branch_acquired, self.gate_cleared = acquired, cleared
        self.path_stable_since=self.last_path_observation=None
        self.last_path_errors=None
        self.route_status={"ENTRY":"acquiring_left_route", "FOLLOW":"following_owned_route", "EXIT":"seeking_left_exit"}.get(name,name.lower())
        self.near_seen_at=None
        self.visual_release_frames=0
        self.visual_release_at=None
        if name in ("SEEK", "APPROACH"):
            self.entry_started_in_grace = False
            self.entry_left_seen_at = None
            self.entry_left_seen_distance = None
            self.entry_main_curve_frames = 0
        if name=="SEEK":
            self.first_marker_at=None
            self.first_marker_distance=self.distance
            self.marker_moving_seconds=0.
            self.vv_streak=0
            self.vv_entry_streak=0
            self.vv_last_at=None
            self.entry_detection_reason="vv_wait_first_marker"
        if name=="ENTRY":
            self.ring_route_acquired=False
            self.ring_yaw=0.
            self.measured_turn.reset()

    def pause(self,now):
        self.entry_left_seen_at = None
        self.entry_left_seen_distance = None
        self.vv_streak=0
        self.vv_entry_streak=0
        self.vv_last_at=None
        self.exit_observed_since=None
        self.last_good_path_at=None
        self.follow_stable_since=None
        if self.paused_at is None:
            self.paused_at=now
        self.last_time=self.last_pose=None
        self.crosswalk_frames=self.near_frames=self.path_streak=0
        self.parking_frames=0
        self.parking_observed_at=None
        self.path_stable_since=self.last_path_observation=None
        self.last_path_errors=None
        self.near_seen_at=None
        self.visual_release_frames=0
        self.visual_release_at=None
        self.measured_turn.reset()  # a manually moved paused car is not loop evidence
        self.loop_candidate_at=None
        self.yaw_exit_recovery_until=0.

    def gate_detection_allowed(self,now,tuning,branch_confirmed=False):
        if not tuning.roundabout_enabled:
            return False
        if self.phase in ("APPROACH","FOLLOW","COOLDOWN"):
            return True
        elapsed=0. if self.started_at is None else now-self.started_at
        armed=(self.phase=="SEEK" and elapsed>=tuning.roundabout_arm_seconds
               and self.distance>=tuning.roundabout_arm_distance_m)
        if not armed:
            return False
        if branch_confirmed and tuning.roundabout_entry_branch_rearm_enabled:
            # A currently measured diverging left branch is NEW evidence the
            # failed attempt never had. Waive only the retry lock: the initial
            # arm time/distance gate above still applies.
            return True
        if self.retry_started_at is not None:
            unblocked=(now>=self.retry_started_at+tuning.roundabout_retry_seconds
                       and self.retry_origin_distance is not None
                       and self.distance>=self.retry_origin_distance+tuning.roundabout_retry_distance_m)
        else:
            unblocked=now>=self.entry_block_until and self.distance>=self.entry_block_distance
        return unblocked

    def detection_allowed(self,now,tuning):
        """Keep MEASURING dashes while a failed approach re-arm lock is active.

        The latch gate still uses gate_detection_allowed(); this wider window
        only lets a fork that appears during the lock be observed, so the next
        gate open is not blind. It never authorizes a task by itself.
        """
        if not tuning.roundabout_enabled:
            return False
        if self.phase in ("APPROACH","ENTRY","FOLLOW","COOLDOWN"):
            return True
        if self.phase!="SEEK":
            return False
        elapsed=0. if self.started_at is None else now-self.started_at
        return (elapsed>=tuning.roundabout_arm_seconds
                and self.distance>=tuning.roundabout_arm_distance_m)

    def crosswalk_stop_remaining(self,now,tuning):
        return max(0.,tuning.crosswalk_stop_seconds-(now-self.phase_at)) if self.phase=="CW_STOP" else 0.

    def crosswalk_parking_block_reason(self,now,tuning):
        if not tuning.crosswalk_independent_stop_enabled:
            return self.crosswalk_block_reason(now,tuning)
        if not tuning.crosswalk_enabled:
            return "disabled"
        if self.fault:
            return "fault"
        if self.paused_at is not None:
            return "operator_paused"
        if self.phase not in ("SEEK", "APPROACH", "SEEK_CROSSWALK"):
            return self.phase.lower()
        if now < self.crosswalk_block_until:
            return "crosswalk_cooldown"
        if self.started_at is None or self.distance < .02:
            return "waiting_for_motion"
        if (self.phase == "SEEK_CROSSWALK" and self.after_ring_at is not None
                and now-self.after_ring_at < tuning.crosswalk_delay_after_roundabout):
            return "after_ring_delay"
        return "armed"

    def _observe_crosswalk_parking(self,detected,now,tuning,command):
        # Parking is allowed without a ring receipt; course progress is not.
        eligible=(self.crosswalk_parking_block_reason(now,tuning)=="armed"
                  and command[0] > 1e-4)
        consecutive=(self.parking_observed_at is not None
                     and 0 < now-self.parking_observed_at <= tuning.roundabout_path_max_gap_seconds)
        if detected and eligible:
            self.parking_frames=self.parking_frames+1 if consecutive else 1
        else:
            self.parking_frames=0
        self.parking_observed_at=now
        if self.parking_frames < tuning.crosswalk_confirm_frames:
            return False
        ordered=(self.crosswalk_armed(now,tuning) and self.course.confirm_zebra())
        if ordered:
            self.crosswalk_count=sum(self.course.zebras)
            self.last_crosswalk_at=now
            self.finish_authorized=self.course.finish_allowed
        self.crosswalk_unordered_stop=not ordered
        self.crosswalk_finish_pending=bool(ordered and self.finish_authorized
                                           and tuning.finish_after_second_crosswalk)
        self.parking_stop_count+=1
        self.entry_search_until=0.
        self._phase("CW_STOP",now)
        return True

    def crosswalk_block_reason(self,now,tuning):
        if not tuning.crosswalk_enabled:
            return "disabled"
        if not self.course.rings[self.course.lap]:
            return f"lap{self.course.lap+1}_ring_not_confirmed"
        if self.course.zebras[self.course.lap]:
            return self.phase.lower()
        if self.phase!="SEEK_CROSSWALK" or self.after_ring_at is None:
            return "ring_not_complete" if self.phase in ("SEEK","APPROACH","ENTRY","FOLLOW","EXIT","COOLDOWN","RING_WAIT_DEADLINE") else self.phase.lower()
        if now-self.after_ring_at<tuning.crosswalk_delay_after_roundabout:
            return "after_ring_delay"
        if self.crosswalk_count==0 and (self.started_at is None or now-self.started_at<tuning.crosswalk_first_min_seconds):
            return "first_time_gate"
        if self.crosswalk_count and (self.last_crosswalk_at is None or now-self.last_crosswalk_at<tuning.crosswalk_repeat_min_seconds):
            return "repeat_time_gate"
        if now<self.crosswalk_block_until:
            return "crosswalk_cooldown"
        return "armed"

    def resume(self,now,clear_fault=False):
        if self.paused_at is None:
            return
        delay=max(0.,now-self.paused_at)
        for name in ("started_at","phase_at","after_ring_at","last_crosswalk_at","retry_started_at"):
            if getattr(self,name) is not None:
                setattr(self,name,getattr(self,name)+delay)
        self.entry_block_until+=delay
        if self.crosswalk_block_until:
            self.crosswalk_block_until+=delay
        if self.post_exit_until:
            self.post_exit_until+=delay
        if self.entry_search_until:
            self.entry_search_until+=delay
        self.yaw_exit_recovery_until=0.  # never resume an old blind recovery after manual pause
        if self.fault and clear_fault:
            # Only explicit operator confirmation can grant a new task budget.
            self.fault=""
            self.failed_entries=0
            self.phase_at=now
        self.paused_at=None
        self.last_time=self.last_pose=None

    def crosswalk_armed(self,now,tuning):
        return self.crosswalk_block_reason(now,tuning)=="armed"

    def entry_latch_valid(self,now,tuning):
        """Only measured left-entry proof; time and subsequent travel both bound it."""
        at=getattr(self,"entry_left_seen_at",None)
        distance=getattr(self,"entry_left_seen_distance",None)
        return bool(tuning.ring_approach_handoff_enabled and self.phase=="APPROACH"
                    and at is not None and distance is not None
                    and 0<=now-at<=tuning.ring_entry_evidence_seconds
                    and 0<=self.distance-distance<=tuning.ring_entry_latch_max_distance_m)

    def _observe_vv_entry(self,cue,now,tuning,elapsed,travel,command,entry_ready=False):
        """Latch one dash frame, follow current route for distance, then LEFT probe."""
        if self.vv_last_at is not None and now<=self.vv_last_at:
            return
        self.vv_last_at=now
        moving=command[0]>1e-4 and travel>1e-6
        hit=cue is not None and cue.valid
        exit_branch = getattr(cue, "exit_branch", None)
        entry_branch = getattr(cue, "branch", None)
        exit_only = (hit and exit_branch is not None and exit_branch.valid
                     and not (entry_branch is not None and entry_branch.valid))
        if exit_only:
            if self.phase == "APPROACH":
                self._phase("SEEK", now)
            self.vv_streak = 0
            self.entry_detection_reason = "vv_ignore_converging_exit"
            return
        self.vv_streak=1 if hit and moving else 0
        if self.phase=="SEEK":
            branch_confirmed=bool(entry_branch is not None and entry_branch.valid)
            gate_open=self.gate_detection_allowed(now,tuning)
            rearm_early=(branch_confirmed and not gate_open
                         and self.gate_detection_allowed(now,tuning,branch_confirmed=True))
            if hit and moving and (gate_open or rearm_early):
                self.first_marker_at=now
                self.first_marker_distance=self.distance
                self._phase("APPROACH",now)
                proven=branch_confirmed and (entry_ready or not tuning.ring_approach_handoff_enabled)
                self.entry_left_seen_at = now if proven else None
                self.entry_left_seen_distance = self.distance if proven else None
                self.entry_detection_reason=("vv_rearm_on_confirmed_left_branch" if rearm_early
                                             else "vv_latched_advance_current_route")
            return
        if self.phase=="APPROACH":
            proven=(entry_ready if tuning.ring_approach_handoff_enabled else hit)
            if proven and entry_branch is not None and entry_branch.valid:
                self.entry_left_seen_at = now
                self.entry_left_seen_distance = self.distance
            # Some entry poses show only a left-curving MAIN dash chain (no fork
            # branch at all). Accept it as probe evidence after a few continuous
            # frames, otherwise the roundabout is never recognised.
            main_cue = getattr(cue, "main", None) if cue is not None else None
            main_curve = bool(hit and tuning.ring_entry_main_curve_enabled
                              and main_cue is not None and main_cue.valid
                              and main_cue.route_observed
                              and main_cue.near_error <= tuning.ring_entry_main_curve_near
                              and main_cue.mid_error <= tuning.ring_entry_main_curve_mid
                              and abs(main_cue.near_error) <= tuning.ring_entry_main_curve_max_near
                              and abs(main_cue.mid_error) <= tuning.ring_entry_main_curve_max_mid
                              and getattr(cue, "near_ratio", 0.) >= tuning.ring_entry_main_curve_min_near_ratio)
            self.entry_main_curve_frames = self.entry_main_curve_frames + 1 if main_curve else 0
            if now-self.phase_at >= tuning.roundabout_approach_max_seconds:
                self._release_ring(now,tuning,"entry_advance_timeout")
                return
            advance = self.distance-self.first_marker_distance
            distance_ready = advance >= tuning.ring_entry_advance_m
            left_ready = ((self.entry_left_seen_at is not None
                           and 0 <= now-self.entry_left_seen_at <= tuning.ring_entry_evidence_seconds)
                          or self.entry_main_curve_frames >= tuning.ring_entry_main_curve_frames)
            if tuning.ring_approach_handoff_enabled:
                left_ready=self.entry_latch_valid(now,tuning)
            if moving and distance_ready and left_ready and advance <= tuning.ring_entry_approach_max_m:
                deadline = self.ring_deadline(tuning)
                self.entry_started_in_grace = deadline is not None and deadline <= now < deadline+1.20
                latched_handoff=bool(tuning.ring_approach_handoff_enabled and not entry_ready)
                self._phase("ENTRY",now)
                # Only a currently observed LEFT branch plus strong LEFT
                # steering can skip the probe. Earlier bends and alternating
                # steering contribute to recent_turn_abs but prove no entry.
                current_left_branch = bool(
                    hit and entry_branch is not None and entry_branch.valid
                    and entry_branch.route_observed
                    and entry_branch.near_error < -.03
                    and entry_branch.mid_error < -.08)
                prev_w = float(command[1]) if command is not None else 0.
                self.entry_follow_only = bool(
                    current_left_branch
                    and prev_w >= .75*tuning.roundabout_entry_turn_rad_s)
                if self.entry_follow_only:
                    self.entry_dash_proven = True
                    self.entry_detection_reason = "vv_follow_existing_curve"
                else:
                    self.entry_detection_reason=("vv_latched_left_handoff" if latched_handoff
                                                 else "vv_main_curve_left_probe" if self.entry_left_seen_at is None
                                                 else "vv_distance_complete_left_probe")
            elif advance >= tuning.ring_entry_approach_max_m:
                self._release_ring(now,tuning,"entry_approach_distance_limit")
            elif distance_ready:
                self.entry_detection_reason=("vv_wait_current_entry_pixels"
                    if tuning.ring_approach_handoff_enabled and not entry_ready
                    else "vv_wait_diverging_left_branch")
            else:
                self.entry_detection_reason="vv_advancing_current_route"

    def observe(self,gate,score,now,tuning,command=(0.,0.),pose=None,
                gate_near=0.,exit_solid=False,crosswalk=False,gate_tracked=False,heading=None,entry_ready=False,dash_cue=None):
        self.resume(now)
        if heading is not None:
            self.last_heading=heading
        if self.started_at is None:
            self.started_at=now
        if self.phase_at is None:
            self.phase_at=now
        elapsed=0. if self.last_time is None else max(0.,now-self.last_time)
        dt=min(.1,elapsed)
        travel,yaw=abs(command[0])*dt,command[1]*dt
        # Rolling 1s window of commanded |yaw|: evidence that the car is
        # already following a curve when the VV fork latches (entry pose
        # classifier). Not a route proof, only a "do not add a second blind
        # ramp" guard.
        if self.turn_window_start is None or now-self.turn_window_start>1.0:
            self.turn_window_start=now
            self.recent_turn_abs=0.
        self.recent_turn_abs+=abs(yaw)
        measured_travel=0.
        self.progress_source="command_estimate"
        if pose is not None:
            self.progress_source="odom"
            travel=yaw=0.
            if self.last_pose is not None:
                step=math.hypot(pose[0]-self.last_pose[0],pose[1]-self.last_pose[1])
                turn=(pose[2]-self.last_pose[2]+math.pi)%(2*math.pi)-math.pi
                if step<=max(.2,2*abs(command[0])*dt) and abs(turn)<=.5:
                    travel,yaw=step,turn
                    measured_travel=step
        # Odom drift or manually moving a stopped car cannot arm a task.
        if abs(command[0])+abs(command[1])<1e-4:
            travel=yaw=0.
        self.last_pose,self.last_time=pose,now
        self.distance+=travel
        self.phase_distance+=travel
        self.left_yaw+=yaw
        if self.phase in ("ENTRY","FOLLOW","EXIT"):
            self.ring_yaw+=yaw
            self.measured_turn.update(heading,now,abs(command[0])+abs(command[1])>1e-4,measured_travel,tuning)
            if (self.progress_source=="odom" and self.measured_turn.source=="imu"
                    and self.measured_turn.fresh(now,tuning)
                    and abs(self.measured_turn.angle-self.ring_yaw)>math.radians(tuning.roundabout_heading_disagreement_deg)):
                # Unit norm + freshness do not establish semantic correctness.
                # Disagreement invalidates proof, it never silently changes
                # source halfway through a supposed circle or proves no-turn.
                self.measured_turn.reliable=False
                self.measured_turn.reason="imu_odom_turn_conflict"
        if self.fault:
            return
        if tuning.roundabout_heading_enabled and self.ring_tracking and self.measured_turn.fresh(now,tuning):
            # This releases software task ownership, NOT a claim of road/pose
            # closure. Ordinary tracking resumes; ring_count stays honest.
            if self.measured_turn.loop_ready(now,tuning) and self.loop_candidate_at is None:
                if tuning.roundabout_require_exit_route:
                    self.loop_candidate_at=now
                    if self.phase!="EXIT":
                        self._phase("EXIT",now)
                    self.route_status="loop_progress_seek_real_exit"
                else:
                    self._release_ring(now,tuning,"yaw_loop_release")
                    return
            age=now-self.phase_at
            angle_deg=math.degrees(self.measured_turn.angle)
            if angle_deg>360+tuning.roundabout_loop_return_tolerance_deg:
                self._release_ring(now,tuning,"yaw_overturn_release")
                return
            if (self.phase=="ENTRY" and age>=tuning.roundabout_entry_check_seconds
                    and self.measured_turn.observed_seconds>=min(.5,.75*tuning.roundabout_entry_check_seconds)
                    and angle_deg<tuning.roundabout_entry_required_turn_deg):
                self._release_ring(now,tuning,"entry_no_turn_abort")
                return
            if self.phase=="ENTRY" and age>=tuning.roundabout_entry_acquire_max_seconds:
                self._release_ring(now,tuning,"entry_no_route_abort")
                return
        if (self.loop_candidate_at is not None
                and now-self.loop_candidate_at>=tuning.roundabout_exit_acquire_max_seconds):
            # A bounded failed handoff is NOT a completed ring and must not
            # arm the contour-only exit commitment from unobserved geometry.
            self._release_ring(now,tuning,"yaw_exit_unconfirmed")
            return
        self.apply_time_fallback(now,tuning)
        age=now-self.phase_at
        if ((self.left_lock and age>=tuning.roundabout_route_max_seconds) or
                (self.phase=="FOLLOW" and age>=tuning.roundabout_follow_max_seconds)):
            if self.ring_deadline(tuning) is not None and not self.course.rings[self.course.lap]:
                # Do not keep forcing left while waiting for the global handoff.
                # Ordinary tracking/search and its data/localization safeguards
                # still apply; no fake exit or early zebra permission is issued.
                self._release_ring(now,tuning,"route_budget_retry")
            else:
                self.fault="roundabout_route_timeout"
            return
        if (tuning.crosswalk_independent_stop_enabled and self.phase != "CW_STOP"
                and self._observe_crosswalk_parking(crosswalk,now,tuning,command)):
            self.heading_target=pose[2] if pose is not None else None
            return
        if self.phase in ("CW_APPROACH","FINISH_RUN") and age>=tuning.crosswalk_task_max_seconds:
            self.fault="crosswalk_motion_timeout"
            return
        # Temporal association is ENTRY-only evidence, never an exit shortcut.
        tracked = bool(gate_tracked and self.phase in ("SEEK", "APPROACH"))
        strong=gate and (score>=tuning.roundabout_gate_strong_score or tracked)
        weak=score>=tuning.roundabout_gate_weak_score or tracked
        self.clear_frames=self.clear_frames+1 if not gate and not weak else 0
        self.gate_cleared|=self.clear_frames>=tuning.roundabout_path_confirm_frames

        if self.phase in ("SEEK","APPROACH") and tuning.roundabout_enabled:
            self._observe_vv_entry(dash_cue,now,tuning,dt,travel,command,entry_ready)
        elif self.phase=="FOLLOW":
            actual=self.measured_turn.fresh(now,tuning) and tuning.roundabout_heading_enabled
            turn_progress=self.measured_turn.angle if actual else self.ring_yaw
            ready=(age>=tuning.roundabout_follow_min_seconds
                   and self.phase_distance>=tuning.roundabout_follow_min_distance_m
                   and turn_progress>=tuning.roundabout_exit_min_yaw_rad
                   and self.gate_cleared)
            if actual:
                ready=ready and self.measured_turn.angle>=math.radians(tuning.roundabout_visual_exit_min_turn_deg)
            if ready:
                self.solid_frames=self.solid_frames+1 if exit_solid else 0
                self.evidence=max(0.,min(5.,self.evidence+(1. if strong else .35 if weak else -.30)))
                if (self.evidence>=tuning.roundabout_gate_evidence
                        or self.solid_frames>=tuning.roundabout_path_confirm_frames):
                    self._phase("EXIT",now)
        elif self.phase=="COOLDOWN":
            if (age>=tuning.roundabout_rearm_seconds
                    and self.phase_distance>=tuning.roundabout_rearm_distance_m and self.gate_cleared):
                self._phase("SEEK",now)
        elif self.phase=="SEEK_CROSSWALK" and not tuning.crosswalk_independent_stop_enabled:
            if self.crosswalk_observed_at is not None and not 0<now-self.crosswalk_observed_at<=tuning.roundabout_path_max_gap_seconds:
                self.crosswalk_frames=0
            self.crosswalk_frames=self.crosswalk_frames+1 if self.crosswalk_armed(now,tuning) and crosswalk else 0
            self.crosswalk_observed_at=now
            if self.crosswalk_frames>=tuning.crosswalk_confirm_frames:
                if not self.course.confirm_zebra():
                    self.crosswalk_frames=0
                    return
                self.crosswalk_count=sum(self.course.zebras)
                self.last_crosswalk_at=now
                self.heading_target=pose[2] if pose is not None else None
                self.finish_authorized=self.course.finish_allowed
                self._phase("FINISH_RUN" if self.finish_authorized and tuning.finish_after_second_crosswalk else "CW_APPROACH",now)
        elif self.phase=="CW_APPROACH":
            if self.phase_distance>=tuning.crosswalk_approach_distance_m:
                self._phase("CW_STOP",now)
        elif self.phase=="CW_STOP":
            if age>=tuning.crosswalk_stop_seconds:
                self.crosswalk_block_until=now+tuning.crosswalk_ignore_after_stop_seconds
                self.parking_frames=0
                self.parking_observed_at=None
                if self.crosswalk_unordered_stop:
                    self.crosswalk_unordered_stop=False
                    # Parking must not consume a ring search budget.
                    for name in ("started_at", "retry_started_at"):
                        if getattr(self,name) is not None:
                            setattr(self,name,getattr(self,name)+age)
                    self.navigation_reset_serial+=1
                    self._phase("SEEK",now)
                elif self.crosswalk_finish_pending:
                    self.crosswalk_finish_pending=False
                    self._phase("FINISH_RUN",now)
                else:
                    self._phase("CW_CLEAR",now)
        elif self.phase=="CW_CLEAR":
            if age>=tuning.crosswalk_clear_seconds:
                # This is the ONLY normal release of the next-ring token.
                if self.course.next_lap():
                    self._phase("SEEK",now)
                elif self.course.finish_allowed:
                    self.finish_authorized=True
                    self._phase("FINISH_RUN",now)
        elif self.phase=="FINISH_RUN":
            if not self.course.finish_allowed or not self.finish_authorized:
                self.fault="finish_without_ordered_receipts"
            elif self.phase_distance>=tuning.second_crosswalk_finish_distance_m:
                self._phase("FINISHED",now)

    def accept_path(self,path,now,tuning):
        if not self.ring_tracking or self.fault:
            return
        if self.phase=="FOLLOW":
            self.route_status="following_owned_route" if path.valid else "left_route_recovery"
            healthy=(path.valid and path.route_observed and not path.rescue and not path.handoff
                     and path.confidence>=tuning.black_min_confidence
                     and abs(path.near_error-path.mid_error)<=tuning.roundabout_path_agreement)
            if not healthy:
                self.follow_stable_since=None
            elif self.follow_stable_since is None:
                self.follow_stable_since=now
            # Observed departure geometry can nominate EXIT without waiting
            # for the entry-chain detector to also recognize an exit marker.
            # Requires actual measured turn, acquired route, travel, and a
            # sustained straight unbranched path. Never authorizes zebra here.
            departure=(healthy and path.branch_rows==0 and path.near_gap_ratio==0
                       and path.exit_boundary is None and abs(path.near_error)<.25
                       and abs(path.mid_error-path.near_error)<=tuning.roundabout_observed_exit_agreement
                       and self.gate_cleared and self.ring_route_acquired
                       and now-self.phase_at>=tuning.roundabout_follow_min_seconds
                       and self.phase_distance>=tuning.roundabout_follow_min_distance_m
                       and self.measured_turn.fresh(now,tuning)
                       and self.measured_turn.angle>=math.radians(tuning.roundabout_visual_exit_min_turn_deg))
            gap=self.last_path_observation is None or not 0<now-self.last_path_observation<=tuning.roundabout_path_max_gap_seconds
            if not departure or gap:
                self.exit_observed_since=None
            self.last_path_observation=now
            if departure:
                if self.exit_observed_since is None:self.exit_observed_since=now
                if now-self.exit_observed_since>=tuning.roundabout_observed_exit_seconds:
                    self._phase("EXIT",now)
                    self.route_status="measured_progress_observed_departure"
            return
        good=bool(path.valid and path.route_locked)
        if self.phase=="ENTRY":
            good=good and path.route_observed and not path.rescue and getattr(self,"entry_dash_proven",False)
            if tuning.roundabout_entry_commit_enabled:
                turn=self.measured_turn.angle if self.measured_turn.fresh(now,tuning) else self.left_yaw
                good=good and turn>=max(tuning.roundabout_entry_min_yaw_rad,math.radians(tuning.roundabout_entry_acquire_yaw_deg))
        else:
            # Fork/connector frames cannot pre-fill the stable EXIT counter.
            # Require several actual unbranched observations after guidance.
            good=good and path.route_observed and not path.rescue and path.branch_rows==0 and path.near_gap_ratio==0 and path.exit_boundary is None and abs(path.near_error-path.mid_error)<=tuning.roundabout_path_agreement
        errors=(path.near_error,path.mid_error)
        gap=self.last_path_observation is None or not 0 < now-self.last_path_observation <= tuning.roundabout_path_max_gap_seconds
        jump=self.last_path_errors is not None and max(abs(a-b) for a,b in zip(errors,self.last_path_errors))>tuning.roundabout_entry_path_delta
        short_missing=(not good and not path.valid and self.last_good_path_at is not None
                       and 0<now-self.last_good_path_at<=tuning.roundabout_path_dropout_seconds)
        if short_missing:
            self.route_status="short_observation_dropout"
            return  # no new streak, no expiry renewal, no phase transition
        if not good or (gap and (self.last_good_path_at is None or now-self.last_good_path_at>tuning.roundabout_path_dropout_seconds)) or jump:
            self.path_streak=0
            self.path_stable_since=None
        self.last_path_observation=now
        self.last_path_errors=errors if good else None
        if good:
            self.last_good_path_at=now
            if self.path_stable_since is None:
                self.path_stable_since=now
            self.path_streak+=1
        self.branch_acquired|=bool(good and (path.route_observed or self.phase=="EXIT"))
        if self.path_streak<tuning.roundabout_path_confirm_frames or not self.branch_acquired:
            self.route_status="waiting_continuous_near_mid_route" if self.phase=="ENTRY" else "waiting_exit_route"
            return
        if self.phase=="ENTRY":
            turn_progress=self.measured_turn.angle if tuning.roundabout_heading_enabled and self.measured_turn.fresh(now,tuning) else self.left_yaw
            if (now-self.phase_at>=tuning.roundabout_entry_min_seconds
                    and self.phase_distance>=tuning.roundabout_entry_distance_m
                    and turn_progress>=tuning.roundabout_entry_min_yaw_rad
                    and now-self.path_stable_since>=tuning.roundabout_entry_stable_seconds):
                self.ring_route_acquired=True
                self._phase("FOLLOW",now)
        elif (self.phase_distance>=tuning.roundabout_exit_distance_m and not path.rescue
              and path.branch_rows==0 and path.near_gap_ratio==0
              and abs(path.near_error-path.mid_error)<=tuning.roundabout_path_agreement):
            self._release_ring(now,tuning,"visual_exit")

    def motion_override(self,now,tuning,pose=None,path=None,entry_branch_visible=False,entry_preview_visible=False):
        if self.phase=="FINISH_RUN" and (not self.course.finish_allowed or not self.finish_authorized):
            self.fault="finish_without_ordered_receipts"
            return 0.,0.,"unauthorized_finish"
        turn_progress=self.measured_turn.angle if tuning.roundabout_heading_enabled and self.measured_turn.fresh(now,tuning) else self.left_yaw
        establish=turn_progress<tuning.roundabout_entry_min_yaw_rad or ((tuning.roundabout_entry_commit_enabled or not self.branch_acquired) and turn_progress<math.radians(tuning.roundabout_entry_acquire_yaw_deg))
        if self.phase=="ENTRY":
            visual = bool(path is not None and path.valid and path.route_locked
                          and path.route_observed and not path.rescue and not path.handoff
                          and self.entry_dash_proven)
            speed = min(tuning.fixed_speed_m_s, tuning.search_recovery_speed_m_s)
            if getattr(self,"entry_follow_only",False):
                # The VV fork was latched while the car was already turning hard
                # left into the ring curve. Ordinary tracking owns steering: no
                # second blind ramp (over-rotation) and no forced left search
                # oscillation. The bounded ENTRY contract still has to confirm
                # from measured turn/travel/stable route, and the acquire
                # timeout still releases the task if it cannot.
                if now-self.phase_at>=tuning.roundabout_entry_acquire_max_seconds:
                    self._release_ring(now,tuning,"entry_no_route_abort")
                    return 0.,0.,"roundabout_entry_release"
                self.route_status="entry_follow_existing_left_curve"
                return None
            if self.entry_visual_tracking:
                if visual:
                    self.entry_lost_at = None
                    return None
                if self.entry_lost_at is None:
                    self.entry_lost_at = now
                if now - self.entry_lost_at >= tuning.roundabout_path_dropout_seconds:
                    self._release_ring(now, tuning, "entry_tracking_lost")
                    return 0., 0., "roundabout_entry_release"
                return speed, min(tuning.roundabout_search_turn_rad_s, tuning.max_turn_rad_s), "roundabout_left_acquire"
            probe_age = now - self.phase_at
            if probe_age >= tuning.roundabout_entry_acquire_max_seconds:
                self._release_ring(now,tuning,"entry_no_route_abort")
                return 0.,0.,"roundabout_entry_release"
            if probe_age >= tuning.ring_entry_probe_seconds:
                extension = min(.25, tuning.roundabout_path_dropout_seconds)
                pending = visual or entry_branch_visible or entry_preview_visible
                # The diverging branch is only visible for a few frames while
                # the car ramps at 1.2 rad/s; after it leaves the frame the
                # pre-turn guide no longer describes this camera pose. Once the
                # VV dash was proven at ENTRY start, keep the turn bounded by
                # the commit angle instead of dropping the whole ring task at
                # the first evidence-free frame. Still a turn bound, not a
                # timer: the 60 deg max_turn_deg check below still applies.
                committed_hold=(bool(tuning.roundabout_entry_commit_enabled)
                                and bool(self.entry_dash_proven)
                                and turn_progress<math.radians(tuning.roundabout_entry_acquire_yaw_deg))
                if not pending and committed_hold:
                    pending = True
                    self.route_status = "entry_probe_hold_committed_turn"
                max_age = tuning.ring_entry_probe_seconds + extension
                turn_limited = False
                if tuning.ring_entry_probe_extend_enabled:
                    # Evidence-gated only: extend while the current frame still
                    # shows the diverging left branch or a usable ring route.
                    # Never a fixed longer blind turn.
                    max_age = max(max_age, tuning.ring_entry_probe_max_seconds)
                    if (not visual and pending
                            and turn_progress >= math.radians(tuning.ring_entry_probe_max_turn_deg)):
                        pending = False
                        turn_limited = True
                        self.route_status = "entry_probe_turn_limit"
                # Real current guidance can finish the existing acquisition
                # contract; it never extends blind probing or marks completion.
                if visual or entry_preview_visible:
                    max_age=tuning.roundabout_entry_acquire_max_seconds
                if not pending or probe_age >= max_age:
                    if turn_limited and probe_age < max_age:
                        reason = "entry_probe_turn_limit"
                    else:
                        reason = "entry_confirm_timeout" if self.entry_probe_extended else "entry_probe_no_route"
                    # Committed left probe: the VV fork AND the entry turn are
                    # already proven. Hand control back to ordinary line
                    # tracking and let the bounded ENTRY/FOLLOW contract
                    # (measured turn + travel + stable route) confirm, instead
                    # of throwing the whole ring task away at the 0.5s probe
                    # deadline. The task timeouts in observe() still bound it.
                    if (tuning.roundabout_entry_commit_enabled and self.entry_dash_proven
                            and turn_progress >= tuning.roundabout_entry_min_yaw_rad):
                        self.entry_visual_tracking = True
                        self.entry_lost_at = None
                        self.entry_probe_extended = False
                        self.route_status = "entry_commit_follow"
                        return None
                    self._release_ring(now, tuning, reason)
                    return 0., 0., "roundabout_entry_release"
                self.entry_probe_extended = True
            if self.entry_probe_extended:
                self.route_status = "entry_confirm_extension" if visual else "entry_left_branch_route_rejected"
            elif visual:
                self.route_status = "entry_confirming_route"
            elif entry_branch_visible:
                self.route_status = "entry_left_branch_route_rejected"
            else:
                self.route_status = "entry_left_branch_not_confirmed"
            if visual:
                errors = (path.near_error, path.mid_error)
                continuous = (self.entry_visual_at is not None
                              and 0 < now - self.entry_visual_at <= tuning.roundabout_path_max_gap_seconds
                              and max(abs(a-b) for a, b in zip(errors, self.entry_visual_errors))
                              <= tuning.roundabout_entry_path_delta)
                self.entry_visual_frames = self.entry_visual_frames + 1 if continuous else 1
                self.entry_visual_at, self.entry_visual_errors = now, errors
                if self.entry_visual_frames >= max(2, tuning.roundabout_path_confirm_frames):
                    self.entry_visual_tracking = True
                return None
            else:
                self.entry_visual_frames = 0
                self.entry_visual_at = None
            return speed, min(tuning.roundabout_entry_turn_rad_s, tuning.max_turn_rad_s), "roundabout_left_acquire"
        if self.phase in ("CW_STOP","FINISHED"):
            return 0.,0.,"crosswalk_stop" if self.phase=="CW_STOP" else "finished"
        if self.phase=="CW_CLEAR":
            return None  # zebra cooldown is NOT blind straight driving
        if self.phase not in ("CW_APPROACH","CW_CLEAR","FINISH_RUN"):
            return None
        angular=0.
        if self.heading_target is not None and pose is not None:
            error=(self.heading_target-pose[2]+math.pi)%(2*math.pi)-math.pi
            angular=float(np.clip(tuning.crosswalk_heading_gain*error,-tuning.max_turn_rad_s,tuning.max_turn_rad_s))
        speed=tuning.fixed_speed_m_s
        if self.phase=="CW_CLEAR" and tuning.crosswalk_clear_speed_m_s>0:
            speed=tuning.crosswalk_clear_speed_m_s
        return speed,angular,{"CW_APPROACH":"crosswalk_approach","CW_CLEAR":"crosswalk_clear","FINISH_RUN":"finish_pass"}[self.phase]

    def follow_boost_allowed(self,path,now,tuning):
        return (self.phase=="FOLLOW" and self.branch_acquired and path.valid and path.route_observed
                and not path.rescue and path.confidence>=tuning.black_min_confidence
                and abs(path.near_error-path.mid_error)<=tuning.roundabout_path_agreement
                and now-self.phase_at>=tuning.roundabout_follow_boost_delay_seconds
                and self.follow_stable_since is not None
                and now-self.follow_stable_since>=tuning.roundabout_follow_boost_delay_seconds
                and self.measured_turn.fresh(now,tuning)
                and self.measured_turn.angle>=math.radians(tuning.roundabout_follow_boost_min_turn_deg))

    def entry_turn_committed(self,now,tuning):
        """True once the ENTRY left probe has actually turned the car enough.

        The remembered pre-turn guide cannot describe the post-turn camera
        pose, so entry route ownership may only switch to the newly seen line
        after this many radians of real/commanded left turn. Bounded by the
        ENTRY task timeouts; this is evidence of the committed maneuver, never
        an exit or ring-count receipt.
        """
        if self.phase!="ENTRY":
            return False
        progress=(self.measured_turn.angle
                  if tuning.roundabout_heading_enabled and self.measured_turn.fresh(now,tuning)
                  else self.left_yaw)
        return progress>=tuning.roundabout_entry_min_yaw_rad

    def entry_search_active(self,now,tuning):
        """After a failed left probe, keep searching LEFT immediately.

        The old flow reset to a (0,0) task command, drove straight for the
        loss hold and only then started a weak default search, which carried
        the car past the ring mouth. This window only changes the search
        direction/source; it never confirms a route, extends the ring task or
        changes speed/task receipts.
        """
        return (bool(tuning.roundabout_enabled) and self.phase=="SEEK"
                and 0<=now<self.entry_search_until)

    def post_exit_guard_active(self,now,tuning):
        """Bounded anti-coil-back window armed ONLY by a real visual_exit.

        The exit's left/return branch can attract ordinary tracking right after
        the exit; during this window a large left command is limited while
        right corrections stay free. Never armed by failed entries, time
        fallbacks or unconfirmed exits.
        """
        return (bool(tuning.roundabout_post_exit_guard_enabled)
                and self.phase=="SEEK_CROSSWALK"
                and 0<=now<self.post_exit_until)

    def exit_search_turn(self,path,now,tuning,heading):
        """Only a brief measured-heading bridge if exit has NO usable path.

        Valid fresh vision always wins. This cannot renew the controller's
        localization budget, survive a pause, or outlive heading freshness.
        """
        if (path.valid or self.phase!="SEEK_CROSSWALK" or now>=self.yaw_exit_recovery_until
                or self.yaw_exit_heading is None or heading is None):
            return None
        source,yaw,stamp=heading
        if source!=self.yaw_exit_heading[0] or not 0<=now-stamp<=tuning.roundabout_heading_timeout_seconds:
            return None
        error=(self.yaw_exit_heading[1]-yaw+math.pi)%(2*math.pi)-math.pi
        return float(np.clip(error*tuning.roundabout_yaw_exit_heading_gain,-tuning.max_turn_rad_s,tuning.max_turn_rad_s))


class PathSelector:
    """Immediate fallback, confirmed black return, short angular handoff."""
    def __init__(self):
        self.source = "none"
        self.black_streak = 0
        self.last_error = 0.0
        self.transition_from = 0.0
        self.transition_at = -math.inf
        self.last_observed_error = None
        self.jump_candidate = None
        self.jump_streak = 0

    def select(self, black, road, now, tuning):
        black_ok = black_usable(black, tuning)
        road_ok = bool(tuning.contour_enabled and road.valid)
        self.black_streak = self.black_streak + 1 if black_ok else 0
        if black_ok and (black.rescue or self.source != "road" or not road_ok or self.black_streak >= tuning.black_return_frames):
            estimate, source = black, "black"
        elif road_ok:
            estimate, source = road, "road"
        else:
            return PathEstimate(False, reason=f"no_path:black={black.reason};road={road.reason}"), "none"
        if (source == "black" and self.last_observed_error is not None
                and abs(estimate.error-self.last_observed_error) > tuning.path_jump_error
                and estimate.error*self.last_observed_error < 0 and not estimate.route_locked):
            self.jump_streak = self.jump_streak+1 if self.jump_candidate is not None and abs(estimate.error-self.jump_candidate) < .20 else 1
            self.jump_candidate = estimate.error
            if self.jump_streak < tuning.path_jump_confirm_frames:
                return PathEstimate(False, reason="path_jump_confirm"), "none"
        self.jump_candidate, self.jump_streak = None, 0
        self.last_observed_error = estimate.error
        if source != self.source:
            self.transition_from = self.last_error
            self.transition_at = now if self.source != "none" and not (estimate.rescue or estimate.route_locked) else -math.inf
            self.source = source
        ratio = 1.0 if tuning.handoff_seconds <= 0 else min(1., max(0., (now-self.transition_at)/tuning.handoff_seconds))
        # Convex blend: always inside the OLD OUTPUT and CURRENT target.
        # Never add a fixed source delta to a changing new error (V2 overshot).
        if estimate.rescue:
            ratio = 1.
            self.transition_at = -math.inf
        error = (1-ratio)*self.transition_from+ratio*estimate.error
        self.last_error = error
        return replace(estimate, error=error, source=source, handoff=ratio < 1.), source


class RingCandidateSearch:
    """Short LEFT search permission from measured diverging entry geometry only."""
    def __init__(self):
        self.until = -math.inf

    def update(self, cue, path, phase, now, tuning, allowed=True):
        if not allowed or phase != "SEEK":
            self.until = -math.inf
            return False
        entry = cue.branch
        qualified = (cue.valid and cue.blocks >= tuning.vv_dash_min_blocks
                     and entry.valid and entry.route_observed)
        if qualified:
            self.until = now+tuning.ring_candidate_hold_seconds
        elif path.valid and path.route_observed and not path.rescue:
            self.until = -math.inf
        return not path.valid and now < self.until


class CornerExitGuard:
    """Three fresh centered near/mid observations clear only stale PD."""
    def __init__(self):
        self.streak=0
        self.last_at=None

    def observe(self,path,controller,now,tuning,allowed=True):
        fresh=self.last_at is None or 0<now-self.last_at<=tuning.roundabout_path_max_gap_seconds
        centered=(allowed and path.valid and path.route_observed and not path.rescue and not path.handoff
                  and max(abs(path.near_error),abs(path.mid_error),abs(path.error))<=tuning.corner_exit_error)
        self.streak=(self.streak+1 if fresh else 1) if centered else 0
        self.last_at=now
        if self.streak==tuning.corner_exit_confirm_frames:
            controller.reset_error()  # preserve actual previous speed/turn and smooth unwind


class SearchSideMemory:
    """Remember which side the line was last clearly seen on.

    On a lost path the controller otherwise freezes the last CURVE turn, which
    can point away from a line that reappeared on the opposite side just before
    dropout (e.g. a hairpin/S reversal). This is direction evidence only: it
    never confirms a path, renews recovery budgets or changes speed.
    """
    def __init__(self,window=.25,min_near=.30):
        self.window=window
        self.min_near=min_near
        self.side=0
        self.at=-math.inf

    def update(self,path,now):
        if (path.valid and not path.handoff and not path.rescue
                and abs(path.near_error)>=self.min_near
                and path.near_error*path.mid_error>0):
            self.side=1 if path.near_error<0 else -1
            self.at=now
            return None
        if (not path.valid and self.side and 0<=now-self.at<=self.window):
            return self.side
        return None


class ApproachMainRecovery:
    """Main-route recovery before entry; never authorizes a blind left probe."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.last_main_at=None
        self.turn=0.
        self.missing_since=None
        self.active=False
        self.good_frames=0
        self.released_at=None
        self.reason="inactive"

    @staticmethod
    def trusted_main(path):
        return (path.valid and path.source=="black" and path.reason=="approach_main_dash"
                and path.route_observed and not path.rescue and not path.handoff)

    def observe(self,path,phase,now,tuning):
        if not tuning.ring_approach_handoff_enabled or phase not in ("SEEK","APPROACH"):
            self.reset()
            return False
        if phase=="APPROACH":
            self.released_at=None
            if self.trusted_main(path):
                self.last_main_at=now
                # Geometry of this main route, never a previous search command.
                self.turn=float(np.clip(-tuning.steering_gain*path.error,
                                        -tuning.ring_dash_recovery_turn_rad_s,
                                        tuning.ring_dash_recovery_turn_rad_s))
                self.missing_since=None
                self.active=False
                self.reason="tracking_main"
                return False
            if self.missing_since is None:
                self.missing_since=now
            self.active=True
            self.good_frames=0
            expired=now-self.missing_since>=tuning.ring_approach_main_hold_seconds
            self.reason="main_lost_release" if expired else "main_gap_bridge"
            return expired
        fresh=(path.valid and path.route_observed and not path.rescue and not path.handoff)
        if self.reason=="handoff_expired" and fresh:
            self.reset()
        if self.active:
            if self.released_at is None:
                self.released_at=now
            if now-self.released_at>=tuning.ring_approach_main_hold_seconds:
                last_main_turn=self.turn
                self.reset()
                self.turn=last_main_turn  # direction only; no renewed visual timestamp
                self.reason="handoff_expired"
                return False
            self.good_frames=self.good_frames+1 if fresh else 0
            if self.good_frames>=tuning.reacquire_confirm_frames:
                self.reset()
        return False

    def correction(self,now,tuning):
        if self.last_main_at is None:
            return 0.
        age=now-self.last_main_at
        if not 0<=age<tuning.ring_approach_main_hold_seconds:
            return 0.
        return self.turn*(1.-age/tuning.ring_approach_main_hold_seconds)


class PreLossBendControl:
    """Current near/mid/far evidence only; no lost-line search changes."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.prebrake=False
        self.reversal=False
        self.side=0
        self.frames=0
        self.at=None

    def observe(self,path,now,tuning,allowed):
        trusted=(allowed and tuning.pre_loss_bend_enabled and path.valid
                 and path.source=="black" and path.route_observed
                 and not path.rescue and not path.handoff
                 and path.confidence>=tuning.corner_full_confidence)
        if not trusted:
            self.reset()
            return
        ys=path.points[:,1] if path.points is not None else ()
        visible=len(ys)>=3 and min(ys)<=.55*max(ys)
        self.prebrake=bool(visible and abs(path.far_error)>=tuning.corner_start_error
                           and abs(path.far_error-path.mid_error)>=.15
                           and path.far_error*path.mid_error>0)
        curved=(abs(path.mid_error-path.near_error)>=.12
                or abs(path.far_error-path.mid_error)>=.15)
        side=(-1 if path.near_error>0 else 1) if (curved and abs(path.near_error)>=.15
                 and path.near_error*path.mid_error>0) else 0
        consecutive=(self.at is not None and 0<now-self.at<=tuning.roundabout_path_max_gap_seconds)
        self.frames=self.frames+1 if side and side==self.side and consecutive else int(bool(side))
        self.side,self.at=side,now
        self.reversal=self.frames>=2

    def unwind(self,previous,target,issued,dt,tuning):
        # Spend time braking the old turn before building the opposite turn;
        # only strong consecutive current curve geometry permits the crossing.
        if not self.reversal or previous*target>=0 or target*self.side<=0:
            return issued
        rate=max(tuning.unwind_angular_accel_rad_s2,tuning.corner_angular_accel_rad_s2)
        remaining=dt-abs(previous)/rate
        if remaining<=0:
            return issued
        return float(np.clip(np.sign(target)*min(abs(target),
            tuning.corner_angular_accel_rad_s2*remaining),-tuning.max_turn_rad_s,tuning.max_turn_rad_s))


class FixedSpeedController:
    """Fixed cruise, explicit bounded active recovery, no automatic stop/go."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.recovery_settle_until = -math.inf
        self.last_valid_at = None
        self.last_good_turn = 0.
        self.last_time = None
        self.last_command = (0., 0.)
        self.loss_command = None
        self.loss_started_at = None
        self.loss_distance = 0.
        self.reacquire_streak = 0
        self.last_curve_turn = 0.
        self.last_curve_at = -math.inf
        self.search_turn_goal = 0.
        self._clear_black_guidance()
        self.fault_latched = False
        self.fault_reason = ""
        self.degraded = False
        self.corner_strength = 0.
        self.raw_angular = 0.
        self.reset_error()

    def _clear_black_guidance(self):
        self.black_side = 0
        self.black_side_candidate = 0
        self.black_side_frames = 0
        self.black_side_at = -math.inf
        self.bend_frames = 0
        self.bend_clear_frames = 0
        self.bend_slow = False
        self.far_bend_visible = False
        self.straight_limited = False
        self.loss_black_guided = False

    def _observe_black_guidance(self, path, now, tuning):
        reliable = (path.valid and path.source == "black" and not path.rescue
                    and not path.handoff and path.confidence >= tuning.rescue_corner_confidence)
        side = 0
        if reliable and abs(path.near_error) >= .08 and path.near_error * path.mid_error > 0:
            side = -1 if path.near_error > 0 else 1
        if reliable:
            self.black_side_frames = self.black_side_frames + 1 if side == self.black_side_candidate else 1
            self.black_side_candidate = side
            if self.black_side_frames >= 2:
                self.black_side, self.black_side_at = side, now
        else:
            # A near-edge fragment can corroborate the immediately preceding
            # multi-row observation, but cannot establish a direction alone.
            edge_side = -1 if path.near_error > 0 else 1
            if (self.bend_slow and path.valid and path.source == "black"
                and path.rescue and abs(path.near_error) >= .55
                and self.black_side_frames > 0 and edge_side == self.black_side_candidate):
                self.black_side, self.black_side_at = edge_side, now
                if self.loss_started_at is not None:
                    self.search_turn_goal = edge_side * tuning.search_turn_rad_s
                    self.loss_black_guided = True
            self.black_side_frames = 0

        # A growing mid-field offset is visible before the near point leaves the center.
        bend = (reliable and abs(path.mid_error) >= tuning.corner_start_error
                and abs(path.mid_error - path.near_error) >= .14)
        ys = path.points[:, 1] if reliable and path.route_observed and path.points is not None else ()
        far_visible = len(ys) >= 3 and min(ys) <= .55 * max(ys)
        self.far_bend_visible = (far_visible and abs(path.far_error) >= tuning.corner_start_error
                                 and abs(path.far_error - path.mid_error) >= .15)
        bend = bend or self.far_bend_visible
        self.bend_frames = self.bend_frames + 1 if bend else 0
        if self.bend_frames >= 2:
            self.bend_slow = True
        reliable_road = (path.valid and path.source == "road" and path.route_observed
                         and not path.single_edge and not path.handoff and not path.rescue)
        clear = ((reliable or reliable_road) and not self.far_bend_visible and abs(path.near_error) <= tuning.corner_exit_error
                 and abs(path.mid_error) <= tuning.corner_exit_error)
        self.bend_clear_frames = self.bend_clear_frames + 1 if clear else 0
        if self.bend_clear_frames >= tuning.corner_exit_confirm_frames:
            self.bend_slow = False

    def reset_error(self):
        """Clear PD only; never manufacture a cruise restart."""
        self.filtered_error = None
        self.previous_source = ""

    def loss_age(self, now):
        return 0. if self.loss_started_at is None else max(0., now-self.loss_started_at)

    @staticmethod
    def _approach(previous, target, delta):
        return previous+float(np.clip(target-previous, -delta, delta))

    def _steer(self, path, now, tuning, dt, recovering=False, straight=False):
        magnitude = abs(path.error)
        blend = float(np.clip((magnitude-tuning.corner_start_error) /
                              (tuning.corner_full_error-tuning.corner_start_error), 0., 1.))
        self.corner_strength = 0. if straight else blend*blend*(3-2*blend)
        # A lone weak edge remains usable, but no longer commands full sharp
        # turn authority solely because it happens to be near the image edge.
        if path.rescue:
            self.corner_strength *= min(1., path.confidence/tuning.rescue_corner_confidence)
        else:
            # 急弯权限按置信度收放。低置信度的大误差是“画面在两块黑结构之间跳”，
            # 不是真急弯；旧写法不看置信度，于是观测跳一次、满权限甩一次，
            # 出弯进直道后表现成持续抖动（实测 switches/reversals 每秒 1.4 次）。
            self.corner_strength *= float(np.clip(
                (path.confidence-tuning.corner_min_confidence) /
                max(1e-6, tuning.corner_full_confidence-tuning.corner_min_confidence), 0., 1.))
        # 急弯时保留一部分误差滤波。旧写法 alpha 升到 1.0（完全不滤波），
        # 等于“越急弯越不滤波”，与抑制抖动正好相反。
        alpha_ceiling = float(np.clip(tuning.corner_filter_alpha_ceiling,
                                      tuning.error_filter_alpha, 1.))
        alpha = tuning.error_filter_alpha + (
            alpha_ceiling-tuning.error_filter_alpha) * self.corner_strength
        reset_pd = self.filtered_error is None or recovering or path.source != self.previous_source
        filtered = path.error if reset_pd or path.rescue else alpha*path.error+(1-alpha)*self.filtered_error
        derivative = 0. if reset_pd or path.rescue or dt <= 0 or path.handoff else float(np.clip(
            (filtered-self.filtered_error)/dt, -tuning.max_error_derivative, tuning.max_error_derivative))
        self.filtered_error, self.previous_source = filtered, path.source
        steering_error = math.copysign(max(0., abs(filtered)-.04), filtered) if straight else filtered
        if straight and steering_error == 0.:
            derivative = 0.
        normal = tuning.steering_gain*steering_error
        corner = math.copysign(tuning.max_turn_rad_s, filtered) if filtered else 0.
        self.raw_angular = -((1-self.corner_strength)*normal+self.corner_strength*corner+tuning.steering_kd*derivative)
        limit = min(tuning.max_turn_rad_s, .55) if straight else tuning.max_turn_rad_s
        return float(np.clip(self.raw_angular, -limit, limit))

    def _fault(self, reason, now):
        self.fault_latched, self.fault_reason = True, reason
        self.last_command, self.last_time = (0., 0.), now
        self.raw_angular = 0.
        self.reset_error()
        return 0., 0., "localization_fault_latched"

    def task_command(self, linear, angular, now, tuning, immediate_stop=False, left_only=False):
        """Explicit zebra/finish heading guidance, never an implicit speed cap."""
        elapsed=1/30 if self.last_time is None else max(0.,now-self.last_time)
        dt=min(.1,elapsed)
        if immediate_stop:
            linear=angular=0.
        else:
            linear=self._approach(self.last_command[0],linear,tuning.linear_accel_m_s2*dt)
            angular=self._approach(self.last_command[1],angular,tuning.unwind_angular_accel_rad_s2*dt)
            if left_only:
                angular=max(0.,angular)  # cancel stale RIGHT output at entry
        self.last_command,self.last_time=(linear,angular),now
        # A task heading is current navigation evidence, NOT a black-line
        # detection. Resume a bounded visual search from the end of guidance.
        self._clear_black_guidance()
        self.last_valid_at=now
        self.loss_started_at,self.loss_distance,self.loss_command=None,0.,None
        self.reacquire_streak=0
        self.last_good_turn=angular
        self.last_curve_at=-math.inf
        self.raw_angular=angular
        self.corner_strength=0.
        self.reset_error()
        return linear,angular

    def command(self, path, now, tuning, search_direction=None, search_heading_turn=None, ordinary_guidance=False):
        if not tuning.enabled:
            self.reset()
            return 0., 0., "disabled"
        if self.fault_latched:
            return 0., 0., "localization_fault_latched"
        elapsed = max(0., now-self.last_time) if self.last_time is not None else 1/30
        self.degraded=False
        self.straight_limited = False
        dt = min(.1, elapsed)
        recovering = self.loss_started_at is not None
        if recovering:
            # Count real issued travel and elapsed time, including brief valid
            # flickers. A single line flash cannot renew either budget.
            self.loss_distance += abs(self.last_command[0])*elapsed

        ordinary_guidance = ordinary_guidance and search_direction is None and search_heading_turn is None
        if ordinary_guidance:
            self._observe_black_guidance(path, now, tuning)
        else:
            self._clear_black_guidance()
        black_side = self.black_side if now - self.black_side_at <= .5 else 0
        if path.valid:
            # Weak one-band rescue may steer briefly, but never renew recovery budgets.
            observed = not path.rescue and not path.handoff and path.confidence >= tuning.black_min_confidence
            eligible = observed if tuning.bounded_recovery_enabled else True
            self.reacquire_streak = (self.reacquire_streak+1 if eligible else 0) if recovering else 0
            confirmed = not recovering or self.reacquire_streak >= tuning.reacquire_confirm_frames
            if confirmed:
                if recovering:
                    self.recovery_settle_until = now+.35
                self.last_valid_at = now
                self.loss_started_at, self.loss_distance = None, 0.
                self.loss_command = None
                mode, linear = "fixed_speed", tuning.fixed_speed_m_s
            else:
                mode = "reacquire_confirm"
                linear = tuning.fixed_speed_m_s if tuning.maintain_cruise_during_search else min(self.loss_command[0], tuning.fixed_speed_m_s)
            straight = (ordinary_guidance and not self.far_bend_visible
                        and observed and path.source == "black"
                        and path.route_observed
                        and max(path.near_error, path.mid_error, path.far_error)
                        - min(path.near_error, path.mid_error, path.far_error) <= .18)
            self.straight_limited = bool(straight)
            steering_path = path
            # Give current mid/far geometry more weight before the near
            # point reaches the edge, without accelerating from a lone far point.
            if (ordinary_guidance and self.bend_slow and not recovering
                and observed and path.source == "black" and path.route_observed
                and path.mid_error * path.far_error > 0
                and abs(path.mid_error) >= .08 and abs(path.far_error) >= .25):
                crosses_center = path.near_error * path.mid_error < 0
                if crosses_center or self.far_bend_visible:
                    preview_error = .25*path.near_error + .55*path.mid_error + .20*path.far_error
                    if preview_error * path.mid_error > 0:
                        steering_path = replace(path, error=preview_error, handoff=True)
            angular = self._steer(steering_path, now, tuning, elapsed, recovering, straight=straight)
            # Current measured geometry can correct direction immediately without
            # making it a confirmed route or restarting time/distance budgets.
            if tuning.bounded_recovery_enabled and recovering and eligible and (
                not ordinary_guidance or (self.black_side_frames >= 2 and black_side * angular > 0)
            ):
                self.search_turn_goal = (black_side * tuning.search_turn_rad_s if black_side else angular)
            # A real new observation may correct the search DIRECTION at
            # once; only confirmed consecutive observations renew budgets.
            if (confirmed or not tuning.bounded_recovery_enabled) and not (
                ordinary_guidance and (path.rescue or path.handoff)
            ):
                self.last_good_turn = angular
                if tuning.bounded_recovery_enabled and path.route_observed and abs(path.near_error) < .12 and abs(path.mid_error) < .18 and not path.rescue:
                    self.last_curve_at = -math.inf
                    self.last_curve_turn = 0.
            if (confirmed or not tuning.bounded_recovery_enabled) and (
                abs(path.error) >= tuning.corner_start_error or path.rescue
            ) and not (ordinary_guidance and (path.rescue or path.handoff)):
                self.last_curve_turn, self.last_curve_at = angular, now
                if recovering and not ordinary_guidance:
                    self.search_turn_goal = angular
        elif self.last_valid_at is None:
            self.last_time, self.last_command = now, (0., 0.)
            return 0., 0., "waiting_for_path"
        else:
            self.reacquire_streak = 0
            if not recovering:
                self.loss_started_at = self.last_valid_at
                self.loss_distance = abs(self.last_command[0])*elapsed
                self.loss_command = self.last_command
                self.search_turn_goal = self.last_curve_turn if now-self.last_curve_at <= tuning.search_max_seconds else self.last_good_turn
            if not recovering:
                self.loss_black_guided = bool(black_side)
            if not recovering and black_side:
                self.search_turn_goal = black_side * tuning.search_turn_rad_s
            if search_direction is not None:
                self.search_turn_goal = math.copysign(tuning.roundabout_search_turn_rad_s, search_direction)
            age = self.loss_age(now)
            linear = tuning.fixed_speed_m_s if tuning.maintain_cruise_during_search else min(self.loss_command[0], tuning.fixed_speed_m_s)
            recent_curve = now-self.last_curve_at <= tuning.search_max_seconds
            # A confirmed sharp-turn direction starts active recovery right
            # away, instead of driving almost straight for another 0.8s.
            active = bool(tuning.search_enabled and (search_direction is not None or self.loss_black_guided or age >= tuning.loss_hold_seconds or
                          (recent_curve and abs(self.last_curve_turn) >= min(tuning.search_turn_rad_s,tuning.max_turn_rad_s)*.5)))
            if search_heading_turn is not None:
                angular=float(np.clip(search_heading_turn,-tuning.max_turn_rad_s,tuning.max_turn_rad_s))
                self.raw_angular=angular
                mode="yaw_exit_recovery"
            elif active:
                # Freeze the chosen episode direction; elapsed time alone
                # must not flip a right search into the default left turn.
                direction = self.search_turn_goal
                sign = math.copysign(1., direction) if abs(direction) > .05 else tuning.search_default_direction
                self.search_turn_goal = sign*max(abs(direction), tuning.search_turn_rad_s)
                angular = sign*min(tuning.max_turn_rad_s, max(tuning.search_turn_rad_s, abs(direction)))
                mode = "active_search"
                self.raw_angular = angular
            elif age < tuning.loss_hold_seconds:
                angular = float(np.clip(self.loss_command[1], -tuning.max_turn_rad_s, tuning.max_turn_rad_s))
                self.raw_angular = angular
                mode = "path_memory_bridge"
            else:
                return self._fault("search_disabled", now)

        # Ordinary recovery is bounded; explicit ring guidance keeps its own control.
        if tuning.bounded_recovery_enabled and (self.loss_started_at is not None or now < self.recovery_settle_until or path.rescue):
            linear = min(linear, tuning.search_recovery_speed_m_s)
            trusted_reacquire = (ordinary_guidance and path.valid and not path.rescue
                                 and self.black_side_frames >= 2 and black_side
                                 and self.black_side_candidate == black_side and angular * black_side > 0
                                 and self.last_command[0] <= tuning.search_recovery_speed_m_s
                                 + tuning.linear_accel_m_s2 * dt + 1e-9)
            if not trusted_reacquire:
                angular = float(np.clip(angular, -tuning.search_turn_rad_s, tuning.search_turn_rad_s))

        if self.loss_started_at is not None:
            soft_time=self.loss_age(now)>=tuning.search_max_seconds
            soft_distance=self.loss_distance>=tuning.search_max_distance_m
            if tuning.search_degraded_enabled:
                if self.loss_age(now)>=tuning.search_hard_max_seconds:
                    return self._fault("hard_time_limit",now)
                if self.loss_distance>=tuning.search_hard_max_distance_m:
                    return self._fault("hard_distance_limit",now)
                if soft_time or soft_distance:
                    self.degraded=True
                    linear=min(linear,tuning.search_degraded_speed_m_s)
                    if not path.valid and search_heading_turn is None:
                        angular=math.copysign(min(tuning.search_turn_rad_s,tuning.max_turn_rad_s),self.search_turn_goal or tuning.search_default_direction)
                        self.raw_angular=angular
                    mode="degraded_reacquire" if path.valid else "degraded_search"
            else:
                if soft_time:
                    return self._fault("time_limit", now)
                if soft_distance:
                    return self._fault("distance_limit", now)
        if ordinary_guidance and recovering and path.valid and self.loss_command is not None:
            prior_turn = self.loss_command[1]
            if prior_turn * angular < 0 and not (
                self.black_side_frames >= 2 and black_side * angular > 0
            ):
                angular = 0.
        if self.bend_slow:
            linear = min(linear, tuning.search_recovery_speed_m_s)
        elif (self.straight_limited and mode == "fixed_speed" and not recovering
              and now >= self.recovery_settle_until and not self.far_bend_visible
              and max(abs(path.near_error), abs(path.mid_error), abs(path.far_error)) <= .10):
            linear += min(.05, .08 * linear)
        previous = self.last_command
        linear_rate = tuning.linear_accel_m_s2
        if ordinary_guidance and self.bend_slow and linear < previous[0]:
            linear_rate *= 1.5
        linear = self._approach(previous[0], linear, linear_rate*dt)
        fast_turn = self.corner_strength > 0 or path.rescue or mode in ("active_search","degraded_search")
        rate = tuning.corner_angular_accel_rad_s2 if fast_turn else tuning.angular_accel_rad_s2
        # Unwind the OLD turn quickly, independently of how gently a new turn
        # should build. Crossing zero never spends leftover braking authority
        # accelerating into a new direction within the same frame.
        unwinding = abs(previous[1]) > 1e-6 and (previous[1]*angular <= 0 or abs(angular) < abs(previous[1]))
        if unwinding:
            brake_rate = max(rate, tuning.unwind_angular_accel_rad_s2)
            if previous[1]*angular < 0:
                reliable_opposite = (not ordinary_guidance and tuning.bounded_recovery_enabled and recovering
                    and path.valid and eligible and path.confidence >= tuning.rescue_corner_confidence
                    and abs(path.error) >= tuning.corner_start_error and path.near_error*path.error > 0)
                angular = 0. if reliable_opposite else self._approach(previous[1], 0., brake_rate*dt)
            else:
                angular = self._approach(previous[1], angular, brake_rate*dt)
        else:
            angular = self._approach(previous[1], angular, rate*dt)
        angular = float(np.clip(angular, -tuning.max_turn_rad_s, tuning.max_turn_rad_s))
        self.last_time, self.last_command = now, (linear, angular)
        return linear, angular, mode
