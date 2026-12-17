#!/usr/bin/env python3
"""Source-launched patrol; only the dedicated competition launch enables jumps."""
import os
import math
from dataclasses import replace
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np
import icn as base
from patrol_contour_runtime import (
    FixedSpeedController, CornerExitGuard, RingCandidateSearch, PathEstimate, PathSelector, PatrolFileWatcher,
    PatrolTuning, RoundaboutRouter, ExitRouteCommit, RingRouteMemory, observed_route,
    black_usable, road_centerline, road_masks, crop_patrol_frame, path_errors, detect_crosswalk,
    SearchSideMemory, CrosswalkPreview, ApproachMainRecovery, PreLossBendControl,
)

from patrol_dash_entry import DashObservation, detect_vv_dashes, detect_vv_dashes_compatible, match_entry_dashes, ApproachMainTracker, current_entry_branch, entry_preview_turn
from patrol_contour_line import (CornerObservation, CornerRingState, debug_draw,
                                 observe_blue_road, observe_corners)


class PatrolVision(base.CourseVision):
    """Share baseline masks/gate primitives, with separate ordered tasks."""
    def __init__(self):
        super().__init__()
        self.selector = PathSelector()
        self.ring_candidate_search = RingCandidateSearch()
        self.seed_x_ratio = None
        self.source = "none"
        self.last_debug = None
        self.previous_points = None
        self.previous_route_observed = False
        self.last_path_at = None
        self.last_black_at = None
        self.road_widths = None
        self.last_dual_at = None
        self.last_width_probe_at = -float("inf")
        self.black_estimate = PathEstimate(False, reason="not_processed")
        self.road_estimate = PathEstimate(False, reason="not_processed")
        self.preview_kind = "black"
        self.router = RoundaboutRouter()
        self.dash_observation = DashObservation()
        self.entry_ready = False
        self.entry_preview = None
        self.entry_sparse_sample = None
        self.entry_sparse_frames = 0
        self.entry_dash_anchor = None
        self.approach_dash_anchor = None
        self.approach_main_tracker = ApproachMainTracker()
        self.crosswalk_preview = CrosswalkPreview()
        self.entry_trigger = "none"
        self.exit_commit = ExitRouteCommit()
        self.ring_memory = RingRouteMemory()
        self.ring_phase = "SEEK"
        self.gate_tracked = False
        self.motion_command = (0., 0.)
        self.motion_pose = None
        self.motion_heading = None
        self.corner_state = CornerRingState()
        self.corner_observation = CornerObservation()
        self._last_contour_at = -1e9
        self._contour_cache = None
        self.contour_takeover_since = None
        self.contour_prior_width = None
        self.last_black_errors = None
        self.gate_score = 0.
        self.gate_chain_count=0
        self.gate_raw_count=0
        self.partial_gate=False
        self.gate_near = self.crosswalk_score = self.exit_solid_score = 0.

    def reset_course(self):
        self.reset_path()
        self.dash_observation = DashObservation()
        self.entry_trigger = "none"
        self.router = RoundaboutRouter()
        self.ring_memory.reset()
        self.ring_phase = "SEEK"
        self.motion_command, self.motion_pose = (0., 0.), None
        self.motion_heading=None

    def reset_path(self,preserve_approach=False):
        approach_anchor = getattr(self, "approach_dash_anchor", None) if preserve_approach else None
        self.approach_dash_anchor = approach_anchor
        if not preserve_approach:
            self.approach_main_tracker.reset()
            self.crosswalk_preview.reset()
        self.ring_candidate_search = RingCandidateSearch()
        self.dash_observation = DashObservation()
        self.entry_ready = False
        self.entry_preview = None
        self.entry_sparse_sample = None
        self.entry_sparse_frames = 0
        self.entry_dash_anchor = None
        self.exit_commit.reset()
        self.reset_tracking()
        self._last_good_band_x = [None for _ in base.LOOKAHEAD_Y_RATIOS]
        self.selector = PathSelector()
        self.seed_x_ratio = None
        self.previous_points = None
        self.previous_route_observed = False
        self.last_path_at = None
        self.last_black_at = None
        self.road_widths = None
        self.last_dual_at = None
        self.last_width_probe_at = -float("inf")
        self.source = "none"
        self.last_debug = None
        self.black_estimate = PathEstimate(False, reason="reset")
        self.road_estimate = PathEstimate(False, reason="reset")

    def _snapshot_if_missing(self, frame, dark, road, chosen, now, force=False):
        directory = getattr(self, "snapshot_directory", None)
        clock="_last_trigger_snapshot_at" if force else "_last_snapshot_at"
        if (chosen.valid and not force) or directory is None or now-getattr(self,clock,-float("inf")) < 5.:
            return
        worker = getattr(self,"_snapshot_worker",None)
        if worker is not None and worker.is_alive():
            return
        setattr(self,clock,now)
        slot = getattr(self,"_snapshot_slot",0) % 24
        self._snapshot_slot = slot+1
        raw = frame.copy()
        black_view = cv2.cvtColor(dark,cv2.COLOR_GRAY2BGR)
        points=self.dash_observation.main.points
        if points is not None:
            for x,y in points:
                cv2.circle(black_view,(int(round(x)),int(round(y))),3,(0,0,255),1)
        road_view = np.zeros_like(raw)
        if road.mask is not None:
            mask_height, mask_width = road.mask.shape
            if mask_width != raw.shape[1] or not 0 < mask_height <= raw.shape[0]:
                raise ValueError(f"unexpected road snapshot mask shape {road.mask.shape}")
            # road_centerline removes only the top rows of the processed frame.
            road_view[-mask_height:] = cv2.cvtColor(road.mask, cv2.COLOR_GRAY2BGR)
        canvas = np.hstack((raw,black_view,road_view))
        metadata = f"time={now:.3f} phase={self.router.phase} trigger={force} cue={self.dash_observation.reason} blocks={self.dash_observation.blocks} source={self.source} selected={chosen.reason} road={road.reason}"
        def write():
            try:
                directory.mkdir(parents=True,exist_ok=True)
                cv2.imwrite(str(directory/f"loss_{slot:02d}.jpg"),canvas)
                (directory/f"loss_{slot:02d}.txt").write_text(metadata,encoding="utf-8")
            except (OSError, cv2.error) as exc:
                print(f"VISION snapshot_failed={exc}",flush=True)
        self._snapshot_worker = threading.Thread(target=write,daemon=True)
        self._snapshot_worker.start()

    def estimate(self, frame, tuning, now, draw=False):
        self.stage_ms={}
        stage_at=time.perf_counter()
        release_before=self.router.release_serial
        if self.router.paused_at is not None and self.ring_memory.at is not None:
            # Operator pause freezes task-relative memory age too; the NEW
            # image still has to agree, so moving the car cannot mint a path.
            self.ring_memory.at+=max(0.,now-self.router.paused_at)
        navigation_serial=self.router.navigation_reset_serial
        self.router.apply_time_fallback(now,tuning)
        if navigation_serial!=self.router.navigation_reset_serial:
            self.reset_path()  # discard the old left-locked contour/template
            self.ring_memory.reset()
        navigation_serial=self.router.navigation_reset_serial
        if self.last_path_at is not None and now-self.last_path_at >= tuning.loss_hold_seconds:
            self.reset_path(preserve_approach=self.router.phase in ("SEEK","APPROACH"))
        work = cv2.resize(crop_patrol_frame(frame,tuning), (base.PROCESS_WIDTH, base.PROCESS_HEIGHT), interpolation=cv2.INTER_AREA)
        height, width = work.shape[:2]
        # Share masks across tracking and ordered ring/zebra tasks. Never run
        # depth or jump methods in the path estimator.
        if tuning.black_enabled or tuning.roundabout_enabled or tuning.crosswalk_enabled:
            dark, events, hsv, _blue = self._make_dark_mask(work)
        else:
            hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)
            dark = np.zeros((height, width), np.uint8)
            events = dark.copy()
        blue, _white = road_masks(hsv, tuning)
        corner_obs = None
        guard = cv2.dilate(blue, np.ones((3, 3), np.uint8))
        dark[guard > 0] = 0
        events[guard > 0] = 0
        self.stage_ms["mask_ms"]=(time.perf_counter()-stage_at)*1000
        stage_at=time.perf_counter()
        gate, self.gate_score = False, 0.
        self.gate_tracked=False
        self.gate_chain_count=0
        self.gate_raw_count=0
        self.partial_gate=False
        self.gate_near=self.crosswalk_score=self.exit_solid_score=0.
        self.entry_ready=False
        self.dash_observation=DashObservation()
        if self.router.detection_allowed(now,tuning):
            legacy=getattr(self,"_legacy_event_dark",None)
            if legacy is not None:
                legacy=legacy.copy();legacy[guard>0]=0
            self.dash_observation=detect_vv_dashes_compatible(events,_white,tuning,self.seed_x_ratio,legacy,self.router.phase == "ENTRY")
            cue=self.dash_observation
            self.gate_chain_count=cue.blocks
            self.gate_near=cue.near_ratio
            # 5's return branch is exit evidence, never reverse entry.
            gate=cue.valid and (cue.exit_branch.valid if self.router.phase=="FOLLOW" else True)
            self.gate_score=1. if gate else 0.
            self.entry_ready=cue.branch.valid
        self.entry_chain_n=self.dash_observation.blocks
        exit_solid=False
        if tuning.roundabout_enabled and self.router.phase=="FOLLOW" and not gate:
            solid,self.exit_solid_score,box=self._detect_roundabout_exit_solid(events)
            if solid and box is not None:
                x,y,cw,ch=box
                exit_solid=(self.exit_solid_score>=tuning.roundabout_exit_solid_score
                            and (x+.5*cw)/width<=tuning.roundabout_exit_left_max_ratio
                            and ch/height>=base.ROUNDABOUT_EXIT_SOLID_MIN_HEIGHT_RATIO
                            and y/height<=base.ROUNDABOUT_EXIT_SOLID_TOP_MAX_RATIO
                            and (y+ch)/height>=base.ROUNDABOUT_EXIT_SOLID_BOTTOM_MIN_RATIO)
        crosswalk=False
        self.crosswalk_diagnostics={"stripes":0,"good_rows":0}
        if tuning.crosswalk_enabled:
            # Diagnostic preview is independent of task permission. This raw
            # score must NEVER consume a zebra token before this lap's exit.
            visual_release=self.router.crosswalk_visual_release_allowed(now,tuning)
            if (tuning.crosswalk_independent_stop_enabled
                    or self.router.crosswalk_armed(now,tuning) or visual_release or draw):
                zebra_tuning=replace(tuning,crosswalk_min_stripes=max(tuning.crosswalk_min_stripes,tuning.crosswalk_visual_release_min_stripes)) if visual_release else tuning
                detected,self.crosswalk_score=detect_crosswalk(
                    events,hsv,zebra_tuning,self.crosswalk_diagnostics)
                self.router.observe_crosswalk_visual_release(detected,now,tuning)
                crosswalk=detected and (bool(tuning.crosswalk_independent_stop_enabled)
                                          or self.router.crosswalk_armed(now,tuning))
        preview_allowed=self.router.crosswalk_parking_block_reason(now,tuning)=="armed"
        preview_hit=False
        if (preview_allowed and tuning.crosswalk_preview_enabled
                and tuning.crosswalk_independent_stop_enabled):
            preview_tuning=replace(tuning,crosswalk_roi_top_ratio=tuning.crosswalk_preview_roi_top_ratio,
                                   crosswalk_roi_bottom_ratio=tuning.crosswalk_preview_roi_bottom_ratio)
            preview_hit,_=detect_crosswalk(events,hsv,preview_tuning)
        self.crosswalk_preview.observe(preview_hit,now,tuning,preview_allowed)
        cue = self.dash_observation
        if tuning.ring_approach_handoff_enabled and self.router.phase in ("SEEK","APPROACH"):
            branch=current_entry_branch(cue,self.approach_dash_anchor,now,width,height,tuning)
            self.entry_ready=branch is not None and branch.valid
            if self.entry_ready:
                cue.branch=branch
        if self.router.phase in ("SEEK", "APPROACH"):
            if cue.exit_branch.valid and not cue.branch.valid:
                self.approach_dash_anchor = None
            elif (cue.branch.valid and cue.branch.points is not None and len(cue.branch.points) >= 2
                  and (not tuning.ring_approach_handoff_enabled or self.entry_ready)):
                self.approach_dash_anchor = (now, cue.branch)
            elif (self.approach_dash_anchor is not None
                  and not 0 <= now-self.approach_dash_anchor[0] <= tuning.ring_entry_evidence_seconds):
                self.approach_dash_anchor = None
        self.router.observe(gate,self.gate_score,now,tuning,self.motion_command,self.motion_pose,
                            gate_near=self.gate_near,exit_solid=exit_solid,crosswalk=crosswalk,gate_tracked=self.gate_tracked,
                            heading=self.motion_heading,dash_cue=self.dash_observation,entry_ready=self.entry_ready)
        if navigation_serial!=self.router.navigation_reset_serial:
            self.reset_path()
            self.ring_memory.reset()
        if self.router.phase == "APPROACH":
            self.ring_memory.remember(self.dash_observation.branch, now)
        if self.router.phase=="ENTRY" and self.ring_phase!="ENTRY":
            cue=self.dash_observation
            entry=self.dash_observation.branch
            self.entry_trigger=self.router.entry_detection_reason
            # Keep a recent measured left branch through the control-phase
            # reset; its timestamp is not refreshed by a missing frame.
            approach_anchor = self.approach_dash_anchor
            entry_pixels_ready=self.entry_ready
            self.reset_path()
            self.entry_ready=entry_pixels_ready
            self.dash_observation=cue  # retain this fresh frame for diagnostics
            if entry.valid and entry.points is not None and len(entry.points) >= 2:
                self.entry_dash_anchor = (now, entry)
            elif approach_anchor is not None and 0 <= now-approach_anchor[0] <= tuning.ring_entry_evidence_seconds:
                self.entry_dash_anchor = approach_anchor
            if self.ring_memory.at is None or now - self.ring_memory.at > tuning.roundabout_route_memory_seconds:
                self.ring_memory.reset()
            if entry.valid and entry.route_observed:
                self.ring_memory.remember(entry, now)
            else:
                entry = self.ring_memory.path
            if entry is not None and entry.points is not None:
                self.previous_points=entry.points.copy()
                self.last_path_at=self.ring_memory.at
                self.seed_x_ratio=float(entry.points[np.argmax(entry.points[:,1]),0]/width)
        if not self.router.ring_tracking and self.router.phase != "APPROACH":
            self.ring_memory.reset()
        self.ring_phase=self.router.phase
        self.stage_ms["events_ms"]=(time.perf_counter()-stage_at)*1000
        stage_at=time.perf_counter()
        black = PathEstimate(False, reason="black_disabled")
        if tuning.black_enabled:
            if self.last_black_at is not None and now-self.last_black_at >= tuning.loss_hold_seconds:
                # Road observations must not keep an old BLACK template alive.
                self.reset_tracking()
                self._last_good_band_x = [None for _ in base.LOOKAHEAD_Y_RATIOS]
                self.last_black_at = None
            extracted = self._extract_line(work, dark, hsv, False, use_dynamic_offset=False)
            valid, error, confidence = extracted[:3]
            if valid:
                self.last_black_at = now
            band_x = extracted[8]
            points = np.array([(x, int(ratio * height)) for ratio, x in zip(base.LOOKAHEAD_Y_RATIOS, band_x) if x is not None], dtype=float).reshape(-1, 2)
            # Use the baseline near-dominant error. Its single-band rescue
            # must not be discarded by another 25..75% row-average rule.
            shift = 2*(tuning.target_x_ratio-.5)
            errors = [float(np.clip(e-shift, -1., 1.)) for e in extracted[3:6]]
            black = PathEstimate(bool(valid), float(np.clip(error-shift, -1., 1.)), confidence,
                                 points, dark, extracted[9], *errors,
                                 rescue=bool(valid and extracted[9] == "line_edge_single_rescue"))
            black.route_observed=observed_route(black,width,height,tuning)
            if black.valid and not black.rescue and black.confidence >= tuning.black_min_confidence:
                self.last_black_errors=(black.near_error, black.mid_error)
        self.stage_ms["black_ms"]=(time.perf_counter()-stage_at)*1000
        stage_at=time.perf_counter()
        road = PathEstimate(False, reason="contour_not_needed")
        # While returning from road fallback, compute both until black is
        # confirmed. Sample measured dual-edge width at a low rate while
        # black is healthy; waiting until loss left no width for single-edge
        # recovery. A probe cannot replace an otherwise healthy black path.
        routing = bool(tuning.roundabout_enabled and self.router.phase in ("ENTRY","FOLLOW","EXIT"))
        width_probe=now-self.last_width_probe_at>=tuning.road_width_probe_seconds
        committing=self.exit_commit.active(now,tuning)
        if tuning.contour_enabled and (self.router.phase=="APPROACH" or routing or committing or not black_usable(black, tuning) or self.selector.source == "road" or width_probe):
            self.last_width_probe_at=now
            widths = self.road_widths if self.last_dual_at is not None and now-self.last_dual_at < tuning.road_single_edge_hold_seconds else None
            road_tuning=replace(tuning,contour_order_enabled=0) if routing or committing else tuning
            road = road_centerline(hsv, road_tuning, self.seed_x_ratio, self.previous_points, widths,
                                   branch="left" if self.router.left_lock and routing else "nearest", masks=(blue, _white),
                                   exit_guide=self.router.phase=="EXIT")
            if road.valid and road.single_edge and widths is None:
                road.valid, road.reason = False, "single_edge_width_expired"
            if road.valid:
                road.route_observed=observed_route(road,width,height,tuning) and (not road.single_edge or widths is not None)
            if road.valid and self.previous_points is not None and len(self.previous_points):
                previous = self.previous_points[np.argsort(self.previous_points[:, 1])]
                y = tuning.road_near_y_ratio*height
                previous_x = float(np.interp(y, previous[:, 1], previous[:, 0]))
                road_points = road.points[np.argsort(road.points[:, 1])]
                current_x = float(np.interp(y, road_points[:, 1], road_points[:, 0]))
                if abs(current_x-previous_x) > tuning.road_max_near_jump_ratio*width and not (self.router.phase=="EXIT" and road.exit_boundary is not None):
                    road.valid, road.reason = False, "road_near_disagrees_with_recent_path"
            width_agrees=not black_usable(black,tuning) or max(abs(road.near_error-black.near_error),abs(road.mid_error-black.mid_error))<=tuning.roundabout_path_agreement
            if road.valid and width_agrees and not road.single_edge and road.widths is not None and len(road.widths) >= 2:
                # Single-edge continuation NEVER renews the width deadline.
                self.road_widths = road.widths.copy()
                self.last_dual_at = now
        self.stage_ms["road_ms"]=(time.perf_counter()-stage_at)*1000
        stage_at=time.perf_counter()
        entry_guide = None
        self.entry_preview = None
        if self.router.phase == "ENTRY":
            branch = self.dash_observation.branch
            # A fresh sparse fork is useful preview even before it reaches the near field.
            if self.dash_observation.exit_branch.valid:
                branch = None
            elif entry_preview_turn(branch,width,height,tuning) is None:
                branch = None
                anchor = self.entry_dash_anchor
                if anchor is not None and 0 <= now-anchor[0] <= tuning.ring_entry_evidence_seconds:
                    branch = match_entry_dashes(self.dash_observation,anchor[1],width,height,tuning,entry_preview=True)
                elif self.ring_memory.at is not None and 0 <= now-self.ring_memory.at <= tuning.ring_entry_evidence_seconds:
                    branch = match_entry_dashes(self.dash_observation,self.ring_memory.path,width,height,tuning,entry_preview=True)
            if branch is not None and branch.valid:
                self.entry_preview = branch
                self.entry_dash_anchor = (now, branch)
                if branch.route_observed:
                    self.ring_memory.remember(branch,now)
                    self.router.entry_dash_proven = True
                    entry_guide = replace(branch,mask=dark,route_locked=True)
                    black = entry_guide
                    self.entry_sparse_frames = 0
                    self.entry_sparse_sample = None
                else:
                    previous = self.entry_sparse_sample
                    errors = (branch.mid_error,branch.far_error)
                    consecutive = (previous is not None and 0 < now-previous[0] <= tuning.roundabout_path_max_gap_seconds
                                   and max(abs(a-b) for a,b in zip(errors,previous[1])) <= tuning.roundabout_entry_path_delta)
                    self.entry_sparse_frames = self.entry_sparse_frames+1 if consecutive else 1
                    self.entry_sparse_sample = (now,errors)
            else:
                self.entry_sparse_frames = 0
                self.entry_sparse_sample = None
        else:
            self.entry_sparse_frames = 0
            self.entry_sparse_sample = None
            self.entry_dash_anchor = None
        if self.router.phase == "APPROACH":
            main=self.approach_main_tracker.update(self.dash_observation,now,width,height,tuning,events,_white)
            if main is not None and tuning.black_enabled:
                black=replace(main,mask=dark,source="black",reason="approach_main_dash")
                road=PathEstimate(False,reason="approach_main_route_priority")
        elif tuning.ring_approach_handoff_enabled and self.router.phase=="SEEK":
            self.approach_main_tracker.expire(now,tuning)
        else:
            self.approach_main_tracker.reset()
        if routing:
            if (self.router.phase == "ENTRY" and road.valid and self.ring_memory.path is not None
                and self.ring_memory.agrees(road, now, tuning) is not True):
                road.valid, road.reason = False, "entry_road_disagrees_with_left_guide"
            # Select a ROUTE before choosing a sensor. Ordinary black priority
            # must not pull us back onto the straight/right fork.
            if self.router.phase=="ENTRY" and road.valid and not self.router.branch_acquired and not road.route_locked:
                road.valid,road.reason=False,"entry_unacquired_right_road"
            if self.router.phase in ("ENTRY","FOLLOW") and road.valid and self.ring_memory.path is not None:
                agrees=self.ring_memory.agrees(road,now,tuning)
                left_recovery=road.route_observed and road.error<-.10 and road.mid_error<=.10
                if agrees is False or (agrees is None and self.ring_memory.path is not None and not left_recovery):
                    road.valid,road.reason=False,"road_outside_owned_ring_route"
            reference = road if road.valid else None
            if reference is None and self.previous_points is not None and self.last_path_at is not None and now-self.last_path_at < tuning.loss_hold_seconds:
                errors = path_errors(self.previous_points, width, height, tuning)
                if errors is not None:
                    reference = PathEstimate(True, errors[0], near_error=errors[1], mid_error=errors[2], far_error=errors[3])
            if road.valid and self.router.branch_acquired:
                road.route_locked = True
            if black.valid and black is not entry_guide:
                agrees = reference is not None and max(abs(black.near_error-reference.near_error), abs(black.mid_error-reference.mid_error)) <= tuning.roundabout_path_agreement
                left_shape = black.error < -.10 and black.mid_error <= .10
                if self.router.phase=="FOLLOW":
                    # No contour does NOT grant an arbitrary outside line
                    # ownership. Blue visibility is NOT required: a near/mid
                    # black path agreeing with persistent memory is enough.
                    memory_agrees=self.ring_memory.agrees(black,now,tuning)
                    unseeded_center=(self.ring_memory.path is None and abs(black.near_error)<.15 and abs(black.mid_error)<.20)
                    allowed=black.route_observed and (agrees if road.valid else memory_agrees is True or (memory_agrees is None and (left_shape or unseeded_center)))
                elif self.router.left_lock and not road.valid and not self.router.branch_acquired:
                    allowed = (left_shape and (reference is None or agrees)) or (black.route_observed and self.ring_memory.agrees(black,now,tuning) is True)
                elif reference is not None:
                    allowed = agrees
                else:
                    allowed = left_shape if self.router.left_lock else False
                if self.router.phase == "ENTRY" and self.ring_memory.path is not None:
                    main = self.dash_observation.main
                    guide = self.ring_memory.path
                    # During entry, a generic left-looking line does not
                    # establish ownership. Require the measured branch match.
                    allowed = (black.route_observed and not black.rescue
                               and self.ring_memory.agrees(black, now, tuning) is True)
                    if allowed and self.dash_observation.valid and main.valid:
                        branch_delta = max(abs(black.near_error-guide.near_error),
                                           abs(black.mid_error-guide.mid_error))
                        main_delta = max(abs(black.near_error-main.near_error),
                                         abs(black.mid_error-main.mid_error))
                        allowed = branch_delta + .06 < main_delta
                    if allowed:
                        self.router.entry_dash_proven = True
                if self.router.phase=="EXIT" and road.valid and road.exit_boundary is not None:
                    # A validated virtual RIGHT edge defines this task's
                    # center; even a nearby straight black must not undo it.
                    allowed=False
                entry_committed_route=False
                if (not allowed and self.router.phase=="ENTRY"
                        and getattr(self.router,"entry_dash_proven",False)
                        and (self.router.entry_turn_committed(now,tuning)
                             or getattr(self.router,"entry_follow_only",False))
                        and black.route_observed and not black.rescue):
                    # 2026-11-25: the remembered pre-turn branch guide cannot
                    # describe the post-turn camera pose. After the probe has
                    # actually turned the car (or when the fork was latched while
                    # already following the ring's left curve), accept the newly
                    # seen stable line as the ring route; otherwise EVERY entry
                    # died on black_outside_locked_route and the task never left
                    # ENTRY.
                    allowed=True
                    entry_committed_route=True
                    self.router.entry_dash_proven = True
                if allowed:
                    black.route_locked = bool((road.valid and road.route_locked) or self.router.branch_acquired or left_shape
                                             or entry_committed_route
                                             or (self.router.phase=="ENTRY" and black.route_observed and self.ring_memory.agrees(black,now,tuning) is True))
                    if road.valid:
                        black.branch_rows = road.branch_rows
                        black.exit_boundary = road.exit_boundary
                else:
                    black.valid, black.reason = False, "exit_corner_route_priority" if self.router.phase=="EXIT" and road.valid and road.exit_boundary is not None else "black_outside_locked_route"
            # Route geometry provides preview only AFTER task arming. It is
            # not a constant left yaw: a right correction is still permitted.
            for candidate in (black, road):
                if candidate.valid:
                    candidate.error = float(np.clip(candidate.near_error+tuning.roundabout_heading_gain*(candidate.mid_error-candidate.near_error), -1., 1.))
        self.stage_ms["route_ms"]=(time.perf_counter()-stage_at)*1000
        stage_at=time.perf_counter()
        self.black_estimate, self.road_estimate = black, road
        black_ok = bool(black.valid and not black.rescue
                        and black.confidence >= tuning.black_min_confidence)
        corner_obs = None
        if tuning.contour_corner_enabled or tuning.contour_takeover_enabled:
            # The contour is an ASSIST: only run it when black is lost/recently
            # lost, at most every contour_update_seconds. Running it on every
            # frame dropped the control loop from ~24fps to ~12fps on
            # 2026-11-17 19:50 and the car could no longer turn in time.
            need = (tuning.contour_corner_enabled or not black_ok
                    or self.contour_takeover_since is not None)
            if need and now - self._last_contour_at >= tuning.contour_update_seconds:
                ref_points = None
                if self.last_black_errors is not None:
                    ref_points = np.array([
                        [width * .5 + self.last_black_errors[0] * width * .5,
                         tuning.road_near_y_ratio * height],
                        [width * .5 + self.last_black_errors[1] * width * .5,
                         tuning.road_mid_y_ratio * height],
                    ])
                corner_obs = observe_blue_road(hsv, tuning, self.contour_prior_width, ref_points, masks=(blue,_white))
                self._contour_cache = corner_obs
                self._last_contour_at = now
                self.corner_observation = corner_obs
                if corner_obs.corridor and corner_obs.width_ratio > 0:
                    self.contour_prior_width = corner_obs.width_ratio * width
                if tuning.contour_corner_enabled:
                    agree = (corner_obs.corridor and self.last_black_errors is not None
                             and max(abs(corner_obs.near_error - self.last_black_errors[0]),
                                     abs(corner_obs.mid_error - self.last_black_errors[1]))
                             <= tuning.contour_takeover_agree_delta)
                    self.corner_state.update(corner_obs, now, tuning, black_ok, agree)
            else:
                corner_obs = (self._contour_cache if now-self._last_contour_at
                              <= tuning.contour_takeover_max_gap_seconds else None)
        else:
            self.corner_observation = CornerObservation()
        self.stage_ms["contour_ms"]=(time.perf_counter()-stage_at)*1000
        stage_at=time.perf_counter()
        committed=self.exit_commit.select(black,road,now,self.motion_command[0],tuning)
        if committed is None:
            chosen, self.source = self.selector.select(black, road, now, tuning)
        else:
            chosen,self.source=committed,committed.source if committed.valid else "none"
            if chosen.valid:
                self.selector.source=self.source
                self.selector.last_error=self.selector.last_observed_error=chosen.error
                self.selector.transition_at=-float("inf")
        takeover = False
        agree = (corner_obs is not None and self.last_black_errors is not None
                 and max(abs(corner_obs.near_error - self.last_black_errors[0]),
                         abs(corner_obs.mid_error - self.last_black_errors[1]))
                 <= tuning.contour_takeover_agree_delta)
        if (corner_obs is not None and corner_obs.corridor and not chosen.valid
                and tuning.contour_takeover_enabled and agree
                and self.last_black_at is not None
                and now - self.last_black_at <= tuning.contour_takeover_max_gap_seconds):
            if self.contour_takeover_since is None:
                self.contour_takeover_since = now
            takeover = now - self.contour_takeover_since <= tuning.contour_takeover_max_seconds
        if takeover:
            # Short, corridor-checked handover only after a recent black line.
            chosen = PathEstimate(True, corner_obs.error, corner_obs.confidence,
                                  points=corner_obs.center, mask=corner_obs.mask,
                                  reason="contour_takeover",
                                  near_error=corner_obs.near_error,
                                  mid_error=corner_obs.mid_error,
                                  far_error=corner_obs.far_error,
                                  source="road", route_observed=True)
            self.source = "road"
        else:
            self.contour_takeover_since = None
        self.router.accept_path(chosen, now, tuning)
        if self.router.release_serial!=release_before:
            if self.router.ring_release_source=="visual_exit":
                self.exit_commit.begin(chosen,now,tuning)
            else:
                self.exit_commit.reset()
        if self.router.ring_tracking:
            self.ring_memory.remember(chosen,now)
        if (corner_obs is not None and tuning.contour_corner_enabled and chosen.valid):
            pull = self.corner_state.pull(now, tuning)
            if pull > 0.:
                # Bounded lateral pull: subtract from the errors so the
                # controller steers LEFT toward the detected corner.
                chosen = replace(chosen,
                                 error=float(np.clip(chosen.error-pull,-1.,1.)),
                                 near_error=float(np.clip(chosen.near_error-pull,-1.,1.)),
                                 mid_error=float(np.clip(chosen.mid_error-pull,-1.,1.)),
                                 far_error=float(np.clip(chosen.far_error-pull,-1.,1.)),
                                 reason="corner_"+self.corner_state.mode)
        self.ring_phase=self.router.phase
        if chosen.valid and chosen.points is not None and len(chosen.points):
            self.previous_points = chosen.points.copy()
            self.previous_route_observed=bool(chosen.route_observed and not chosen.rescue and not chosen.handoff)
            self.last_path_at = now
            order = np.argsort(chosen.points[:, 1])
            self.seed_x_ratio = float(np.clip(np.interp(tuning.road_near_y_ratio*height,
                                                       chosen.points[order, 1], chosen.points[order, 0]) / width, 0, 1))
        self.stage_ms["select_ms"]=(time.perf_counter()-stage_at)*1000
        stage_at=time.perf_counter()
        if draw:
            debug = work.copy()
            if chosen.exit_boundary is not None and len(chosen.exit_boundary)>1:
                cv2.polylines(debug,[np.rint(chosen.exit_boundary).astype(np.int32)],False,(255,0,255),2)
            if chosen.points is not None and len(chosen.points) > 1:
                points = np.round(chosen.points).astype(np.int32)
                cv2.polylines(debug, [points], False, (0, 255, 0), 2)
            elif chosen.valid and chosen.points is not None and len(chosen.points) == 1:
                cv2.circle(debug, tuple(np.round(chosen.points[0]).astype(int)), 4, (0,255,0), 2)
            elif self.previous_points is not None and len(self.previous_points) > 1:
                cv2.polylines(debug, [np.round(self.previous_points).astype(np.int32)], False, (0, 160, 255), 2)
            cv2.line(debug, (int(width*tuning.target_x_ratio), 0), (int(width*tuning.target_x_ratio), height-1), (0, 200, 255), 1)
            # Preview reference rows only; black keeps the baseline's actual
            # eight-band extraction. Rendering remains display-rate limited.
            for ratio, label, color in ((tuning.road_near_y_ratio, "near", (0,255,0)),
                                        (tuning.road_mid_y_ratio, "mid", (0,200,255)),
                                        (tuning.road_far_y_ratio, "far", (255,160,0))):
                row = min(height-1, int(ratio*height))
                cv2.line(debug, (0,row), (width-1,row), color, 1)
                cv2.putText(debug, label, (2,max(10,row-2)), cv2.FONT_HERSHEY_SIMPLEX, .3, color, 1)
            self.preview_kind = "road" if road.mask is not None and self.source != "black" else "black"
            preview = road.mask if self.preview_kind == "road" else dark
            if preview is not None:
                small = cv2.resize(preview, (width//3, height//3), interpolation=cv2.INTER_NEAREST)
                debug[-small.shape[0]:, -small.shape[1]:] = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
            if corner_obs is not None:
                debug = debug_draw(debug, corner_obs, self.corner_state)
            self.last_debug = cv2.resize(debug, (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_NEAREST)
        if now-getattr(self, "_last_vision_diagnostic_at", -float("inf")) >= .5:
            self._last_vision_diagnostic_at = now
            print(f"VISION bands={len(black.points) if black.points is not None else 0} "
                  f"black={black.reason} road={road.reason} source={self.source} "
                  f"dash_mask={self.dash_observation.mask_source} dash_raw={self.dash_observation.raw_blocks} dash_sided={self.dash_observation.sided_blocks} dash={self.dash_observation.reason} "
                  f"rescue={int(chosen.rescue)} observed={int(chosen.route_observed)} "
                  f"corner={self.corner_state.mode} "
                  f"cobs={int(corner_obs.valid) if corner_obs is not None else 0} "
                  f"near={chosen.near_error:+.3f} mid={chosen.mid_error:+.3f}", flush=True)
        try:
            self._snapshot_if_missing(
                work, dark, road, chosen, now,
                force=self.router.entry_detection_reason == "vv_latched_advance_current_route",
            )
        except (ValueError, cv2.error, RuntimeError) as exc:
            print(f"VISION snapshot_failed={exc}", flush=True)
        self.stage_ms["debug_ms"]=(time.perf_counter()-stage_at)*1000
        return chosen


class PatrolTestNode(base.WheelLegRaceNode):
    step_bridge = None

    def __init__(self):
        self._patrol_ready = False
        config = Path(os.environ.get("PATROL_TUNING_FILE", str(Path(__file__).resolve().parents[1] / "config" / "patrol_test.yaml")))
        self.patrol_watcher = PatrolFileWatcher(config)
        self.patrol_tuning, message = self.patrol_watcher.poll()
        if self.patrol_tuning is None:
            raise ValueError(message)  # fail before any camera/control initialization
        steps_enabled = os.environ.get("PATROL_STEPS") == "true"
        motion = None
        if steps_enabled:
            from patrol_step_bridge import StepBridge, li_511_motion
            motion = li_511_motion(base)
        super().__init__(step_motion=motion)
        self.vision = PatrolVision()
        self.patrol_controller = FixedSpeedController()
        self._last_display_at = -1e9
        self._stats_at = time.monotonic()
        self._stats_sequence = 0
        self._processed_count = self._displayed_count = 0
        self._capture_fps = self._process_fps = self._display_fps = 0.
        self._last_patrol_log = 0.
        self._patrol_recorder=None
        directory=os.environ.get("PATROL_RECORD_DIR")
        if directory:
            from patrol_recorder import PatrolRecorder
            self._patrol_recorder=PatrolRecorder(directory,Path(__file__).resolve().parents[1],steps_enabled=steps_enabled)
            self.get_logger().warn("行驶采集目录："+directory)
        if steps_enabled:
            self.step_bridge = StepBridge(self, base)
        self._patrol_ready = True
        self.vision.snapshot_directory = Path.home()/"Two_patrol"/"log"/"vision_snapshots"
        self._set_patrol_posture()
        self.create_subscription(base.Bool, "/patrol_test_stop", self._on_patrol_stop, 10)
        self.create_subscription(base.Bool, "/patrol_test_reset_course", self._on_patrol_reset_course, 10)
        self.get_logger().warn(
            f"巡线/环岛/横道V16（普通巡线V11基线，VV单帧4进5出）：普通目标速度={self.patrol_tuning.fixed_speed_m_s:.2f}m/s，确认环内倍率={self.patrol_tuning.roundabout_follow_speed_multiplier:.2f}；"
            f"环岛={self.patrol_tuning.roundabout_enabled}，横道={self.patrol_tuning.crosswalk_enabled}；台阶自动执行={int(self.step_bridge is not None)}；两圈环岛/横道完成凭据齐全才冲线，失败/超时不越级。实时文件：{config}"
        )

    def _poll_live_tuning_file(self):
        # The parent's timer calls this override. Never watch race_tuning.yaml
        # or adaptive_tuning.yaml in this test: only this file is authoritative.
        if not self._patrol_ready:
            return
        updated, message = self.patrol_watcher.poll()
        if updated is not None:
            old = self.patrol_tuning
            router = getattr(self.vision, "router", None)
            if router is not None and router.active and old.roundabout_enabled and not updated.roundabout_enabled:
                self.get_logger().error("整套参数未应用：环岛任务进行中不能关闭；先按3重置新场再保存")
                self.patrol_watcher.signature = None  # retry this saved snapshot after operator stop
                return
            if (router is not None and router.phase in ("SEEK_CROSSWALK","CW_APPROACH","CW_STOP","CW_CLEAR","FINISH_RUN")
                    and old.crosswalk_enabled and not updated.crosswalk_enabled):
                self.get_logger().error("整套参数未应用：横道/终点任务进行中不能关闭；先按3重置新场再保存")
                self.patrol_watcher.signature=None
                return
            self.patrol_tuning = updated
            posture_changed = any(getattr(old, key) != getattr(updated, key) for key in ("posture_height_m", "posture_roll_deg", "posture_pitch_deg", "posture_slide_m"))
            if posture_changed:
                self._set_patrol_posture()
            # Saving speed/gain/display changes must not throw away a trusted
            # path and manufacture a new dropout. Reset only geometry/masks.
            geometry = ("crop_left_ratio", "crop_right_ratio", "crop_top_ratio", "target_x_ratio", "black_enabled", "contour_enabled", "contour_order_enabled", "roi_top_ratio", "roi_bottom_ratio", "blue_h_min", "blue_h_max", "blue_s_min", "blue_v_min", "blue_weak_s_min", "blue_weak_br_delta", "blue_weak_min_area_ratio", "blue_context_radius_ratio", "road_blue_contrast_gray", "white_s_max", "white_v_min", "close_kernel_px", "black_gap_fill_px", "road_max_row_step_ratio", "min_road_area_ratio", "min_observed_rows_ratio", "seed_bottom_ratio", "seed_half_width_ratio", "min_road_width_ratio", "max_repair_gap_rows", "road_near_y_ratio", "road_mid_y_ratio", "road_far_y_ratio", "road_near_gap_ratio")
            if posture_changed or any(getattr(old, key) != getattr(updated, key) for key in geometry):
                self.vision.reset_path()
                self.patrol_controller.reset_error()
            if not updated.enabled:
                self._publish_zero()
                self.patrol_controller.reset()
                self.vision.reset_path()
                if router is not None:
                    router.pause(time.monotonic())
            self.get_logger().warn(
                f"{message}：固定速度 {old.fixed_speed_m_s:.2f}->{updated.fixed_speed_m_s:.2f}m/s，"
                f"最大转向={updated.max_turn_rad_s:.2f}rad/s，目标中心={updated.target_x_ratio:.3f}；无旧弯道限速覆盖"
            )
        elif message:
            self.get_logger().error(message)

    def _set_patrol_posture(self):
        t = self.patrol_tuning
        self._posture_transition.set_target(base.RacePosture.from_values(
            t.posture_height_m, t.posture_roll_deg, t.posture_pitch_deg, t.posture_slide_m,
        ), time.monotonic())

    def _step_diagnostics(self):
        if self.step_bridge is None:
            return {"step_state": "DISABLED"}
        det = self._latest_step_detection
        bridge = self.step_bridge
        now = time.monotonic()
        return dict(step_state="CHECK" if bridge.checking else self._step_state,
                    step_detected=int(det is not None and det.detected),
                    step_distance=det.distance if det is not None else "",
                    step_height=getattr(det, "height", ""),
                    step_confidence=getattr(det, "confidence", ""),
                    step_pose_valid=getattr(det, "pose_valid", ""),
                    step_edge_angle_rad=getattr(det, "edge_angle_rad", ""),
                    step_lateral_offset_m=getattr(det, "lateral_offset_m", ""),
                    step_depth_age_s=bridge.age(now),
                    step_depth_status=bridge.depth_status(now),
                    step_rejected=bridge.reject_count, step_last_reject=bridge.last_reject,
                    step_align_frames=self._step_aux_confirm_frames,
                    step_delay_requested_s=self._step_motion.takeoff_seconds,
                    step_delay_actual_s=bridge.delay_actual,
                    step_trigger=bridge.trigger,
                    step_travel_m=self._step_odom_traveled if self._step_state in ("TAKEOFF_RUN","JUMP") else "",
                    step_reason=self._step_aux_confirm_reason)

    def _record_step_sample(self, frame, seq, captured, mode):
        recorder = getattr(self, "_patrol_recorder", None)
        if recorder is not None:
            recorder.submit(frame, None, dict(
                _tuning=self.patrol_tuning, capture_monotonic=captured,
                control_monotonic=time.monotonic(), sequence=seq, source="step",
                mode=mode, phase="STEP", odom_v=getattr(self, "_patrol_odom_v", ""),
                cmd_v=self._last_command[0], cmd_w=self._last_command[1],
                **self._step_diagnostics()))

    def _record_active_step_frame(self, linear, angular, mode, now):
        super()._record_active_step_frame(linear, angular, mode, now)
        self._record_latest_step_sample(mode)

    def _record_latest_step_sample(self, mode):
        recorder = getattr(self, "_patrol_recorder", None)
        if recorder is None:
            return
        with self._frame_lock:
            frame, seq, captured = self._latest_frame, self._frame_sequence, self._latest_frame_time
        if frame is None or seq == self._last_processed_sequence:
            return
        self._last_processed_sequence = seq
        self._record_step_sample(frame, seq, captured, mode)

    def _on_step_execute_jump(self, _message):
        # No external topic may bypass the local depth and alignment checks.
        return

    def _on_odom(self,message):
        super()._on_odom(message)
        # Telemetry only: do not bypass the lower-level balancing controller.
        self._patrol_odom_v=float(message.twist.twist.linear.x)
        self._patrol_odom_w=float(message.twist.twist.angular.z)

    def _on_imu(self,message):
        super()._on_imu(message)
        q=message.orientation
        values=(float(q.x),float(q.y),float(q.z),float(q.w))
        norm=math.sqrt(sum(x*x for x in values))
        covariance=getattr(message,"orientation_covariance",[])
        if (not all(math.isfinite(x) for x in values) or not .8<=norm<=1.2
                or (len(covariance) and covariance[0]<0)):
            self._patrol_imu_heading=None
            return
        yaw=base.quaternion_to_yaw(*(x/norm for x in values))
        self._patrol_imu_heading=("imu",yaw,time.monotonic())

    def _heading_snapshot(self,now,tuning,pose):
        if not tuning.roundabout_heading_enabled:
            return None
        imu=getattr(self,"_patrol_imu_heading",None)
        if tuning.roundabout_heading_source!=2 and imu is not None and 0<=now-imu[2]<=tuning.roundabout_heading_timeout_seconds:
            return imu
        if tuning.roundabout_heading_source!=1 and pose is not None:
            stamp=getattr(self,"_last_odom_time",-math.inf)
            if math.isfinite(pose[2]) and 0<=now-stamp<=tuning.roundabout_heading_timeout_seconds:
                return ("odom",float(pose[2]),stamp)
        return None

    def _on_step_detection(self, _message):
        if self.step_bridge is not None and self.step_bridge.accept_depth(_message):
            super()._on_step_detection(_message)

    def _on_patrol_stop(self, message):
        if not message.data:
            return
        self._wait_for_operator("人工停车")

    def _on_patrol_reset_course(self,message):
        if not message.data:
            return
        self._wait_for_operator("人工重置新场")
        self.vision.reset_course()
        if self.step_bridge is not None:
            self.step_bridge.reset()
        self.patrol_watcher.signature=None
        self.get_logger().warn("任务已重置到起点：环岛/横道次数清零；放回起点后输入1开始，不会自行运动")

    def _wait_for_operator(self, reason):
        self._publish_zero()
        if self.step_bridge is not None:
            self.step_bridge.interrupt()
        self.patrol_controller.reset()
        if hasattr(self,"_approach_recovery"):
            self._approach_recovery.reset()
        if hasattr(self,"_pre_loss_bend"):
            self._pre_loss_bend.reset()
        self.vision.reset_path()
        router=getattr(self.vision,"router",None)
        if router is not None:
            router.pause(time.monotonic())
        self._stand_gate = base.StandGate(enabled=True, settle_seconds=base.STAND_SETTLE_SECONDS)
        self._stand_confirm_prompted = False
        self._start_cue_until = 0.
        if self.step_bridge is not None and self.step_bridge.interrupted:
            self.get_logger().warn(f"{reason}。跳台已中断，请检查车况并放回起点，按3重置后再按1。")
        else:
            self.get_logger().warn(f"{reason}；已清零并保留任务阶段。1继续当前任务，3从起点重置新场，不会自动重启。")

    def _on_race_start_confirm(self, message):
        if self._patrol_ready and not self.patrol_tuning.enabled:
            self.get_logger().warn("enabled=0，先修改实时文件再确认开始")
            return
        if self._patrol_ready and message.data:
            if self.step_bridge is not None and self.step_bridge.interrupted:
                self.get_logger().warn("跳台中断，请检查车况并放回起点，按3重置后再按1")
                return
            router=getattr(self.vision,"router",None)
            if router is not None:
                router.resume(time.monotonic(),clear_fault=True)
        super()._on_race_start_confirm(message)

    def _draw_stand_gate_debug(self, now):
        # Keep HDMI previews without drawing/encoding on every control tick.
        if not self._patrol_ready or now-self._last_display_at < 1/self.patrol_tuning.display_fps:
            return
        self._last_display_at = now
        super()._draw_stand_gate_debug(now)

    def _control_timer(self):
        try:
            self._run_control_cycle()
        except Exception as error:
            if self.step_bridge is not None:
                self._wait_for_operator("跳台模式控制异常")
            else:
                self._fault_stop("control_exception", time.monotonic())
            self.get_logger().error(f"控制异常，已停车：{type(error).__name__}: {error}")

    def _fault_stop(self, reason, now):
        """True data/process failures bypass all visual memory immediately."""
        if self._patrol_ready and self.step_bridge is not None and self.step_bridge.checking:
            self._wait_for_operator("跳台复核中断 " + reason)
            return
        self._publish_zero()
        if self._patrol_ready:
            if self.step_bridge is not None and not self._step_done_this_lap:
                self.step_bridge.interrupt()
            self.patrol_controller.reset()
            reset = getattr(self.vision, "reset_path", None)
            if reset is not None:
                reset()
            router=getattr(self.vision,"router",None)
            if router is not None:
                router.pause(now)
        if reason != getattr(self, "_last_fault_reason", "") or now-getattr(self, "_last_fault_at", 0.) >= 1.:
            self.get_logger().warn(f"PATROL_FAULT reason={reason} cmd_v=0.00 cmd_w=0.00；真实故障停车，未使用失线记忆")
            self._last_fault_reason, self._last_fault_at = reason, now

    def _remember_search_side(self, path, now):
        """SEEK only: keep a short hint of which side the line was last seen on.

        Direction evidence for loss recovery; never a confirmed path or a speed
        change. Ring tasks keep their own explicit search direction.
        """
        router = getattr(self.vision, "router", None)
        if router is not None and router.phase != "SEEK":
            if (router.phase=="APPROACH" and self.patrol_tuning.ring_approach_handoff_enabled
                    and ApproachMainRecovery.trusted_main(path)):
                memory=getattr(self,"_search_side_memory",None)
                if memory is None:
                    memory=self._search_side_memory=SearchSideMemory()
                memory.update(path,now)
            self._search_side_direction = None
            return
        memory = getattr(self, "_search_side_memory", None)
        if memory is None:
            memory = self._search_side_memory = SearchSideMemory()
        self._search_side_direction = memory.update(path, now)

    def _run_control_cycle(self):
        if not self._patrol_ready:
            return
        now = time.monotonic()
        tuning = self.patrol_tuning
        # Stand/start gates have priority over both motion owners.
        if self._run_stand_gate(now) or self._run_start_cue(now):
            self.patrol_controller.reset()
            return
        if self.step_bridge is not None:
            if not tuning.enabled or self.step_bridge.interrupted:
                self._wait_for_operator("完整比赛已停用或中断")
                return
            if self.step_bridge.tick(now):
                if self.step_bridge.holding_depth:
                    self._record_latest_step_sample("step_depth_hold")
                return
            tuning = self.step_bridge.route_tuning(tuning, now)
        self._publish_race_posture()
        if not tuning.enabled:
            self._publish_zero()
            self.patrol_controller.reset()
            return
        with self._frame_lock:
            healthy = self._camera_healthy and self._latest_frame is not None
            captured_at = self._latest_frame_time
            sequence = self._frame_sequence
            new = sequence != self._last_processed_sequence
            # Do not copy the same old image on duplicate timer callbacks.
            frame = self._latest_frame.copy() if new and self._latest_frame is not None else None
        if not healthy or now-captured_at > tuning.image_timeout_seconds:
            self._fault_stop("camera_timeout", now)
            return
        if not new:
            self._publish_command(*self._last_command)
            return
        if frame is None:
            self._fault_stop("missing_frame", now)
            return
        self._last_processed_sequence = sequence
        draw = base.SHOW_DEBUG and now-self._last_display_at >= 1/tuning.display_fps
        router = getattr(self.vision, "router", None)
        route_before = router.phase if router is not None else "SEEK"
        if router is not None:
            self.vision.motion_command = self._last_command
            self.vision.motion_pose = self._odom_snapshot() if now-getattr(self, "_last_odom_time", 0.) <= .35 else None
            self.vision.motion_heading=self._heading_snapshot(now,tuning,self.vision.motion_pose)
        path = self.vision.estimate(frame, tuning, now, draw=draw)
        done = time.monotonic()
        self._remember_search_side(path, done)
        if not hasattr(self,"_approach_recovery"):
            self._approach_recovery=ApproachMainRecovery()
        approach_guard=self._approach_recovery
        if router is not None and approach_guard.observe(path,router.phase,done,tuning):
            if router.entry_latch_valid(done,tuning):
                # A confirmed entry owns this short bounded handoff window;
                # a missing straight main must not erase it before travel completes.
                approach_guard.reason="entry_latched_wait_distance"
            else:
                router._release_ring(done,tuning,"approach_main_lost")
                if hasattr(self.vision,"reset_path"):
                    self.vision.reset_path(preserve_approach=True)
        if router is not None and router.phase != route_before:
            self.get_logger().warn(f"ROUTE 阶段 {route_before}->{router.phase}；任务={router.task_name}，台阶位置={router.course.steps}，环岛凭据={router.course.rings}，横道凭据={router.course.zebras}；左路线锁定={int(router.left_lock)}，视觉完成环岛={router.completed}，时间释放={router.timed_releases}，来源={router.ring_release_source}")
        if router is not None and router.navigation_reset_serial!=getattr(self,"_navigation_reset_seen",0):
            self.patrol_controller.reset_error()
            self.patrol_controller.last_good_turn=0.
            self.patrol_controller.last_curve_at=-float("inf")
            self._navigation_reset_seen=router.navigation_reset_serial
        age = done-captured_at
        if age > tuning.image_timeout_seconds:
            # A fresh-at-entry frame can become stale during a slow operation.
            self._fault_stop("processing_timeout", done)
            return
        loss_age = 0. if path.valid else self.patrol_controller.loss_age(done)
        if router is not None and router.fault:
            self.get_logger().error(f"PATROL_ROUTE_FAULT {router.fault}：不靠超时假装出环，回站立等待人工")
            self._wait_for_operator(router.fault)
            return
        if self.step_bridge is not None and self.step_bridge.inspect(done):
            mode = "step_depth_hold" if self.step_bridge.holding_depth else "step_" + self._step_state.lower()
            self._record_step_sample(frame, sequence, captured_at, mode)
            return
        crosswalk_preview=getattr(self.vision,"crosswalk_preview",None)
        crosswalk_preview_active=bool(router is not None and crosswalk_preview is not None
            and router.crosswalk_parking_block_reason(done,tuning)=="armed"
            and crosswalk_preview.active(done,tuning))
        cue = getattr(self.vision, "dash_observation", None)
        entry_preview_path=getattr(self.vision,"entry_preview",None)
        entry_turn_target=(entry_preview_turn(entry_preview_path,base.PROCESS_WIDTH,base.PROCESS_HEIGHT,tuning)
                           if router is not None and router.phase=="ENTRY" and entry_preview_path is not None else None)
        entry_preview_guiding=entry_turn_target is not None
        override = router.motion_override(
            done, tuning, getattr(self.vision, "motion_pose", None), path=path,
            entry_branch_visible=bool(cue is not None and (cue.branch.valid or getattr(self.vision,"entry_sparse_frames",0)>=2)),
            entry_preview_visible=entry_preview_guiding,
        ) if router is not None else None
        entry_preview_guiding = entry_preview_guiding and router.phase == "ENTRY"
        if override is not None and override[2] == "roundabout_left_acquire" and entry_preview_guiding:
            override=(override[0],entry_turn_target,override[2])
        if (override is not None and override[2] == "roundabout_entry_release"
                and router is not None and not router.fault):
            # The ring attempt ended. Reuse the current path/controller
            # instead of issuing one hard zero followed by acceleration.
            override = None
        if route_before == "ENTRY" and router is not None and router.phase == "SEEK":
            self.get_logger().info(
                f"RING_ENTRY_END reason={router.ring_release_source} path={path.reason} "
                f"match={getattr(cue, 'entry_match_status', 'unavailable')}")
        if (override is not None and override[2] == "roundabout_left_acquire"
                and tuning.contour_corner_enabled
                and getattr(self.vision, "corner_state", None) is not None
                and self.vision.corner_state.mode in ("entry_pull", "exit_pull")):
            # The contour corner method owns ring steering during its bounded
            # pull window; do not let the legacy VV blind-left probe fight it.
            override = None
        if router is not None and router.ring_release_source=="entry_probe_no_route" and getattr(self,"_probe_release_seen",-1)!=router.release_serial:
            self._probe_release_seen=router.release_serial
            self.patrol_controller.last_good_turn=0.
            self.patrol_controller.last_curve_at=-float("inf")
            self.patrol_controller.search_turn_goal=0.
            self.patrol_controller.last_command=(self.patrol_controller.last_command[0],0.)
            if self.patrol_controller.loss_command is not None:
                self.patrol_controller.loss_command=(self.patrol_controller.loss_command[0],0.)
            self.patrol_controller.reset_error()
        if not hasattr(self, "_corner_exit_guard"):
            self._corner_exit_guard = CornerExitGuard()
        self._corner_exit_guard.observe(path,self.patrol_controller,done,tuning,
            allowed=override is None and (router is None or router.phase=="SEEK"))
        if not hasattr(self.vision, "ring_candidate_search"):
            self.vision.ring_candidate_search = RingCandidateSearch()
        candidate_left = self.vision.ring_candidate_search.update(
            getattr(self.vision,"dash_observation",DashObservation()),path,router.phase if router is not None else "",done,tuning,
            allowed=bool(tuning.roundabout_enabled and router is not None and router.gate_detection_allowed(done,tuning)))
        pre_brake_active=pre_reversal_active=False
        if override is not None:
            target_v,target_w,mode=override
            planned_target=target_v
            linear,angular=self.patrol_controller.task_command(target_v,target_w,done,tuning,
                immediate_stop=mode in ("crosswalk_stop","finished","roundabout_entry_release"),
                left_only=mode=="roundabout_left_acquire")
        else:
            control_tuning=tuning
            if (router is not None and router.follow_boost_allowed(path,done,tuning)
                    and self.patrol_controller.loss_started_at is None):
                factor=tuning.roundabout_follow_speed_multiplier
                control_tuning=replace(tuning,fixed_speed_m_s=tuning.fixed_speed_m_s*factor)
                if tuning.roundabout_scale_tracking_turn:
                    # Preserve curvature approximately; saturation/physics
                    # still limit the real path. Inertia is not steering.
                    control_tuning=replace(control_tuning,steering_gain=tuning.steering_gain*factor,
                                           steering_kd=tuning.steering_kd*factor,
                                           angular_accel_rad_s2=tuning.angular_accel_rad_s2*factor)
            if (candidate_left or (router is not None and router.phase in ("APPROACH", "ENTRY"))
                    or (router is not None and router.entry_search_active(done, tuning))):
                # Ring approach/probe AND the short left-search window after a
                # failed approach/probe keep the recovery speed. Without the
                # search-window case the car jumped back to 0.65m/s right after
                # entry_approach_distance_limit and drove past the ring mouth
                # (2026-11-25 19:33: 0.30 -> 0.61 m/s at the fork).
                control_tuning=replace(control_tuning,fixed_speed_m_s=min(control_tuning.fixed_speed_m_s,tuning.search_recovery_speed_m_s))
            if (router is None or router.phase == "SEEK") and path.valid:
                edge_error=max(abs(path.near_error), abs(path.mid_error))
                previous_signed=self.patrol_controller.last_command[1]
                previous_angular=abs(previous_signed)
                if (edge_error >= tuning.search_edge_cap_error
                        or (previous_angular >= tuning.search_edge_cap_prev_ratio*tuning.max_turn_rad_s
                            and edge_error >= .30)):
                    # The line is already at the frame edge, or the previous
                    # steering command was near saturation: slow down BEFORE
                    # the next reversal so the turn radius stays small and the
                    # S-curve does not become a limit cycle at 0.65m/s.
                    # Speed cap only; path, gains and task are unchanged.
                    control_tuning=replace(control_tuning,fixed_speed_m_s=min(control_tuning.fixed_speed_m_s,tuning.search_recovery_speed_m_s))
                if (tuning.reversal_speed_m_s > 0 and not path.rescue
                        and previous_signed * path.error > 0
                        and previous_angular >= tuning.reversal_angular_ratio*tuning.max_turn_rad_s
                        and abs(path.error) >= .20):
                    # A strong left command and a right line (or vice versa) is
                    # a steering reversal: slow further so the yaw can turn back.
                    control_tuning=replace(control_tuning,fixed_speed_m_s=min(control_tuning.fixed_speed_m_s,tuning.reversal_speed_m_s))
            if (tuning.road_low_confidence_cap > 0 and path.valid and not path.rescue
                    and path.source == "road"
                    and (router is None or router.phase == "SEEK")
                    and path.confidence < tuning.road_low_confidence_cap):
                # A weak road/contour fallback must not be followed at cruise
                # speed through a bend; 2026-11-23 19:15 lost the line this way.
                control_tuning=replace(control_tuning,fixed_speed_m_s=min(control_tuning.fixed_speed_m_s,tuning.search_recovery_speed_m_s))
            exit_turn=router.exit_search_turn(path,done,tuning,getattr(self.vision,"motion_heading",None)) if router is not None else None
            search_direction=1 if (router is not None and router.search_left and tuning.roundabout_enabled) else None
            if (search_direction is None and not path.valid
                    and router is not None
                    and getattr(router, "entry_search_active", None) is not None
                    and router.entry_search_active(done, tuning)):
                # Failed left probe: keep searching left immediately instead of
                # the (0,0) hold that drove the car past the ring mouth.
                search_direction=router.entry_search_side
            if search_direction is None and (router is None or router.phase == "SEEK"):
                search_direction=getattr(self,"_search_side_direction",None)
                if (search_direction is None and approach_guard.reason=="handoff_expired"
                        and abs(approach_guard.turn)>1e-4):
                    search_direction=1 if approach_guard.turn>0 else -1
            if not hasattr(self,"_pre_loss_bend"):
                self._pre_loss_bend=PreLossBendControl()
            bend_guard=self._pre_loss_bend
            bend_guard.observe(path,done,tuning,allowed=(router is None or router.phase=="SEEK")
                and self.patrol_controller.loss_started_at is None and not approach_guard.active)
            pre_brake_active=bend_guard.prebrake
            pre_reversal_active=bend_guard.reversal
            prior_v,prior_w=self._last_command
            bend_dt=min(.1,max(0.,done-self.patrol_controller.last_time)) if self.patrol_controller.last_time is not None else 1/30
            if bend_guard.prebrake:
                control_tuning=replace(control_tuning,fixed_speed_m_s=min(
                    control_tuning.fixed_speed_m_s,tuning.search_recovery_speed_m_s))
            preview_output_limit=None
            if crosswalk_preview_active:
                control_tuning=replace(control_tuning,fixed_speed_m_s=min(
                    control_tuning.fixed_speed_m_s,tuning.crosswalk_preview_speed_m_s))
                dt=min(.1,max(0.,done-self.patrol_controller.last_time)) if self.patrol_controller.last_time is not None else 1/30
                preview_output_limit=max(control_tuning.fixed_speed_m_s,
                                         self._last_command[0]-tuning.linear_accel_m_s2*dt)
            linear, angular, mode = self.patrol_controller.command(path, done, control_tuning,
                search_direction=search_direction,
                search_heading_turn=exit_turn,
                ordinary_guidance=router is None or router.phase == "SEEK" or (
                    tuning.ring_approach_handoff_enabled and router.phase=="APPROACH"
                    and approach_guard.trusted_main(path)))
            approach_missing=(router is not None and approach_guard.active and (
                router.phase=="APPROACH" or (router.phase=="SEEK" and (
                    not path.valid or path.rescue or path.handoff))))
            if approach_missing and not self.patrol_controller.fault_latched:
                linear=min(linear,tuning.ring_approach_recovery_speed_m_s)
                angular=approach_guard.correction(done,tuning)
                self.patrol_controller.last_command=(linear,angular)
                self.patrol_controller.last_good_turn=angular
                self.patrol_controller.last_curve_at=-float("inf")
                self.patrol_controller.search_turn_goal=angular
                mode="approach_main_recovery"
            if bend_guard.prebrake:
                linear=min(linear,max(control_tuning.fixed_speed_m_s,
                    prior_v-1.5*tuning.linear_accel_m_s2*bend_dt))
            angular=bend_guard.unwind(prior_w,self.patrol_controller.raw_angular,angular,bend_dt,tuning)
            if bend_guard.prebrake or bend_guard.reversal:
                self.patrol_controller.last_command=(linear,angular)
            if preview_output_limit is not None:
                # The baseline's small straight-line boost must not defeat
                # this speed-only cap. Keep its original deceleration ramp.
                linear=min(linear,preview_output_limit)
                self.patrol_controller.last_command=(linear,angular)
            if (router is not None and path.valid
                    and getattr(router, "post_exit_guard_active", None) is not None
                    and router.post_exit_guard_active(done, tuning)
                    and angular > tuning.roundabout_post_exit_left_limit_rad_s):
                # Real visual_exit only: limit a large left turn toward the
                # exit's return branch, keep right corrections free.
                angular = tuning.roundabout_post_exit_left_limit_rad_s
                self.patrol_controller.last_command = (linear, angular)
            planned_target=min(control_tuning.fixed_speed_m_s,control_tuning.search_degraded_speed_m_s) if self.patrol_controller.degraded else control_tuning.fixed_speed_m_s
            if approach_missing:
                planned_target=min(planned_target,tuning.ring_approach_recovery_speed_m_s)
        in_ring = router is not None and router.phase in ("ENTRY", "FOLLOW")
        if router is not None and router.phase == "ENTRY":
            entry_session = (id(router), router.phase_at)
            if getattr(self, "_ring_entry_session", None) != entry_session:
                self._ring_entry_session = entry_session
                self._ring_had_guide = False
                self._ring_loss_episode = False
                self._ring_loss_started_at = None
                self._ring_reacquire_frames = 0
        owned_ring_path = (path.valid and path.route_observed and path.route_locked
                           and not path.rescue and not path.handoff)
        if in_ring and owned_ring_path:
            self._ring_had_guide = True
        acquired_before = (router is not None and (
            router.phase == "FOLLOW" or getattr(self, "_ring_had_guide", False)
            or getattr(router, "entry_visual_tracking", False)))
        ring_path_missing = in_ring and acquired_before and not owned_ring_path
        if (router is None or not base.ENABLE_MOTION or entry_preview_guiding
                or router.phase in ("EXIT", "SEEK_CROSSWALK", "FINISHED")):
            self._ring_loss_episode = False
        elif ring_path_missing or (not path.valid and router.entry_search_active(done, tuning)):
            self._ring_loss_episode = True
        if (path.valid and path.route_observed and not path.rescue and not path.handoff
                and (not in_ring or owned_ring_path)):
            self._ring_reacquire_frames = getattr(self, "_ring_reacquire_frames", 0)+1
            if self._ring_reacquire_frames >= tuning.roundabout_path_confirm_frames:
                self._ring_loss_episode = False
        else:
            self._ring_reacquire_frames = 0
        # One clock per loss episode: isolated valid frames do not renew
        # the blind-turn budget. Only confirmed reacquisition resets it.
        if getattr(self, "_ring_loss_episode", False):
            if getattr(self, "_ring_loss_started_at", None) is None:
                self._ring_loss_started_at = done
        else:
            self._ring_loss_started_at = None
        lost_ring = (router is not None and (not path.valid or ring_path_missing)
                     and getattr(self, "_ring_loss_episode", False))
        if router is not None and getattr(self, "_ring_loss_episode", False) and not router.fault:
            linear = min(linear, tuning.ring_dash_recovery_speed_m_s)
            planned_target = min(planned_target, tuning.ring_dash_recovery_speed_m_s)
        if lost_ring and not router.fault:
            previous_turn = self._last_command[1]
            angular = float(np.clip(angular, -tuning.ring_dash_recovery_turn_rad_s,
                                    tuning.ring_dash_recovery_turn_rad_s))
            if previous_turn*angular < 0:
                angular = 0.
            blind_age = max(0., done-self._ring_loss_started_at)
            if blind_age >= tuning.ring_dash_recovery_turn_seconds:
                angular = 0.
            self.patrol_controller.last_command = (linear, angular)
            planned_target = min(planned_target, tuning.ring_dash_recovery_speed_m_s)
            mode = ("ring_dash_recovery_straight"
                    if blind_age >= tuning.ring_dash_recovery_turn_seconds
                    else "ring_dash_recovery")
        if router is not None and getattr(self, "_ring_loss_episode", False):
            self.patrol_controller.last_command = (linear, angular)
        if self.step_bridge is not None and self.step_bridge.checking:
            # Keep the current steering controller through the bend. Do not
            # start a blind line search next to a depth-confirmed obstacle.
            if path.valid:
                planned_target = min(planned_target, self.step_bridge.check_speed)
                linear = min(linear, self.step_bridge.check_speed)
                angular = self.step_bridge.alignment_turn(angular)
                mode = "step_check_tracking"
            else:
                planned_target = linear = angular = 0.
                mode = "step_check_wait_path"
            self.patrol_controller.last_command = (linear, angular)
        source = self.vision.source
        previous_source = getattr(self, "_previous_path_source", source)
        self._source_changes_total = getattr(self, "_source_changes_total", 0)+int(source != previous_source)
        self._previous_path_source = source
        sign = 1 if angular > .02 else -1 if angular < -.02 else 0
        previous_sign = getattr(self, "_previous_yaw_sign", 0)
        self._yaw_reversals_total = getattr(self, "_yaw_reversals_total", 0)+int(bool(sign and previous_sign and sign != previous_sign))
        if sign:
            self._previous_yaw_sign = sign
        if not base.ENABLE_MOTION:
            linear, angular = 0., 0.
        self._publish_command(linear, angular)
        self._last_command = (linear, angular)
        recorder=getattr(self,"_patrol_recorder",None)
        if recorder is not None:
            recorder.submit(frame,self.vision.last_debug if draw and hasattr(self.vision,"last_debug") else None,
                dict(_tuning=tuning,capture_monotonic=captured_at,control_monotonic=done,sequence=sequence,
                     source=self.vision.source,mode=mode,phase=router.phase if router is not None else "",
                     reason=path.reason,error=path.error,near=path.near_error,mid=path.mid_error,
                     confidence=path.confidence,cmd_v=linear,cmd_w=angular,far=path.far_error,
                     far_bend=int(self.patrol_controller.far_bend_visible),
                     bend_slow=int(self.patrol_controller.bend_slow),
                     straight_limited=int(self.patrol_controller.straight_limited),
                     cw_preview=int(crosswalk_preview_active),
                     cw_preview_hits=crosswalk_preview.frames if crosswalk_preview is not None else 0,
                     approach_main_status=getattr(getattr(self.vision,"approach_main_tracker",None),"reason","unavailable"),
                     pre_brake=int(pre_brake_active),pre_reversal=int(pre_reversal_active),
                     **self._step_diagnostics(),
                     **getattr(self.vision,"stage_ms",{}),
                     approach_recovery=approach_guard.reason,
                     entry_pixels=getattr(cue,"entry_match_status","unavailable"),
                     entry_latched=int(router.entry_latch_valid(done,tuning)) if router is not None else 0,
                     cw_stripes=getattr(self.vision,"crosswalk_diagnostics",{}).get("stripes",0),
                     cw_good_rows=getattr(self.vision,"crosswalk_diagnostics",{}).get("good_rows",0),
                     cw_hits=router.parking_frames if router is not None else 0,
                     cw_stop_count=router.parking_stop_count if router is not None else 0,
                     cw_remaining=router.crosswalk_stop_remaining(done,tuning) if router is not None else 0.,
                     cw_block=router.crosswalk_parking_block_reason(done,tuning) if router is not None else "no_router"))
            if recorder.error and not getattr(self,"_recorder_error_reported",False):
                self._recorder_error_reported=True
                self.get_logger().error("采集已停止，不影响控制："+recorder.error)
        if mode == "localization_fault_latched":
            self.get_logger().error(
                f"PATROL_LOCALIZATION_FAULT reason={self.patrol_controller.fault_reason} "
                f"loss_age={self.patrol_controller.loss_age(done):.2f}s "
                f"search_distance={self.patrol_controller.loss_distance:.2f}m；持续无定位，等待人工确认")
            self._wait_for_operator("定位保护停车，节点未退出；持续无定位达到找线边界")
            return
        self._processed_count += 1
        elapsed = done-self._stats_at
        if elapsed >= 1:
            self._capture_fps = (sequence-self._stats_sequence)/elapsed
            self._process_fps = self._processed_count/elapsed
            self._display_fps = self._displayed_count/elapsed
            self._processed_count = self._displayed_count = 0
            self._stats_at, self._stats_sequence = done, sequence
        if done-self._last_patrol_log >= 1:
            dash=getattr(self.vision,"dash_observation",DashObservation())
            black_path = getattr(self.vision, "black_estimate", PathEstimate(False))
            road_path = getattr(self.vision, "road_estimate", PathEstimate(False))
            reason = "_".join(path.reason.split())
            self.get_logger().info(
                f"PATROL source={self.vision.source} mode={mode} version=16 target={tuning.fixed_speed_m_s:.2f} "
                f"ring_multiplier={tuning.roundabout_follow_speed_multiplier:.2f} "
                f"planned_target={planned_target:.3f} "
                f"cmd_v={linear:.2f} cmd_w={angular:+.2f} conf={path.confidence:.2f} "
                f"odom_v={getattr(self,'_patrol_odom_v',float('nan')) if done-getattr(self,'_last_odom_time',0.)<=.35 else float('nan'):.2f} "
                f"capture={self._capture_fps:.1f} process={self._process_fps:.1f}fps "
                f"age={age*1000:.1f}ms algo={(done-now)*1000:.1f}ms "
                f"stages_ms={getattr(self.vision,'stage_ms',{})} "
                f"pre_brake={int(pre_brake_active)} pre_reversal={int(pre_reversal_active)} "
                f"black_ok={int(black_usable(black_path,tuning))} road_ok={int(road_path.valid)} "
                f"black_conf={black_path.confidence:.2f} road_conf={road_path.confidence:.2f} "
                f"black_e={black_path.error:+.3f} road_e={road_path.error:+.3f} "
                f"selected_e={path.error:+.3f} near={path.near_error:+.3f} mid={path.mid_error:+.3f} "
                f"raw_w={self.patrol_controller.raw_angular:+.2f} handoff={int(path.handoff)} "
                f"far_bend={int(self.patrol_controller.far_bend_visible)} bend_slow={int(self.patrol_controller.bend_slow)} "
                f"straight_limited={int(self.patrol_controller.straight_limited)} "
                f"corner={self.patrol_controller.corner_strength:.2f} search_distance={self.patrol_controller.loss_distance:.2f}m "
                f"patrol_baseline=V11 "
                f"near_gap={road_path.near_gap_ratio:.2f} reacquire={self.patrol_controller.reacquire_streak}/{tuning.reacquire_confirm_frames} "
                f"switches={self._source_changes_total} reversals={self._yaw_reversals_total} "
                f"route={router.phase if router is not None else 'SEEK'} gate={getattr(self.vision, 'gate_score', 0.):.2f} "
                f"task={router.task_name if router is not None else 'none'} "
                f"step_slots={','.join(router.course.steps) if router is not None else 'none'} "
                f"ring_receipts={''.join(str(int(v)) for v in router.course.rings) if router is not None else '00'} "
                f"zebra_receipts={''.join(str(int(v)) for v in router.course.zebras) if router is not None else '00'} "
                f"finish_authorized={int(router.finish_authorized) if router is not None else 0} "
                f"candidate_left={int(candidate_left)} entry_ready={int(getattr(self.vision,'entry_ready',False))} "
                f"entry_detector=vv entry_reason={router.entry_detection_reason if router is not None else 'none'} "
                f"vv_reason={dash.reason} vv_blocks={dash.blocks} "
                f"vv_frames={router.vv_streak if router is not None else 0} "
                f"vv_entry_frames={router.vv_entry_streak if router is not None else 0} "
                f"vv_entry={int(dash.branch.valid)} vv_exit={int(dash.exit_branch.valid)} "
                f"cooldown_remaining={max(0.,tuning.roundabout_first_marker_cooldown_seconds-router.marker_moving_seconds) if router is not None and router.phase=='APPROACH' else 0.:.2f} "
                f"marker_travel={router.distance-router.first_marker_distance if router is not None and router.phase=='APPROACH' else 0.:.2f} "
                f"last_entry_proof={getattr(self.vision,'entry_trigger','none')} "
                f"route_status={router.route_status if router is not None else 'none'} "
                f"route_owned={int(router.branch_acquired) if router is not None else 0} "
                f"exit_corner={int(path.exit_boundary is not None)} "
                f"heading_source={router.measured_turn.source if router is not None else 'none'} "
                f"heading_ok={int(router.measured_turn.fresh(done,tuning)) if router is not None else 0} "
                f"heading_reason={router.measured_turn.reason if router is not None else 'none'} "
                f"loop_candidate={int(router.loop_candidate_at is not None) if router is not None else 0} "
                f"exit_commit={getattr(getattr(self.vision,'exit_commit',None),'reason','none')} "
                f"measured_turn_deg={math.degrees(router.measured_turn.angle) if router is not None else 0.:+.1f} "
                f"measured_travel={router.measured_turn.travel if router is not None else 0.:.2f} "
                f"yaw_releases={router.yaw_releases if router is not None else 0} ring_aborts={router.aborted_rings if router is not None else 0} "
                f"route_progress={router.progress_source if router is not None else 'none'} "
                f"route_evidence={router.evidence if router is not None else 0.:.2f} "
                f"route_travel={router.distance if router is not None else 0.:.2f}m "
                f"route_phase_distance={router.phase_distance if router is not None else 0.:.2f}m "
                f"route_left_yaw={router.left_yaw if router is not None else 0.:+.2f} "
                f"route_frames={router.path_streak if router is not None else 0} "
                f"gate_near={getattr(self.vision,'gate_near',0.):.2f} ring_yaw={router.ring_yaw if router is not None else 0.:+.2f} "
                f"exit_solid={getattr(self.vision,'exit_solid_score',0.):.2f} ring_count={router.completed if router is not None else 0} "
                f"cw_count={router.crosswalk_count if router is not None else 0} cw_score={getattr(self.vision,'crosswalk_score',0.):.2f} "
                f"approach_main={getattr(getattr(self.vision,'approach_main_tracker',None),'reason','unavailable')} "
                f"approach_recovery={approach_guard.reason} entry_pixels={getattr(cue,'entry_match_status','unavailable')} "
                f"entry_latched={int(router.entry_latch_valid(done,tuning)) if router is not None else 0} "
                f"cw_preview={int(crosswalk_preview_active)} cw_preview_hits={crosswalk_preview.frames if crosswalk_preview is not None else 0} "
                f"cw_stripes={getattr(self.vision,'crosswalk_diagnostics',{}).get('stripes',0)} "
                f"cw_hits={router.parking_frames if router is not None and tuning.crosswalk_independent_stop_enabled else router.crosswalk_frames if router is not None else 0} "
                f"cw_stop_count={router.parking_stop_count if router is not None else 0} "
                f"cw_remaining={router.crosswalk_stop_remaining(done,tuning) if router is not None else 0.:.2f} "
                f"cw_parking_block={router.crosswalk_parking_block_reason(done,tuning) if router is not None else 'no_router'} "
                f"cw_armed={int(router.crosswalk_armed(done,tuning)) if router is not None else 0} "
                f"cw_block={router.crosswalk_block_reason(done,tuning) if router is not None else 'no_router'} "
                f"entry_near_frames={router.near_frames if router is not None else 0} "
                f"ring_release={router.ring_release_source if router is not None else 'none'} "
                f"ring_timeouts={router.timed_releases if router is not None else 0} "
                f"zebra_releases={router.visual_releases if router is not None else 0} "
                f"memory_age={loss_age:.2f}s reason={reason}"
            )
            self._last_patrol_log = done
        if draw and self.vision.last_debug is not None and self._debug_window_ready:
            self._last_display_at = done
            labels = [
                (f"V16 第{router.course.lap+1 if router is not None else 1}圈 {router.phase if router is not None else 'SEEK'}；横道 {router.crosswalk_count if router is not None else 0}/2", (0, 220, 255)),
                (f"台阶{router.course.steps[router.course.lap] if router is not None else '-'}；任务{router.task_name if router is not None else 'none'}；环岛凭据{router.course.rings if router is not None else []}", (0,220,255)),
                (f"横道 条纹{getattr(self.vision,'crosswalk_diagnostics',{}).get('stripes',0)} 连续{router.parking_frames if router is not None else 0} 剩余{router.crosswalk_stop_remaining(done,tuning) if router is not None else 0.:.1f}s；{router.crosswalk_parking_block_reason(done,tuning) if router is not None else 'no_router'}", (0, 220, 255)),
                (f"路径：{self.vision.source}  {mode}  可信度{path.confidence:.2f}", (0, 255, 0)),
                (f"目标{tuning.fixed_speed_m_s:.2f}  输出{linear:.2f}m/s  转向{angular:+.2f}rad/s", (255, 255, 255)),
                (f"采集{self._capture_fps:.1f} 处理{self._process_fps:.1f} 显示{self._display_fps:.1f}fps 图龄{age*1000:.0f}ms", (255, 255, 255)),
                (f"小窗={self.vision.preview_kind}；无定位{loss_age:.2f}/{tuning.search_max_seconds:.2f}s；Q退出", (255, 200, 80)),
            ]
            debug = base.draw_overlay(self.vision.last_debug, labels, font_size=18, line_height=25)
            self._show_patrol_image(debug)

    def _show_patrol_image(self, debug):
        try:
            cv2.imshow("WheelLeg Race Vision", debug)
            self._displayed_count += 1
            if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q"), 27):
                self.request_exit()
        except cv2.error as error:
            self._debug_window_ready = False
            self.get_logger().error(f"车载显示失败：{error}")


def main(args=None):
    node = None
    exiting = threading.Event()
    def stop(_signum, _frame):
        exiting.set()
        if node is not None:
            node.request_exit()
    old_int = signal.signal(signal.SIGINT, stop)
    old_term = signal.signal(signal.SIGTERM, stop)
    base.rclpy.init(args=args, signal_handler_options=base.SignalHandlerOptions.NO)
    try:
        node = PatrolTestNode()
        while base.rclpy.ok() and not exiting.is_set() and not node.exit_requested:
            try:
                base.rclpy.spin_once(node, timeout_sec=.05)
            except Exception as error:
                if not base.rclpy.ok() or exiting.is_set():
                    break
                # A callback fault is a zero-command/operator-wait condition,
                # not permission to silently drop the node or blindly resume.
                node._wait_for_operator("ROS回调异常")
                node.get_logger().error(f"PATROL_CALLBACK_FAULT 节点保持运行、等待人工：{type(error).__name__}: {error}")
    finally:
        if node is not None:
            node.get_logger().warn(f"PATROL_PROCESS_EXIT signal={int(exiting.is_set())} requested={int(node.exit_requested)} ros_ok={int(base.rclpy.ok())}")
            node.close()
            recorder=getattr(node,"_patrol_recorder",None)
            if recorder is not None:recorder.close()
            node.destroy_node()
        if base.rclpy.ok():
            base.rclpy.shutdown()
        signal.signal(signal.SIGINT, old_int)
        signal.signal(signal.SIGTERM, old_term)


if __name__ == "__main__":
    main()
