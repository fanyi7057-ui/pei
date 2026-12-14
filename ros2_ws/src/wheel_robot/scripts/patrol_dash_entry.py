#!/usr/bin/env python3
"""VV ringEntryMeasure adapted to ROS image coordinates, not VV motor/PWM.

Source: user-supplied vv/src/NewTrack/NewTrack.cpp ringEntryMeasure.
Black = nonzero events; white is an independently verified neutral road mask.
Measurements use an 80x56 reference grid like VV. No secondary state machine.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from patrol_contour_runtime import PathEstimate, path_errors, observed_route


@dataclass
class DashObservation:
    valid: bool = False
    blocks: int = 0
    raw_blocks: int = 0
    sided_blocks: int = 0
    near_ratio: float = 0.
    main: PathEstimate = field(default_factory=lambda: PathEstimate(False))
    branch: PathEstimate = field(default_factory=lambda: PathEstimate(False))
    exit_branch: PathEstimate = field(default_factory=lambda: PathEstimate(False))
    reason: str = "no_dash_blocks"
    mask_source: str = "corrected"
    block_points: tuple = ()
    entry_match_status: str = "not_checked"


def _path(points,width,height,tuning,reason):
    points=np.asarray(points,dtype=float).reshape(-1,2)
    if len(points)<2:
        return PathEstimate(False,reason=reason+"_short")
    result=PathEstimate(True,confidence=.8,points=points,reason=reason)
    result.error,result.near_error,result.mid_error,result.far_error=path_errors(points,width,height,tuning)
    result.route_observed=observed_route(result,width,height,tuning)
    return result


def detect_vv_dashes(events,white,tuning,reference_x_ratio=None, tracking_entry=False):
    """VV's small dark blocks + white sides + x spread + vertical gaps.

    Unlike the original global x-range check, score separate columns: a
    second curved branch must not invalidate a legitimate straight dash chain.
    Thresholds are in the reference grid, never reused as ROS speed units.
    """
    result=DashObservation()
    height,width=events.shape
    black=cv2.resize(events,(80,56),interpolation=cv2.INTER_AREA)>=96
    road=cv2.resize(white,(80,56),interpolation=cv2.INTER_AREA)>=160
    black[:int(56*tuning.vv_dash_roi_top_ratio)]=False
    black[int(56*tuning.vv_dash_roi_bottom_ratio):]=False
    count,_,stats,centers=cv2.connectedComponentsWithStats(black.astype(np.uint8),8)
    result.raw_blocks=count-1
    candidates=[]
    for i in range(1,count):
        x,y,bw,bh,area=stats[i]
        cx,cy=centers[i]
        standard = 3 <= area <= 70 and 1 <= bw <= 12 and 1 <= bh <= 14
        # Perspective enlarges genuine blocks in the lower half of the image.
        near_block = cy >= 28 and 3 <= area <= 95 and 1 <= bw <= 14 and 1 <= bh <= 14
        if not (standard or near_block):
            continue
        left=int(np.floor(cx-bw/2-2))
        right=int(np.ceil(cx+bw/2+2))
        row=int(round(cy))
        if left<0 or right>=80 or not road[row,left] or not road[row,right]:
            continue
        candidates.append((float(cx),float(cy),int(bh)))
    result.sided_blocks=len(candidates)
    candidates=sorted(candidates,key=lambda c:c[1],reverse=True)[:40]
    result.block_points = tuple((x*width/80, y*height/56) for x,y,_ in candidates)
    if len(candidates)<tuning.vv_dash_min_blocks:
        result.reason="vv_few_white_sided_blocks"
        return result
    seed=80*(tuning.target_x_ratio if reference_x_ratio is None else float(np.clip(reference_x_ratio,.20,.80)))
    best=None
    short_main=None
    # One block per horizontal band; do not double-count two fork branches.
    for anchor in candidates:
        column=sorted((c for c in candidates if abs(c[0]-anchor[0])<=tuning.vv_dash_max_x_spread_px80/2),key=lambda c:c[1])
        rows=[]
        for c in column:
            if rows and c[1]-rows[-1][1]<max(c[2],rows[-1][2]):
                if abs(c[0]-anchor[0])<abs(rows[-1][0]-anchor[0]):
                    rows[-1]=c
            else:
                rows.append(c)
        if len(rows)<max(3,tuning.vv_dash_min_blocks-1):
            continue
        gaps=sum(b[1]-(a[1]+a[2])>=tuning.vv_dash_min_gap_rows56 for a,b in zip(rows,rows[1:]))
        if gaps*2<len(rows)-1:
            continue
        score=(len(rows)+np.ptp([c[1] for c in rows])/56
               -abs(rows[-1][0]-seed)/20-np.std([c[0] for c in rows])/4)
        if len(rows) >= tuning.vv_dash_min_blocks:
            if best is None or score>best[0]:
                best=(score,rows)
        elif short_main is None or score>short_main[0]:
            short_main=(score,rows)
    short = best is None
    if short:
        best = short_main
    if best is None:
        result.reason="vv_column_or_gap_reject"
        return result
    rows=best[1]
    main=np.asarray([(x*width/80,y*height/56) for x,y,_ in rows])
    result.main=_path(main,width,height,tuning,"vv_main_dashes")
    result.blocks=len(rows)
    result.near_ratio=max((y+h/2)/56 for _,y,h in rows)
    # Verify gaps on source pixels: low-resolution aliasing of a solid line
    # must not manufacture independent dash blocks.
    source_gaps=0
    for first,second in zip(rows,rows[1:]):
        y0=int((first[1]+first[2]/2)*height/56)+1
        y1=int((second[1]-second[2]/2)*height/56)
        if y1<=y0:
            continue
        xs=np.linspace(first[0],second[0],y1-y0)*width/80
        gaps=[]
        for y,x in zip(range(y0,y1),xs):
            x=int(round(x));lo=max(0,x-1);hi=min(width,x+2)
            gaps.append(np.mean(events[y,lo:hi]>0)<.25 and np.mean(white[y,lo:hi]>0)>.5)
        source_gaps+=bool(gaps and np.mean(gaps)>=.5)
    if source_gaps*2<len(rows)-1:
        result.reason="vv_source_gaps_reject"
        return result
    # Compare only within the main chain's observed row span. A detached
    # near block must not reverse the inferred direction by extrapolation.
    branch = []
    for x, y, _ in candidates:
        if main[0, 1] <= y*height/56 <= main[-1, 1]:
            gap = np.interp(y*height/56, main[:, 1], main[:, 0]) - x*width/80
            if .035*width <= gap <= .45*width:
                branch.append((x*width/80, y*height/56, gap))
    branch.sort(key=lambda point: point[1])
    direction = ""
    if len(branch) >= 2 and branch[-1][1]-branch[0][1] >= .10*height:
        changes = np.diff([point[2] for point in branch])
        delta = branch[-1][2]-branch[0][2]
        if delta <= -.0375*width and np.all(changes <= 0):
            direction = "entry"
        elif delta >= .0375*width and np.all(changes >= 0):
            direction = "exit"
    # A short main chain is evidence only with an independently measured fork.
    near_limit = tuning.vv_dash_entry_near_ratio
    if short and direction:
        near_limit = max(.54, near_limit-.08)
    if tracking_entry and direction == "entry":
        # When yaw moves the straight chain out of the near field, permit
        # a shorter main chain reach when the fork direction is measured.
        near_limit = min(near_limit, .45)
    if result.near_ratio < near_limit or (short and not direction):
        result.reason = "vv_column_or_gap_reject" if short else "vv_dashes_not_near"
        result.blocks = 0
        return result
    result.valid = True
    result.reason = "vv_dash_hit"
    if direction:
        curve = _path(np.asarray(branch)[:, :2], width, height, tuning, "vv_left_curved_dashes")
        if direction == "entry":
            curve.route_locked = True
            result.branch = curve
            result.reason = "vv_entry_diverging_left"
        else:
            result.exit_branch = curve
            result.reason = "vv_exit_converging_left"
    return result


def detect_vv_dashes_compatible(events,white,tuning,reference_x_ratio=None,legacy_events=None,tracking_entry=False):
    """Try corrected pixels first; retain valid legacy chain when needed."""
    result=detect_vv_dashes(events,white,tuning,reference_x_ratio,tracking_entry)
    if (not result.valid or (tracking_entry and not result.branch.valid
                             and not result.exit_branch.valid)) and legacy_events is not None:
        legacy=detect_vv_dashes(legacy_events,white,tuning,reference_x_ratio,tracking_entry)
        if legacy.valid and (not result.valid or legacy.branch.valid):
            legacy.mask_source="legacy_compatible"
            return legacy
    return result


def match_entry_dashes(observation, guide, width, height, tuning, *, entry_preview=False):
    """Match fresh pixels to the entry branch through bounded camera motion."""
    observation.entry_match_status = "no_recent_guide"
    if guide is None or guide.points is None:
        return None
    if observation.exit_branch.valid:
        observation.entry_match_status = "exit_fork_excluded"
        return None
    reference = guide.points[np.argsort(guide.points[:, 1])]
    if len(reference) < 2 or not np.isfinite(reference).all():
        return None
    main = observation.main
    main_points = main.points if observation.valid and main.valid else None
    blocks = []
    for x, y in observation.block_points:
        if main_points is not None and main_points[0, 1] <= y <= main_points[-1, 1]:
            if np.interp(y, main_points[:, 1], main_points[:, 0])-x < .04*width:
                continue
        blocks.append((x,y))
    matches = {}
    transforms = [(scale, shift) for scale in ((.85, 1., 1.15, 1.30) if entry_preview else (1.,))
                  for shift in ((-.025, 0., .025, .05, .075) if entry_preview else (0., .025, .05, .075))]
    for scale_y, shift_y in transforms:
        candidates = []
        for x,y in blocks:
            reference_y = reference[0,1]+(y-reference[0,1]-shift_y*height)/scale_y
            padding = .035*height if entry_preview else 0.
            if reference[0,1]-padding <= reference_y <= reference[-1,1]+padding:
                dx=x-np.interp(reference_y, reference[:,1], reference[:,0])
                if abs(dx) <= .14*width:
                    candidates.append((x,y,dx))
        for _,_,shift in candidates:
            group=tuple(sorted((x,y) for x,y,dx in candidates if abs(dx-shift) <= .025*width))
            group=tuple(sorted(group,key=lambda point:point[1]))
            if len(group)<2 or np.min(np.diff([p[1] for p in group])) < .035*height:
                continue
            candidate=_path(np.asarray(group),width,height,tuning,"vv_entry_tracked_dashes")
            if (candidate.route_observed or (np.ptp(candidate.points[:,1]) >= .10*height
                                            and (entry_preview or np.max(candidate.points[:,1]) >= .55*height))):
                matches[group]=candidate
    # The same chain can produce short subsets under different row shifts.
    maximal=[key for key in matches if not any(set(key)<set(other) for other in matches)]
    if len(maximal)!=1:
        observation.entry_match_status="ambiguous_dash_match" if maximal else "no_matching_dash_pair"
        return None
    candidate=matches[maximal[0]]
    observation.entry_match_status="matched_observed_route" if candidate.route_observed else "matched_sparse_branch"
    candidate.route_locked=candidate.route_observed
    return candidate



def current_entry_branch(observation,anchor,now,width,height,tuning):
    """Fresh fork pixels or a fresh match; a timestamp alone is insufficient."""
    branch=observation.branch
    if branch.valid and branch.points is not None:
        points=np.asarray(branch.points)
        if len(points)>=2 and np.isfinite(points).all() and np.ptp(points[:,1])>=.10*height:
            observation.entry_match_status="current_fork_pixels"
            return branch
    if anchor is not None and 0<=now-anchor[0]<=tuning.ring_entry_evidence_seconds:
        return match_entry_dashes(observation,anchor[1],width,height,tuning)
    observation.entry_match_status="no_current_entry_pixels"
    return None


class ApproachMainTracker:
    """Associate currently observed main-chain pixels only during APPROACH."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.path=None
        self.at=None
        self.reason="inactive"

    def expire(self,now,tuning):
        if self.at is not None and not 0 <= now-self.at <= tuning.ring_entry_evidence_seconds:
            self.reset()

    def update(self,observation,now,width,height,tuning,events=None,white=None):
        self.expire(now,tuning)
        if observation.reason=="vv_source_gaps_reject":
            self.reason="source_gap_rejected"
            return None
        main=observation.main
        if self.path is not None and not main.valid and len(observation.block_points)>=3:
            points=np.array(sorted(observation.block_points,key=lambda p:p[1]))
            if np.min(np.diff(points[:,1])) >= .035*height:
                fit=np.polyfit(points[:,1],points[:,0],1)
                if np.max(np.abs(points[:,0]-np.polyval(fit,points[:,1]))) <= .025*width:
                    main=_path(points,width,height,tuning,"approach_sparse_main_pixels")
        usable=(main.valid and main.route_observed and main.points is not None and len(main.points)>=3)
        if self.path is None:
            # A previously latched ring cue is not permission to seed from noise.
            if usable and observation.valid:
                self.path,self.at=main,now
                self.reason="observed_main"
                return main
            if not (observation.valid and main.valid and main.points is not None and len(main.points)>=3):
                self.reason="no_main_reference"
                return None
        if self.path is not None and usable and (observation.valid or max(
                abs(main.near_error-self.path.near_error),abs(main.mid_error-self.path.mid_error))
                <= tuning.roundabout_entry_path_delta):
            self.path,self.at=main,now
            self.reason="observed_main"
            return main
        # Fork classification may disappear while the straight chain stays
        # visible. Associate white-sided blocks with the recent main, without
        # publishing the cached template as a newly observed route.
        reference=self.path if self.path is not None else main
        ref=reference.points[np.argsort(reference.points[:,1])]
        blocks=list(observation.block_points)
        if events is not None and white is not None:
            # Near dashes can exceed VV's tiny reference-grid block size.
            # Keep measured full-resolution centers, still white-sided and
            # close to the main template; never add synthetic near points.
            count,_,stats,centers=cv2.connectedComponentsWithStats((events>0).astype(np.uint8),8)
            for i in range(1,count):
                x,y,cw,ch,area=stats[i]
                cx,cy=centers[i]
                if not (3<=cw<=.22*width and 3<=ch<=.30*height and area>=8 and area>=.20*cw*ch):
                    continue
                left,right=int(x)-3,int(x+cw)+2
                row=int(round(cy))
                if 0<=left<right<width and white[row,left]>0 and white[row,right]>0:
                    blocks.append((float(cx),float(cy)))
        candidates=[]
        slope=float(np.polyfit(ref[-3:,1],ref[-3:,0],1)[0])
        for x,y in blocks:
            if ref[0,1] <= y <= min(height-1,ref[-1,1]+.30*height):
                predicted=(float(np.interp(y,ref[:,1],ref[:,0])) if y<=ref[-1,1]
                           else float(ref[-1,0]+slope*(y-ref[-1,1])))
                dx=abs(x-predicted)
                if dx <= .06*width:
                    candidates.append((y,dx,x))
        bands=[]
        for candidate in sorted(candidates):
            if not bands or candidate[0]-bands[-1][0][0] >= .035*height:
                bands.append([])
            bands[-1].append(candidate)
        points=[]
        for band in bands:
            ranked=sorted(band,key=lambda p:p[1])
            if (len(ranked)>1 and ranked[1][1]-ranked[0][1] < .015*width
                    and abs(ranked[1][2]-ranked[0][2]) > .035*width):
                continue  # two equally plausible branches: do not guess
            y,dx,x=ranked[0]
            points.append((x,y,dx))
        if len(points)>=3:
            current=_path(np.array(points)[:,:2],width,height,tuning,"approach_main_tracked_pixels")
            if current.route_observed:
                self.path,self.at=current,now
                self.reason="matched_current_pixels"
                return current
        self.reason="no_current_main_pixels"
        return None


def entry_preview_turn(path, width, height, tuning):
    """Aim at currently measured branch pixels, without extrapolating a near route.

    None means no fresh guide. Position and multi-point heading jointly steer
    toward the branch; centring one point does not mean the bend is aligned.
    The caller supplies only this frame's direct or uniquely matched branch.
    """
    if path is None or not path.valid or path.points is None:
        return None
    points=np.asarray(path.points,dtype=float).reshape(-1,2)
    if len(points)<2 or not np.isfinite(points).all() or np.ptp(points[:,1])<.10*height:
        return None
    points=points[np.argsort(points[:,1])]
    target_y=min(tuning.ring_entry_preview_y_ratio*height,points[-1,1])
    x=float(np.interp(target_y,points[:,1],points[:,0]))
    error=2*(x/width-tuning.target_x_ratio)
    slope=float(np.polyfit(points[:,1]/height,points[:,0]/width,1)[0])
    heading=float(np.arctan(slope))  # positive: observed route heads left ahead
    return float(np.clip(-tuning.ring_entry_preview_gain*error
                         +tuning.ring_entry_preview_heading_gain*heading,0.,
                         min(tuning.roundabout_entry_turn_rad_s,tuning.max_turn_rad_s)))
