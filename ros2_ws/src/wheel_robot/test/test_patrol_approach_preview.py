from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest

from patrol_contour_runtime import PatrolTuning, PathEstimate, CrosswalkPreview
from patrol_dash_entry import ApproachMainTracker, DashObservation, _path
from test_patrol_contour import load_actual_vision_module, make_node, node_module


def preview_tuning(**changes):
    return replace(PatrolTuning(),crosswalk_independent_stop_enabled=1,
                   crosswalk_preview_enabled=1,crosswalk_min_stripes=5,
                   crosswalk_confirm_frames=3,**changes)


def main_cue(x=160.):
    t=PatrolTuning()
    points=np.array([[x,70.],[x,115.],[x,165.],[x,210.]])
    main=_path(points,320,240,t,"test_main")
    return DashObservation(valid=True,blocks=4,main=main,block_points=tuple(map(tuple,points)),reason="vv_dash_hit")


def test_approach_uses_main_when_branch_is_not_classified(monkeypatch):
    m=load_actual_vision_module(monkeypatch);v=m.PatrolVision()
    v.router._phase("APPROACH",0.)
    v.router.started_at=0.
    monkeypatch.setattr(v.router,"observe",lambda *a,**kw:None)
    cue=main_cue()
    monkeypatch.setattr(m,"detect_vv_dashes_compatible",lambda *a,**kw:cue)
    path=v.estimate(np.full((240,320,3),245,np.uint8),PatrolTuning(),.1)
    assert path.valid and path.reason=="approach_main_dash"
    assert abs(path.error)<.01 and not cue.branch.valid


def test_main_tracker_matches_current_three_blocks_without_fork_classification():
    tracker=ApproachMainTracker();t=PatrolTuning()
    assert tracker.update(main_cue(),.1,320,240,t) is not None
    cue=DashObservation(block_points=((161.,90.),(161.,150.),(161.,210.)),reason="vv_few_white_sided_blocks")
    guide=tracker.update(cue,.2,320,240,t)
    assert guide is not None and guide.route_observed
    assert tracker.at==.2 and np.allclose(guide.points[:,0],161.)


def test_missing_pixels_never_publish_or_renew_cached_main():
    tracker=ApproachMainTracker();t=PatrolTuning()
    tracker.update(main_cue(),.1,320,240,t)
    assert tracker.update(DashObservation(),.2,320,240,t) is None
    assert tracker.at==.1
    assert tracker.update(DashObservation(),.46,320,240,t) is None
    assert tracker.path is None and tracker.at is None


def test_equally_plausible_branches_do_not_get_guessed_as_main():
    tracker=ApproachMainTracker();t=PatrolTuning()
    tracker.update(main_cue(),.1,320,240,t)
    cue=DashObservation(block_points=tuple((x,y) for y in (90.,150.,210.) for x in (150.,170.)))
    assert tracker.update(cue,.2,320,240,t) is None
    assert tracker.at==.1


def test_rejected_source_gaps_cannot_renew_main_template():
    tracker=ApproachMainTracker();t=PatrolTuning();cue=main_cue()
    tracker.update(cue,.1,320,240,t)
    cue.reason="vv_source_gaps_reject"
    assert tracker.update(cue,.2,320,240,t) is None
    assert tracker.at==.1


def test_fresh_full_resolution_near_blocks_can_complete_partial_main():
    tracker=ApproachMainTracker();t=PatrolTuning()
    points=np.array([[160.,60.],[160.,95.],[160.,130.]])
    cue=DashObservation(valid=True,main=_path(points,320,240,t,"partial"),
                        block_points=tuple(map(tuple,points)),reason="vv_dash_hit")
    events=np.zeros((240,320),np.uint8)
    events[184:216,151:170]=255
    white=np.full_like(events,255);white[events>0]=0
    guide=tracker.update(cue,.1,320,240,t,events,white)
    assert guide is not None and guide.route_observed
    assert np.max(guide.points[:,1])>190


def test_preview_needs_two_new_frames_and_expires_after_misses():
    p=CrosswalkPreview();t=preview_tuning()
    p.observe(True,1.,t,True)
    p.observe(True,1.,t,True)
    assert p.frames==1 and not p.active(1.,t)
    p.observe(True,1.05,t,True)
    assert p.active(1.05,t)
    p.observe(False,1.10,t,True)
    assert p.frames==0 and p.active(1.5,t)
    assert not p.active(1.56,t)
    p.observe(True,2.,t,True)
    assert not p.active(2.,t)


@pytest.mark.parametrize("allowed",[False,True])
def test_preview_cannot_survive_ring_block_or_disabled_switch(allowed):
    p=CrosswalkPreview();t=preview_tuning()
    p.observe(True,1.,t,True);p.observe(True,1.05,t,True)
    assert p.active(1.1,t)
    if allowed:t=replace(t,crosswalk_preview_enabled=0)
    p.observe(True,1.15,t,allowed)
    assert not p.active(1.15,t) and p.frames==0


def test_preview_frame_gap_cannot_accumulate_confirmation():
    p=CrosswalkPreview();t=preview_tuning()
    p.observe(True,1.,t,True);p.observe(True,1.4,t,True)
    assert p.frames==1 and not p.active(1.4,t)


def test_node_preview_slows_before_stop_without_taking_steering(node_module,monkeypatch):
    from patrol_contour_runtime import RoundaboutRouter
    node,commands=make_node(node_module,monkeypatch)
    t=preview_tuning();node.patrol_tuning=t
    r=RoundaboutRouter();r.started_at=0.;r.distance=.2
    node.vision.router=r
    p=CrosswalkPreview();node.vision.crosswalk_preview=p
    node.vision.estimate=lambda *a,**kw:PathEstimate(True,-.1,.9,source="black",route_observed=True)
    node.patrol_controller.last_command=(.65,.1)
    node.patrol_controller.last_time=9.95
    node._last_command=(.65,.1)
    clock=[10.];monkeypatch.setattr(node_module.time,"monotonic",lambda:clock[0])
    p.observe(True,9.95,t,True)
    for i in range(18):
        now=10.+i*.05;clock[0]=now
        p.observe(True,now,t,True)
        node._frame_sequence+=1;node._latest_frame_time=now
        node._run_control_cycle()
    assert 0.<commands[-1][0]<=t.crosswalk_preview_speed_m_s
    assert commands[-1][1]>=0. and r.phase=="SEEK"
    assert r.parking_stop_count==r.crosswalk_count==0 and not r.finish_authorized


@pytest.mark.parametrize("changes",[
    {"crosswalk_preview_enabled":2},{"crosswalk_preview_speed_m_s":0.},
    {"crosswalk_preview_confirm_frames":1},{"crosswalk_preview_confirm_frames":2.5},
    {"crosswalk_preview_roi_top_ratio":.60},{"crosswalk_preview_hold_seconds":0.},
    {"crosswalk_preview_hold_seconds":1.1},
])
def test_preview_bad_parameters_are_rejected(changes):
    with pytest.raises(ValueError):replace(preview_tuning(),**changes).validate()
