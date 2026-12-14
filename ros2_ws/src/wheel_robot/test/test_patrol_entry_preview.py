from dataclasses import replace
import numpy as np
import pytest
from patrol_contour_runtime import PatrolTuning,PathEstimate,RoundaboutRouter
from patrol_dash_entry import DashObservation,_path,match_entry_dashes,entry_preview_turn
from test_patrol_contour import load_actual_vision_module,make_node,node_module


def sparse(x=100.):
    return PathEstimate(True,points=np.array([[x-40.,65.],[x,105.]]))


@pytest.mark.parametrize("x",[40.,100.,140.,160.,190.,240.])
def test_preview_feedback_reduces_left_turn_as_branch_moves_right(x):
    t=PatrolTuning();w=entry_preview_turn(sparse(x),320,240,t)
    assert 0. <= w <= min(t.roundabout_entry_turn_rad_s,t.max_turn_rad_s)
    if x>=240:assert w==0.
    if 100<=x<=190:assert w>0.  # a centred tip can still head left ahead


@pytest.mark.parametrize("path",[None,PathEstimate(False),PathEstimate(True),
    PathEstimate(True,points=np.array([[np.nan,50.],[100.,90.]])),
    PathEstimate(True,points=np.array([[90.,50.],[100.,55.]]))])
def test_missing_or_bad_guide_does_not_create_preview(path):
    assert entry_preview_turn(path,320,240,PatrolTuning()) is None


def test_real_far_fork_updates_preview_without_claiming_near_route(monkeypatch):
    m=load_actual_vision_module(monkeypatch);v=m.PatrolVision();t=PatrolTuning()
    v.router._phase("ENTRY",1.);v.ring_phase="ENTRY"
    v.router.started_at=1.;v.router.last_time=1.
    branch=_path([[61.3,66.9],[109.9,100.3]],320,240,t,"vv_left_curved_dashes")
    assert not branch.route_observed
    cue=[DashObservation(valid=True,blocks=4,branch=branch)]
    monkeypatch.setattr(m,"detect_vv_dashes_compatible",lambda *a,**kw:cue[0])
    frame=np.full((240,320,3),245,np.uint8)
    v.estimate(frame,t,1.05)
    assert v.entry_preview is branch and v.entry_dash_anchor[0]==1.05
    assert v.entry_sparse_frames==1 and not v.router.entry_dash_proven
    assert v.ring_memory.path is None and not v.router.ring_route_acquired
    cue[0]=DashObservation();v.estimate(frame,t,1.1)
    assert v.entry_preview is None and v.entry_sparse_frames==0
    assert not v.router.entry_dash_proven


def test_matching_real_perspective_change_is_entry_only():
    t=PatrolTuning()
    guide=_path([[143.,97.6],[196.2,168.5]],320,240,t,"guide")
    cue=DashObservation(block_points=((141.7,109.),(197.,186.)))
    assert match_entry_dashes(cue,guide,320,240,t) is None
    got=match_entry_dashes(cue,guide,320,240,t,entry_preview=True)
    assert got is not None and got.points.tolist()==[[141.7,109.],[197.,186.]]


def test_far_partial_pair_stays_preview_and_rejects_exit():
    t=PatrolTuning();guide=_path([[126.1,69.9],[177.5,112.3]],320,240,t,"guide")
    cue=DashObservation(block_points=((188.,70.7),(242.8,119.7)))
    # Excessive horizontal movement cannot be made into a match.
    assert match_entry_dashes(cue,guide,320,240,t,entry_preview=True) is None
    cue.block_points=((130.,74.),(182.,119.))
    got=match_entry_dashes(cue,guide,320,240,t,entry_preview=True)
    assert got is not None and not got.route_observed and not got.route_locked
    cue.exit_branch=PathEstimate(True)
    assert match_entry_dashes(cue,guide,320,240,t,entry_preview=True) is None


def test_main_chain_pixels_cannot_become_entry_preview():
    t=PatrolTuning();guide=sparse()
    main=_path([[100.,65.],[100.,105.],[100.,190.]],320,240,t,"main")
    cue=DashObservation(valid=True,main=main,block_points=((100.,65.),(100.,105.),(100.,190.)))
    assert match_entry_dashes(cue,guide,320,240,t,entry_preview=True) is None


def test_real_node_centered_preview_keeps_forward_without_fixed_left_yaw(node_module,monkeypatch):
    n,commands=make_node(node_module,monkeypatch)
    monkeypatch.setattr(node_module.base,"PROCESS_WIDTH",320,raising=False)
    monkeypatch.setattr(node_module.base,"PROCESS_HEIGHT",240,raising=False)
    r=RoundaboutRouter();r._phase("ENTRY",9.9);n.vision.router=r
    n.vision.entry_preview=PathEstimate(True,points=np.array([[180.,65.],[180.,105.]]))
    n.vision.estimate=lambda *a,**kw:PathEstimate(False)
    n.patrol_controller.last_command=(.3,0.);n.patrol_controller.last_time=9.97
    n._run_control_cycle()
    assert commands[-1][0]>0. and commands[-1][1]==0.
    assert r.phase=="ENTRY" and not r.entry_dash_proven and r.completed==0


@pytest.mark.parametrize("gain",[0.,-1.,5.1,float("nan")])
def test_preview_gain_validation(gain):
    with pytest.raises(ValueError):replace(PatrolTuning(),ring_entry_preview_gain=gain).validate()
