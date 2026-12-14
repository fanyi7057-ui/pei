from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from patrol_contour_runtime import PatrolTuning,PathEstimate,RoundaboutRouter,ApproachMainRecovery
from patrol_dash_entry import DashObservation,current_entry_branch,ApproachMainTracker,_path
from test_patrol_contour import make_node,node_module


def tuning(**kw):
    return replace(PatrolTuning(),ring_approach_handoff_enabled=1,**kw)


def main(error=.35):
    return PathEstimate(True,error,.9,near_error=error,mid_error=error,far_error=error,
                        source="black",reason="approach_main_dash",route_observed=True)


def test_main_memory_ignores_search_and_branch_paths():
    guard=ApproachMainRecovery();t=tuning()
    guard.observe(main(),"APPROACH",1.,t)
    assert guard.correction(1.05,t)<0.
    branch=replace(main(-.7),reason="line_hard_turn_centering")
    guard.observe(branch,"APPROACH",1.1,t)
    assert guard.last_main_at==1. and guard.turn<0.
    assert guard.correction(1.31,t)==0.
    assert guard.observe(PathEstimate(False),"APPROACH",1.41,t)


def test_main_recovery_without_reference_never_invents_left_direction():
    guard=ApproachMainRecovery();t=tuning()
    assert not guard.observe(PathEstimate(False),"APPROACH",1.,t)
    assert guard.active and guard.correction(1.,t)==0.
    assert guard.observe(PathEstimate(False),"APPROACH",1.31,t)


@pytest.mark.parametrize("phase",["ENTRY","FOLLOW","EXIT","CW_STOP","FINISH_RUN"])
def test_entry_and_other_tasks_clear_main_recovery(phase):
    guard=ApproachMainRecovery();t=tuning()
    guard.observe(main(),"APPROACH",1.,t)
    guard.observe(PathEstimate(False),"APPROACH",1.1,t)
    guard.observe(PathEstimate(False),phase,1.2,t)
    assert not guard.active and guard.last_main_at is None


def make_approach_node(module,monkeypatch):
    node,commands=make_node(module,monkeypatch)
    node.patrol_tuning=tuning()
    r=RoundaboutRouter();r.started_at=0.;r.distance=.2;r._phase("APPROACH",9.9)
    node.vision.router=r
    clock=[10.];path=[main()]
    monkeypatch.setattr(module.time,"monotonic",lambda:clock[0])
    node.vision.estimate=lambda *a,**kw:path[0]
    node.patrol_controller.last_time=9.95
    node.patrol_controller.last_valid_at=9.95
    node.patrol_controller.last_command=(.3,0.)
    node._last_command=(.3,0.)
    def cycle(at):
        clock[0]=at;node._frame_sequence+=1;node._latest_frame_time=at
        node._run_control_cycle()
    return node,commands,r,path,cycle


def test_real_node_missing_main_never_becomes_early_left_probe(node_module,monkeypatch):
    node,commands,r,path,cycle=make_approach_node(node_module,monkeypatch)
    cycle(10.)
    assert node.patrol_controller.straight_limited
    path[0]=PathEstimate(False,reason="line_too_few_bands")
    for at in (10.05,10.1,10.2,10.3,10.4,10.5,10.8,11.):cycle(at)
    assert all(w<=0. for v,w in commands[1:])
    assert all(v<=node.patrol_tuning.search_recovery_speed_m_s for v,w in commands[1:])
    assert commands[-1][1]<0.  # original bounded search follows the last measured main direction
    assert node._approach_recovery.reason=="handoff_expired" and not node._approach_recovery.active
    assert r.phase=="SEEK" and r.ring_release_source=="approach_main_lost"
    assert r.entry_search_until==0. and not r.entry_search_active(11.,node.patrol_tuning)
    assert r.completed==0 and not any(r.course.rings)
    assert node.patrol_controller.last_valid_at==10.
    assert node.patrol_controller.loss_age(11.)>=1.


def test_real_node_generic_path_cannot_update_main_recovery_turn(node_module,monkeypatch):
    node,commands,r,path,cycle=make_approach_node(node_module,monkeypatch)
    cycle(10.)
    path[0]=replace(main(-.8),reason="line_hard_turn_centering")
    for at in (10.05,10.1,10.2):cycle(at)
    assert node._approach_recovery.last_main_at==10.
    assert all(w<=0. for v,w in commands[1:])


def test_missing_main_cannot_renew_original_hard_loss_budget(node_module,monkeypatch):
    node,commands,r,path,cycle=make_approach_node(node_module,monkeypatch)
    waits=[];node._wait_for_operator=waits.append
    cycle(10.);path[0]=PathEstimate(False)
    for i in range(1,100):cycle(10.+i*.1)
    assert node.patrol_controller.fault_latched and commands[-1]==(0.,0.)
    assert waits


def test_real_main_reacquisition_releases_bridge(node_module,monkeypatch):
    node,commands,r,path,cycle=make_approach_node(node_module,monkeypatch)
    cycle(10.);path[0]=PathEstimate(False);cycle(10.05)
    assert node._approach_recovery.active
    path[0]=main(-.2)
    for at in (10.1,10.15,10.2):cycle(at)
    assert not node._approach_recovery.active and commands[-1][0]>.0
    assert r.phase=="APPROACH"


def test_fresh_sparse_left_pixels_can_authorize_probe_without_extra_frames():
    t=tuning();points=np.array([[80.,110.],[100.,160.]])
    branch=PathEstimate(True,points=points,route_observed=False)
    obs=DashObservation(valid=True,blocks=4,branch=branch)
    proof=current_entry_branch(obs,None,.2,320,240,t)
    assert proof is branch and obs.entry_match_status=="current_fork_pixels"
    r=RoundaboutRouter();r._phase("APPROACH",0.);r.first_marker_distance=0.
    r.distance=t.ring_entry_advance_m+.01;r.entry_left_seen_at=.1
    r._observe_vv_entry(obs,.2,t,.1,.01,(.3,0.),entry_ready=True)
    assert r.phase=="ENTRY"


def test_timestamp_without_current_entry_pixels_cannot_start_probe():
    t=tuning();r=RoundaboutRouter();r._phase("APPROACH",0.)
    r.first_marker_distance=0.;r.distance=t.ring_entry_advance_m+.01;r.entry_left_seen_at=.1
    r._observe_vv_entry(DashObservation(),.2,t,.1,.01,(.3,0.),entry_ready=False)
    assert r.phase=="APPROACH"
    old=PathEstimate(True,points=np.array([[80.,110.],[100.,160.]]))
    assert current_entry_branch(DashObservation(),(.1,old),.2,320,240,t) is None


def test_stale_or_invalid_entry_anchor_does_not_create_current_pixels():
    t=tuning();obs=DashObservation()
    old=PathEstimate(True,points=np.array([[80.,110.],[100.,160.]]))
    assert current_entry_branch(obs,(.1,old),.46,320,240,t) is None
    obs.branch=PathEstimate(True,points=np.array([[np.nan,110.],[100.,160.]]))
    assert current_entry_branch(obs,None,.2,320,240,t) is None


def test_transient_seek_keeps_reference_only_until_original_expiry():
    tracker=ApproachMainTracker();t=tuning()
    points=np.array([[160.,70.],[160.,115.],[160.,165.],[160.,210.]])
    cue=DashObservation(valid=True,blocks=4,main=_path(points,320,240,t,"main"),reason="vv_dash_hit")
    assert tracker.update(cue,.1,320,240,t) is not None
    tracker.expire(.2,t)
    assert tracker.at==.1 and tracker.path is not None
    tracker.expire(.46,t)
    assert tracker.at is None and tracker.path is None


@pytest.mark.parametrize("kw",[{"ring_approach_handoff_enabled":2},
    {"ring_approach_main_hold_seconds":0.},{"ring_approach_main_hold_seconds":.6},
    {"ring_approach_recovery_speed_m_s":0.},{"ring_approach_recovery_speed_m_s":.4}])
def test_invalid_handoff_settings_rejected(kw):
    with pytest.raises(ValueError):replace(tuning(),**kw).validate()



@pytest.mark.parametrize("fresh",[False,True])
def test_actual_vision_entry_handoff_checks_current_pixels(monkeypatch,fresh):
    from test_patrol_contour import load_actual_vision_module
    module=load_actual_vision_module(monkeypatch)
    vision=module.PatrolVision();r=vision.router;t=tuning()
    r._phase("APPROACH",0.);r.started_at=0.;r.last_time=.1
    r.first_marker_distance=0.;r.distance=.2;r.entry_left_seen_at=.1
    old=PathEstimate(True,points=np.array([[80.,110.],[100.,160.]]),route_observed=False)
    vision.approach_dash_anchor=(.1,old)
    cue=DashObservation(valid=True,blocks=4,branch=old if fresh else PathEstimate(False))
    monkeypatch.setattr(module,"detect_vv_dashes_compatible",lambda *a,**kw:cue)
    vision.motion_command=(.3,0.)
    vision.estimate(np.full((240,320,3),245,np.uint8),t,.2)
    assert (r.phase=="ENTRY") is fresh
    assert vision.entry_ready is fresh
    assert not r.fault


def test_manual_stop_clears_approach_memory(node_module,monkeypatch):
    node,commands,r,path,cycle=make_approach_node(node_module,monkeypatch)
    cycle(10.);path[0]=PathEstimate(False);cycle(10.05)
    assert node._approach_recovery.active
    node.vision.reset_path=lambda *a,**kw:None
    node_module.base.StandGate=lambda **kw:SimpleNamespace(**kw)
    node_module.base.STAND_SETTLE_SECONDS=2.
    node._on_patrol_stop(SimpleNamespace(data=True))
    assert commands[-1]==(0.,0.) and not node._approach_recovery.active
    assert node._approach_recovery.last_main_at is None and r.paused_at is not None
