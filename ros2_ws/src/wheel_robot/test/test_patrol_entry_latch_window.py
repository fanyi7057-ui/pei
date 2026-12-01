from dataclasses import replace
import numpy as np
import pytest
from patrol_contour_runtime import PatrolTuning,RoundaboutRouter,PathEstimate,ApproachMainRecovery
from patrol_dash_entry import DashObservation
from test_patrol_contour import make_node,node_module,load_actual_vision_module


def tuning():
    return replace(PatrolTuning(),ring_approach_handoff_enabled=1)


def fork():
    return DashObservation(valid=True,blocks=4,branch=PathEstimate(True,
        points=np.array([[80.,110.],[100.,160.]]),route_observed=False))


def latched():
    r=RoundaboutRouter();t=tuning()
    r._phase("APPROACH",0.);r.first_marker_distance=0.;r.distance=.03
    r._observe_vv_entry(fork(),1.,t,.1,.01,(.3,0.),entry_ready=True)
    assert r.phase=="APPROACH" and r.entry_latch_valid(1.,t)
    return r,t


def test_left_proof_can_handoff_after_travel_without_same_frame_redetection():
    r,t=latched()
    r.distance=.13
    r._observe_vv_entry(DashObservation(),1.15,t,.1,.01,(.3,0.),entry_ready=False)
    assert r.phase=="ENTRY" and r.entry_detection_reason=="vv_latched_left_handoff"
    assert not r.ring_route_acquired and r.completed==0
    assert r.motion_override(1.16,t)[2]=="roundabout_left_acquire"


@pytest.mark.parametrize("age,travel,valid",[(.349,.10,True),(.351,.10,False),
    (.10,.199,True),(.10,.201,False),(-.01,.10,False),(.10,-.01,False)])
def test_latch_requires_both_time_and_travel_bounds(age,travel,valid):
    r,t=latched();r.distance=.03+travel
    assert r.entry_latch_valid(1.+age,t) is valid


def test_old_or_far_proof_cannot_trigger_left_turn():
    for at,distance in [(1.36,.13),(1.2,.24)]:
        r,t=latched();r.distance=distance
        r._observe_vv_entry(DashObservation(),at,t,.1,.01,(.3,0.),entry_ready=False)
        assert r.phase=="APPROACH" and not r.entry_latch_valid(at,t)


def test_generic_four_blocks_do_not_create_left_entry_receipt():
    r=RoundaboutRouter();t=tuning()
    r.started_at=-t.roundabout_arm_seconds;r.distance=t.roundabout_arm_distance_m;r._phase("SEEK",0.)
    cue=DashObservation(valid=True,blocks=4)
    r._observe_vv_entry(cue,1.,t,.1,.01,(.3,0.),entry_ready=False)
    assert r.phase=="APPROACH" and not r.entry_latch_valid(1.,t)
    r.distance+=.13
    r._observe_vv_entry(cue,1.1,t,.1,.01,(.3,0.),entry_ready=False)
    assert r.phase=="APPROACH" and r.entry_left_seen_at is None


def test_missing_frames_do_not_refresh_receipt_time_or_distance():
    r,t=latched()
    for i in range(1,4):
        r.distance=.03+i*.02
        r._observe_vv_entry(DashObservation(valid=True,blocks=4),1.+i*.08,
                            t,.08,.01,(.3,0.),entry_ready=False)
    assert r.entry_left_seen_at==1. and r.entry_left_seen_distance==.03
    assert not r.entry_latch_valid(1.36,t)


def test_pause_and_converging_exit_clear_entry_receipt():
    r,t=latched();r.pause(1.1)
    assert not r.entry_latch_valid(1.1,t)
    r,t=latched()
    exit_cue=DashObservation(valid=True,blocks=4,exit_branch=PathEstimate(True))
    r._observe_vv_entry(exit_cue,1.1,t,.1,.01,(.3,0.),entry_ready=False)
    assert r.phase=="SEEK" and not r.entry_latch_valid(1.1,t)


def test_real_node_protects_pending_entry_only_while_proof_is_fresh(node_module,monkeypatch):
    node,commands=make_node(node_module,monkeypatch)
    t=tuning();node.patrol_tuning=t
    r=RoundaboutRouter();r.started_at=0.;r._phase("APPROACH",9.9)
    r.first_marker_distance=0.;r.distance=.08
    r.entry_left_seen_at=10.1;r.entry_left_seen_distance=.05
    node.vision.router=r
    node.vision.estimate=lambda *a,**kw:PathEstimate(False)
    guard=node._approach_recovery=ApproachMainRecovery()
    guard.active=True;guard.missing_since=10.
    node.patrol_controller.last_valid_at=9.99
    node.patrol_controller.last_time=10.27
    node.patrol_controller.last_command=(.15,0.)
    node._last_command=(.15,0.)
    clock=[10.32];monkeypatch.setattr(node_module.time,"monotonic",lambda:clock[0])
    node._latest_frame_time=clock[0];node._run_control_cycle()
    assert r.phase=="APPROACH" and guard.reason=="entry_latched_wait_distance"
    assert commands[-1][0]<=.15 and commands[-1][1]==0.
    assert node.patrol_controller.last_valid_at==9.99
    clock[0]=10.5;node._latest_frame_time=clock[0];node._frame_sequence+=1
    node._run_control_cycle()
    assert r.phase=="SEEK" and r.ring_release_source=="approach_main_lost"
    assert not r.entry_search_active(clock[0],t)


def test_real_vision_uses_valid_receipt_without_fabricating_current_branch(monkeypatch):
    m=load_actual_vision_module(monkeypatch);v=m.PatrolVision();t=tuning();r=v.router
    r._phase("APPROACH",0.);r.started_at=0.;r.last_time=.1
    r.first_marker_distance=0.;r.distance=.13
    r.entry_left_seen_at=.1;r.entry_left_seen_distance=.03
    v.approach_dash_anchor=(.1,fork().branch)
    monkeypatch.setattr(m,"detect_vv_dashes_compatible",lambda *a,**kw:DashObservation())
    v.motion_command=(.3,0.)
    v.estimate(np.full((240,320,3),245,np.uint8),t,.2)
    assert r.phase=="ENTRY" and r.entry_detection_reason=="vv_latched_left_handoff"
    assert not v.entry_ready and not v.dash_observation.branch.valid
    assert not r.ring_route_acquired and not r.entry_dash_proven


@pytest.mark.parametrize("value",[0.,-.1,.61])
def test_bad_latch_distance_rejected(value):
    with pytest.raises(ValueError):replace(tuning(),ring_entry_latch_max_distance_m=value).validate()
