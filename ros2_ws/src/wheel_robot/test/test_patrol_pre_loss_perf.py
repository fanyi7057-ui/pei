from dataclasses import replace,fields
from pathlib import Path
import numpy as np
import pytest
import cv2
from patrol_contour_runtime import PatrolTuning,PathEstimate,PreLossBendControl,road_masks
from patrol_contour_line import _blue_runs,observe_blue_road,CornerObservation
from test_patrol_contour import make_node,node_module,load_actual_vision_module


def curve(near=-.082,mid=-.171,far=-.347,confidence=.96):
    return PathEstimate(True,.6*near+.4*mid,confidence,
        near_error=near,mid_error=mid,far_error=far,source="black",route_observed=True,
        points=np.array([[130.,40.],[145.,110.],[155.,210.]]))


def test_strong_far_curve_brakes_on_first_observed_frame():
    g=PreLossBendControl();t=replace(PatrolTuning(),pre_loss_bend_enabled=1)
    g.observe(curve(),1.,t,True)
    assert g.prebrake and not g.reversal


@pytest.mark.parametrize("change",[{"confidence":.5},{"rescue":True},{"handoff":True},
    {"route_observed":False},{"source":"road"},{"valid":False}])
def test_weak_or_missing_line_cannot_request_pre_loss_control(change):
    g=PreLossBendControl();t=replace(PatrolTuning(),pre_loss_bend_enabled=1)
    g.observe(replace(curve(),**change),1.,t,True)
    assert not g.prebrake and not g.reversal


def test_reversal_uses_remaining_time_only_after_braking_old_turn():
    g=PreLossBendControl();t=replace(PatrolTuning(),pre_loss_bend_enabled=1)
    p=curve(.4,.6,.85)
    g.observe(p,1.,t,True)
    assert g.unwind(.6,-1.2,0.,.1,t)==0.
    g.observe(p,1.05,t,True)
    w=g.unwind(.6,-1.2,0.,.1,t)
    assert w==pytest.approx(-.4)
    assert abs(w)+.6<=t.corner_angular_accel_rad_s2*.1+1e-9
    assert g.unwind(.6,-1.2,.2,.04,t)==.2


def test_missing_frame_and_task_transition_reset_reversal_confirmation():
    g=PreLossBendControl();t=replace(PatrolTuning(),pre_loss_bend_enabled=1)
    for at in (1.,1.05):g.observe(curve(.4,.6,.85),at,t,True)
    assert g.reversal
    g.observe(curve(.4,.6,.85),1.1,t,False)
    assert not g.reversal and not g.prebrake
    g.observe(curve(.4,.6,.85),1.15,t,True)
    assert not g.reversal
    g.observe(PathEstimate(False),1.2,t,True)
    assert not g.reversal


def test_node_applies_prebrake_before_large_near_error(node_module,monkeypatch):
    node,cmd=make_node(node_module,monkeypatch)
    node.patrol_tuning=replace(PatrolTuning(),pre_loss_bend_enabled=1)
    node.vision.estimate=lambda *a,**kw:curve()
    node.patrol_controller.last_time=9.95
    node.patrol_controller.last_valid_at=9.95
    node.patrol_controller.last_command=(.65,0.)
    node._last_command=(.65,0.)
    node._run_control_cycle()
    assert node._pre_loss_bend.prebrake
    assert not node.patrol_controller.bend_slow
    assert .3<cmd[-1][0]<.65-.65*.05


def test_straight_line_output_remains_identical(node_module,monkeypatch):
    outputs=[]
    for enabled in (0,1):
        node,cmd=make_node(node_module,monkeypatch)
        node.patrol_tuning=replace(PatrolTuning(),pre_loss_bend_enabled=enabled)
        node.vision.estimate=lambda *a,**kw:curve(.03,.03,.03)
        node.patrol_controller.last_time=9.95
        node.patrol_controller.last_valid_at=9.95
        node.patrol_controller.last_command=(.65,0.)
        node._last_command=(.65,0.)
        node._run_control_cycle();outputs.append(cmd[-1])
    assert outputs[0]==outputs[1]


def scalar_blue_runs(row,width):
    out=[];start=None
    for i in range(width+1):
        occupied=bool(row[i]) if i<width else False
        if occupied and start is None:start=i
        if not occupied and start is not None:
            if i-start>=max(2,int(.008*width)):out.append((start,i-1))
            start=None
    return out


@pytest.mark.parametrize("width",[20,80,320,640])
def test_vector_blue_runs_preserves_boundaries(width):
    rng=np.random.default_rng(2026)
    for _ in range(100):
        row=(rng.random(width)>.4).astype(np.uint8)*255
        assert _blue_runs(row,width)==scalar_blue_runs(row,width)
    for row in (np.zeros(width,np.uint8),np.ones(width,np.uint8)):
        assert _blue_runs(row,width)==scalar_blue_runs(row,width)


def test_reused_masks_have_identical_contour_result():
    frame=np.full((240,320,3),(255,0,0),np.uint8);frame[:,75:245]=245
    hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV);t=PatrolTuning()
    a=observe_blue_road(hsv,t);b=observe_blue_road(hsv,t,masks=road_masks(hsv,t))
    for f in fields(a):
        x,y=getattr(a,f.name),getattr(b,f.name)
        if isinstance(x,np.ndarray):assert np.array_equal(x,y,equal_nan=True)
        else:assert x==y


def test_contour_is_skipped_when_black_healthy_but_remains_available_on_loss(monkeypatch):
    m=load_actual_vision_module(monkeypatch);v=m.PatrolVision();calls=[]
    monkeypatch.setattr(m,"observe_blue_road",lambda *a,**kw:(calls.append(1) or CornerObservation(False,"test")))
    frame=np.full((240,320,3),245,np.uint8);cv2.line(frame,(160,0),(160,239),(0,0,0),8)
    t=replace(PatrolTuning(),contour_corner_enabled=0,contour_takeover_enabled=1)
    path=v.estimate(frame,t,1.)
    assert path.valid and not calls
    expected={"mask_ms","events_ms","black_ms","road_ms","route_ms","contour_ms","select_ms","debug_ms"}
    assert set(v.stage_ms)==expected and all(x>=0 for x in v.stage_ms.values())
    v.estimate(np.full_like(frame,245),t,1.2)
    assert calls


def test_bad_pre_loss_switch_is_rejected():
    with pytest.raises(ValueError):replace(PatrolTuning(),pre_loss_bend_enabled=2).validate()



def test_skipped_contour_cannot_reuse_expired_cache_to_bypass_path_jump(monkeypatch):
    m=load_actual_vision_module(monkeypatch);v=m.PatrolVision()
    v._last_contour_at=0.
    v._contour_cache=CornerObservation(True,"old",corridor=True,
        center=np.array([[160.,100.],[160.,210.]]),near_error=0.,mid_error=0.)
    monkeypatch.setattr(m,"observe_blue_road",lambda *a,**kw:pytest.fail("healthy black must not refresh auxiliary contour"))
    v.selector.select=lambda *a,**kw:(PathEstimate(False,reason="path_jump_confirm"),"none")
    image=np.full((240,320,3),245,np.uint8);cv2.line(image,(160,0),(160,239),(0,0,0),8)
    chosen=v.estimate(image,PatrolTuning(),2.)
    assert not chosen.valid and chosen.reason=="path_jump_confirm"

