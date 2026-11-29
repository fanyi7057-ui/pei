"""Independent zebra parking: real image pipeline, router and node publishing."""
from dataclasses import replace
import csv
from pathlib import Path

import cv2
import numpy as np
import pytest

from patrol_contour_runtime import PatrolTuning, RoundaboutRouter, PathEstimate, detect_crosswalk
from test_patrol_contour import load_actual_vision_module, make_node, node_module


def tuning(**changes):
    return replace(PatrolTuning(), crosswalk_independent_stop_enabled=1,
                   crosswalk_min_stripes=5, crosswalk_confirm_frames=3,
                   crosswalk_roi_top_ratio=.35, crosswalk_roi_bottom_ratio=.90,
                   crosswalk_approach_distance_m=0., **changes)


def moving_router(phase="SEEK"):
    r=RoundaboutRouter()
    r.started_at=0.
    r.distance=.2
    r._phase(phase,0.)
    return r


def observe(r,t,at,hit=True,command=(.65,0.)):
    r.observe(False,0.,at,t,command,crosswalk=hit)


def trigger(r,t,at=1.):
    for now in (at,at+.03,at+.06):
        observe(r,t,now)


def test_parking_without_ring_receipt_stops_immediately_for_three_seconds():
    r,t=moving_router(),tuning()
    trigger(r,t)
    assert r.phase=="CW_STOP" and r.parking_stop_count==1
    assert r.motion_override(1.06,t)==(0.,0.,"crosswalk_stop")
    assert r.course.rings==[False,False] and r.course.zebras==[False,False]
    assert not r.finish_authorized and r.completed==r.crosswalk_count==0
    observe(r,t,4.05,command=(0.,0.))
    assert r.phase=="CW_STOP" and r.crosswalk_stop_remaining(4.05,t)>0.
    observe(r,t,4.07,command=(0.,0.))
    assert r.phase=="SEEK" and r.motion_override(4.07,t) is None
    for now in (4.1,4.13,4.16,8.9):
        observe(r,t,now)
    assert r.parking_stop_count==1
    trigger(r,t,9.1)
    assert r.phase=="CW_STOP" and r.parking_stop_count==2
    assert not r.course.finish_allowed and r.crosswalk_count==0


@pytest.mark.parametrize("phase",["ENTRY","FOLLOW","EXIT","CW_CLEAR","FINISH_RUN","FINISHED"])
def test_ring_and_finish_phases_block_independent_parking(phase):
    r,t=moving_router(phase),tuning()
    # Test permission directly, avoiding unrelated phase timeout transitions.
    for now in (1.,1.03,1.06,1.09):
        assert not r._observe_crosswalk_parking(True,now,t,(.65,0.))
    assert r.phase==phase and r.parking_stop_count==0


@pytest.mark.parametrize("failure",["miss","gap","pause","stationary"])
def test_confirmation_requires_three_consecutive_active_frames(failure):
    r,t=moving_router(),tuning()
    observe(r,t,1.)
    observe(r,t,1.03)
    if failure=="miss":
        observe(r,t,1.06,False)
    elif failure=="gap":
        observe(r,t,1.4)
    elif failure=="pause":
        r.pause(1.04)
        observe(r,t,1.4)
    else:
        observe(r,t,1.06,command=(0.,0.))
    assert r.phase=="SEEK" and r.parking_stop_count==0


def test_paused_parking_does_not_count_manual_pause_as_three_seconds():
    r,t=moving_router(),tuning()
    trigger(r,t)
    r.pause(2.)
    observe(r,t,102.,command=(0.,0.))
    assert r.phase=="CW_STOP" and r.crosswalk_stop_remaining(102.,t)>2.
    observe(r,t,104.07,command=(0.,0.))
    assert r.phase=="SEEK"


def test_ordered_second_crosswalk_stops_before_authorized_finish():
    r,t=moving_router("SEEK_CROSSWALK"),tuning(crosswalk_delay_after_roundabout=0.)
    assert r.course.confirm_ring() and r.course.confirm_zebra() and r.course.next_lap()
    assert r.course.confirm_ring()
    r.after_ring_at=0.
    trigger(r,t)
    assert r.phase=="CW_STOP" and r.crosswalk_count==2 and r.finish_authorized
    assert r.motion_override(1.1,t)[0:2]==(0.,0.)
    observe(r,t,4.07,command=(0.,0.))
    assert r.phase=="FINISH_RUN" and r.course.finish_allowed
    assert not r.crosswalk_finish_pending


def test_ordered_first_crosswalk_releases_next_lap_after_clear():
    r,t=moving_router("SEEK_CROSSWALK"),tuning(crosswalk_delay_after_roundabout=0.)
    assert r.course.confirm_ring()
    r.after_ring_at=0.
    trigger(r,t)
    assert r.phase=="CW_STOP" and r.crosswalk_count==1
    observe(r,t,4.07,command=(0.,0.))
    assert r.phase=="CW_CLEAR" and r.motion_override(4.07,t) is None
    observe(r,t,7.08)
    assert r.phase=="SEEK" and r.course.lap==1


@pytest.mark.parametrize("kind,expected",[("zebra",True),("four",False),("far",False),("solid",False),("irregular",False)])
def test_five_bar_near_roi_detector_and_diagnostics(kind,expected):
    dark=np.zeros((240,320),np.uint8)
    hsv=np.full((240,320,3),(0,0,245),np.uint8)
    xs=[35,80,125,170,215,260]
    if kind=="four":xs=xs[:4]
    if kind=="irregular":xs=[25,35,45,55,65,260]
    y0,y1=(25,60) if kind=="far" else (130,175)
    for x in xs:
        cv2.rectangle(dark,(x,y0),(x+7,y1),255,-1)
        cv2.rectangle(hsv,(x,y0),(x+7,y1),(0,0,0),-1)
    if kind=="solid":dark[:]=0;dark[:,156:164]=255
    info={}
    assert detect_crosswalk(dark,hsv,tuning(),info)[0] is expected
    assert "stripes" in info and "good_rows" in info


def test_actual_visual_pipeline_triggers_stop_without_draw_or_ring_receipt(monkeypatch):
    m=load_actual_vision_module(monkeypatch)
    v=m.PatrolVision()
    v.router=moving_router()
    v.motion_command=(.65,0.)
    image=np.full((240,320,3),245,np.uint8)
    for x in [40,80,120,195,235,275]:
        cv2.rectangle(image,(x,130),(x+11,185),(0,0,0),-1)
    cv2.line(image,(160,0),(160,239),(0,0,0),5)
    for now in (1.,1.03,1.06):
        v.estimate(image,tuning(),now,draw=False)
    assert v.router.phase=="CW_STOP" and v.router.parking_stop_count==1
    assert v.crosswalk_diagnostics['stripes']>=5
    assert v.router.course.rings==[False,False]


def test_real_node_zero_twist_wins_over_contour_pull_and_missing_path(node_module,monkeypatch):
    from types import SimpleNamespace
    node,commands=make_node(node_module,monkeypatch)
    node.patrol_tuning=tuning(contour_corner_enabled=1)
    r=moving_router("CW_STOP")
    r.phase_at=9.
    node.vision.router=r
    node.vision.corner_state=SimpleNamespace(mode="entry_pull")
    node.vision.estimate=lambda *a,**kw:PathEstimate(False,reason="no_black_on_zebra")
    node._run_control_cycle()
    assert commands==[(0.,0.)] and not node.patrol_controller.fault_latched


@pytest.mark.parametrize("changes",[
    {"crosswalk_independent_stop_enabled":2},
    {"crosswalk_min_stripes":4},
    {"crosswalk_confirm_frames":2},
    {"crosswalk_stop_seconds":0.},
])
def test_independent_parking_rejects_unsafe_parameter_combinations(changes):
    with pytest.raises(ValueError):
        replace(tuning(),**changes).validate()


def test_recorder_saves_crosswalk_diagnostics_per_frame(tmp_path):
    from patrol_recorder import PatrolRecorder
    recorder=PatrolRecorder(tmp_path/'zebra',Path(__file__).resolve().parents[1])
    recorder.submit(np.zeros((120,160,3),np.uint8),None,
                    dict(_tuning=tuning(),capture_monotonic=1.,control_monotonic=1.,sequence=1,
                         cw_stripes=6,cw_hits=3,cw_stop_count=1,cw_remaining=3.,cw_block="cw_stop"))
    recorder.close()
    assert recorder.error is None
    with (tmp_path/'zebra/frames.csv').open(encoding='utf-8',newline='') as f:
        row=next(csv.DictReader(f))
    assert row['cw_stripes']=='6' and row['cw_hits']=='3' and row['cw_block']=='cw_stop'



def test_node_resumes_visual_tracking_after_independent_parking(node_module,monkeypatch):
    node,commands=make_node(node_module,monkeypatch)
    node.patrol_tuning=tuning()
    r=moving_router("CW_STOP")
    r.phase_at=9.
    r.crosswalk_unordered_stop=True
    node.vision.router=r
    clock=[10.]
    monkeypatch.setattr(node_module.time,"monotonic",lambda:clock[0])
    def estimate(*args,**kwargs):
        r.observe(False,0.,clock[0],node.patrol_tuning,node._last_command)
        return PathEstimate(True,0.,.9,source="black",route_observed=True)
    node.vision.estimate=estimate
    node._run_control_cycle()
    assert commands[-1]==(0.,0.)
    clock[0]=12.1
    node._latest_frame_time=12.1
    node._frame_sequence+=1
    node._run_control_cycle()
    assert r.phase=="SEEK" and commands[-1][0]>0.
    assert commands[-1][1]==0. and not node.patrol_controller.fault_latched
