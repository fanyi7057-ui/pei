import math
import threading
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from patrol_contour_runtime import PatrolTuning,PathEstimate,RoundaboutRouter,ApproachMainRecovery
from patrol_dash_entry import entry_preview_turn
from test_patrol_contour import load_actual_vision_module,node_module,make_node


@pytest.mark.parametrize("points",[
 [[119.,62.4],[170.,105.]],[[138.3,64.1],[190.,109.3]],[[154.2,67.6],[207.1,116.7]]])
def test_recorded_left_branch_keeps_heading_correction_after_tip_centres(points):
    t=PatrolTuning();path=PathEstimate(True,points=np.array(points))
    assert 0.<entry_preview_turn(path,320,240,t)<=t.roundabout_entry_turn_rad_s
    assert not path.route_observed


def test_centred_vertical_and_right_heading_do_not_get_forced_left_turn():
    t=PatrolTuning()
    for points in [[[160.,65.],[160.,110.]],[[200.,65.],[170.,110.]]]:
        assert entry_preview_turn(PathEstimate(True,points=np.array(points)),320,240,t)==pytest.approx(0.)


def test_live_preview_uses_existing_acquire_budget_without_confirming_route():
    t=PatrolTuning();r=RoundaboutRouter();r._phase("ENTRY",0.)
    for now in [.95,1.1,2.9]:
        assert r.motion_override(now,t,entry_preview_visible=True)[2]=="roundabout_left_acquire"
        assert r.phase=="ENTRY" and not r.ring_route_acquired and not r.entry_dash_proven
    r.motion_override(3.01,t,entry_preview_visible=True)
    assert r.phase=="SEEK" and r.ring_release_source=="entry_no_route_abort" and r.completed==0


def test_absent_preview_and_turn_limit_keep_original_probe_boundaries():
    t=PatrolTuning()
    r=RoundaboutRouter();r._phase("ENTRY",0.)
    r.motion_override(.96,t)
    assert r.phase=="SEEK" and not r.ring_route_acquired
    r=RoundaboutRouter();r._phase("ENTRY",0.);r.left_yaw=math.radians(t.ring_entry_probe_max_turn_deg)
    r.motion_override(1.,t,entry_preview_visible=True)
    assert r.phase=="SEEK" and r.ring_release_source=="entry_probe_turn_limit"


def test_near_route_can_finish_real_confirmation_across_probe_deadline():
    t=PatrolTuning();r=RoundaboutRouter();r._phase("ENTRY",0.);r.entry_dash_proven=True
    path=PathEstimate(True,route_observed=True,route_locked=True)
    for now in [.88,.94,1.0]:assert r.motion_override(now,t,path=path) is None
    assert r.entry_visual_tracking and r.phase=="ENTRY" and not r.ring_route_acquired


def test_fresh_entry_preview_is_guidance_not_blind_recovery(node_module,monkeypatch):
    n,commands=make_node(node_module,monkeypatch)
    monkeypatch.setattr(node_module.base,"PROCESS_WIDTH",320,raising=False)
    monkeypatch.setattr(node_module.base,"PROCESS_HEIGHT",240,raising=False)
    r=RoundaboutRouter();r._phase("ENTRY",9.9);n.vision.router=r
    n.vision.entry_preview=PathEstimate(True,points=np.array([[119.,62.4],[170.,105.]]))
    n.vision.estimate=lambda *a,**kw:PathEstimate(False)
    n._ring_entry_session=(id(r),r.phase_at);n._ring_had_guide=True
    n._ring_loss_episode=True;n._ring_loss_started_at=9.5
    n.patrol_controller.last_command=(.3,0.);n.patrol_controller.last_time=9.97
    n._run_control_cycle()
    assert not n._ring_loss_episode and commands[-1][0]>.12 and commands[-1][1]>0.
    assert not r.ring_route_acquired


def test_approach_handoff_expires_even_when_no_line_returns():
    t=replace(PatrolTuning(),ring_approach_handoff_enabled=1);g=ApproachMainRecovery()
    good=PathEstimate(True,.35,.9,source="black",reason="approach_main_dash",route_observed=True)
    g.observe(good,"APPROACH",1.,t);g.observe(PathEstimate(False),"APPROACH",1.1,t)
    assert g.observe(PathEstimate(False),"APPROACH",1.5,t)
    g.observe(PathEstimate(False),"SEEK",1.51,t)
    assert g.active
    g.observe(PathEstimate(False),"SEEK",1.82,t)
    assert not g.active and g.reason=="handoff_expired" and g.turn<0.
    assert g.last_main_at is None and g.correction(1.82,t)==0.
    g.observe(good,"SEEK",1.9,t)
    assert g.reason=="inactive" and g.turn==0.


@pytest.mark.parametrize("kw",[{"ring_entry_preview_heading_gain":0.},
    {"ring_entry_preview_heading_gain":3.1},{"ring_entry_preview_y_ratio":.1},
    {"ring_entry_preview_y_ratio":.8},{"ring_entry_preview_y_ratio":float("nan")}])
def test_invalid_preview_geometry_settings(kw):
    with pytest.raises(ValueError):replace(PatrolTuning(),**kw).validate()


def camera_node(monkeypatch):
    m=load_actual_vision_module(monkeypatch)
    node=m.base.WheelLegRaceNode.__new__(m.base.WheelLegRaceNode)
    node._stop_capture=threading.Event();node._capture_lock=threading.Lock();node._frame_lock=threading.Lock()
    node._raw_writer=node._video_writer=node._race_log_file=None
    node._debug_window_ready=False;node._camera_healthy=True
    logs=[];node.get_logger=lambda:SimpleNamespace(info=logs.append,warn=logs.append)
    monkeypatch.setattr(m.base.rclpy,"ok",lambda:False,raising=False)
    return node,logs


@pytest.mark.parametrize("read_mode",["frame","empty","exception"])
def test_camera_worker_releases_on_its_own_thread_including_read_failure(monkeypatch,read_mode):
    n,logs=camera_node(monkeypatch);released=[];entered=threading.Event();caught=[]
    class Capture:
        def isOpened(self):return True
        def read(self):
            entered.set();n._stop_capture.wait(1.)
            if read_mode=="exception":raise RuntimeError("read failure")
            if read_mode=="empty":return False,None
            return True,np.zeros((4,4,3),np.uint8)
        def release(self):released.append(threading.get_ident())
    n._capture=Capture();n._frame_sequence=0;n._transform_frame=lambda f:f
    def run():
        try:n._capture_loop()
        except RuntimeError as exc:caught.append(str(exc))
    n._capture_thread=threading.Thread(target=run)
    n._capture_thread.start();assert entered.wait(1.)
    try:n.close()
    finally:n._stop_capture.set();n._capture_thread.join(2.)
    assert not n._capture_thread.is_alive() and released==[n._capture_thread.ident]
    assert n._capture is None and not n._camera_healthy
    assert bool(caught)==(read_mode=="exception") and any("CAMERA_CLOSE_DONE" in x for x in logs)


def test_slow_camera_read_is_never_released_by_close_caller(monkeypatch):
    n,logs=camera_node(monkeypatch);released=[]
    n._capture=SimpleNamespace(release=lambda:released.append("unsafe_release"))
    n._capture_thread=SimpleNamespace(join=lambda timeout:None,is_alive=lambda:True)
    n.close()
    assert not released and any("CAMERA_CLOSE_PENDING" in x for x in logs)
