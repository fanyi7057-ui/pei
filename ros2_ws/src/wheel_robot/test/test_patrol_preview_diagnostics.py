"""Entry path and zebra counter must coexist in real control-cycle diagnostics."""
import csv
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from patrol_contour_runtime import CrosswalkPreview,PathEstimate,RoundaboutRouter
from patrol_recorder import PatrolRecorder
from test_patrol_contour import node_module,make_node


def configured_node(module,monkeypatch,entry_present,zebra_present,log_due):
    node,commands=make_node(module,monkeypatch)
    monkeypatch.setattr(module.base,"PROCESS_WIDTH",320,raising=False)
    monkeypatch.setattr(module.base,"PROCESS_HEIGHT",240,raising=False)
    router=RoundaboutRouter();router._phase("ENTRY",9.9)
    node.vision.router=router
    node.vision.entry_preview=(PathEstimate(True,points=np.array([[60.,65.],[100.,105.]]))
                               if entry_present else None)
    zebra=CrosswalkPreview();zebra.frames=7
    node.vision.crosswalk_preview=zebra if zebra_present else None
    node.vision.last_debug=None
    node.vision.estimate=lambda *a,**kw:PathEstimate(False)
    node._last_patrol_log=0. if log_due else 10.
    node.patrol_controller.last_command=(.3,0.)
    node.patrol_controller.last_time=9.97
    info=[];errors=[];warnings=[]
    node.get_logger=lambda:SimpleNamespace(info=info.append,error=errors.append,warn=warnings.append)
    return node,commands,info,errors,warnings


@pytest.mark.parametrize("recording",[False,True])
@pytest.mark.parametrize("log_due",[False,True])
@pytest.mark.parametrize("entry_present",[False,True])
@pytest.mark.parametrize("zebra_present",[False,True])
def test_entry_and_crosswalk_diagnostics_do_not_overwrite_each_other(
        node_module,monkeypatch,recording,log_due,entry_present,zebra_present):
    n,commands,info,errors,warnings=configured_node(node_module,monkeypatch,entry_present,zebra_present,log_due)
    saved=[]
    if recording:n._patrol_recorder=SimpleNamespace(submit=lambda frame,debug,row:saved.append(row),error=None)
    n._control_timer()
    assert errors==[] and not any("PATROL_FAULT" in msg for msg in warnings)
    assert len(commands)==1 and commands[0][0]>0.
    assert n.vision.router.paused_at is None and n.vision.router.failed_entries==0
    expected=7 if zebra_present else 0
    if recording:
        assert len(saved)==1 and saved[0]["cw_preview_hits"]==expected
        assert saved[0]["phase"]=="ENTRY"
    if log_due:
        messages=[s for s in info if "PATROL source=" in s]
        assert len(messages)==1 and f"cw_preview_hits={expected} " in messages[0]
    else:assert not any("PATROL source=" in s for s in info)


def test_actual_recorder_saves_entry_with_crosswalk_counter(node_module,monkeypatch,tmp_path):
    n,commands,info,errors,warnings=configured_node(node_module,monkeypatch,True,True,True)
    recorder=PatrolRecorder(tmp_path/"entry_run",Path(__file__).resolve().parents[1])
    n._patrol_recorder=recorder
    try:n._control_timer()
    finally:recorder.close()
    assert errors==[] and recorder.error is None
    assert recorder.saved==1 and recorder.dropped==0
    with (recorder.directory/"frames.csv").open(encoding="utf-8") as f:rows=list(csv.DictReader(f))
    assert len(rows)==1 and rows[0]["cw_preview_hits"]=="7" and rows[0]["phase"]=="ENTRY"
    assert commands[0][0]>0. and n.vision.router.paused_at is None


@pytest.mark.parametrize("recording",[False,True])
def test_repeated_entry_diagnostics_do_not_reset_controller_or_pause(node_module,monkeypatch,recording):
    n,commands,info,errors,warnings=configured_node(node_module,monkeypatch,True,True,True)
    saved=[]
    if recording:n._patrol_recorder=SimpleNamespace(submit=lambda frame,debug,row:saved.append(row),error=None)
    clock=[10.]
    monkeypatch.setattr(node_module.time,"monotonic",lambda:clock[0])
    for at in [10.,10.04,10.08,10.12]:
        clock[0]=at;n._latest_frame_time=at;n._frame_sequence+=1
        n._last_patrol_log=at-1.1
        n._control_timer()
    assert errors==[] and len(commands)==4
    assert all(v>0. for v,w in commands)
    assert n.vision.router.paused_at is None and n.vision.router.failed_entries==0
    assert n.vision.router.phase=="ENTRY" and not n.vision.router.fault
    assert len([x for x in info if "PATROL source=" in x])==4
    if recording:assert len(saved)==4 and all(row["cw_preview_hits"]==7 for row in saved)
