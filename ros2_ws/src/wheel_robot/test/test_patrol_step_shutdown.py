"""Exercise the actual detector entry point without ROS or a depth camera."""
import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest


class RCLError(RuntimeError):
    pass


class ExternalShutdownException(Exception):
    pass


PUBLISH_ERROR = "Failed to publish: publisher's context is invalid, at ./src/rcl/publisher.c:389"


@pytest.fixture
def detector(monkeypatch):
    ros = Mock()
    node = Mock()
    stubs = {
        "rclpy": dict(init=ros.init, spin=ros.spin, ok=ros.ok,
                      try_shutdown=ros.try_shutdown, shutdown=ros.shutdown),
        "rclpy.executors": dict(ExternalShutdownException=ExternalShutdownException),
        "rclpy.impl.implementation_singleton": dict(
            rclpy_implementation=SimpleNamespace(RCLError=RCLError)),
        "rclpy.node": dict(Node=object),
        "rclpy.qos": dict(qos_profile_sensor_data=object()),
        "sensor_msgs.msg": dict(CameraInfo=object, Image=object),
        "wheel_robot.msg": dict(StepDetection=object),
    }
    for name, attrs in stubs.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).resolve().parents[1] / "scripts" / "step_detector_node.py"
    spec = importlib.util.spec_from_file_location("test_step_detector_entry", path)
    detector = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, detector)
    spec.loader.exec_module(detector)
    detector.StepDetector = lambda: node
    yield detector, ros
    ros.spin.assert_called_once_with(node)
    node.close_log.assert_called_once_with()
    node.destroy_node.assert_called_once_with()
    ros.try_shutdown.assert_called_once_with()
    ros.shutdown.assert_not_called()


@pytest.mark.parametrize("exc", [
    None, KeyboardInterrupt(), ExternalShutdownException(), RCLError(PUBLISH_ERROR)
])
def test_detector_clean_shutdown(detector, exc):
    module, ros = detector
    ros.spin.side_effect = exc
    ros.ok.return_value = False
    module.main()


@pytest.mark.parametrize("active, exc", [
    (True, RCLError(PUBLISH_ERROR)),
    (False, RCLError("Failed to publish: invalid message")),
    (False, RuntimeError(PUBLISH_ERROR)),
    (True, ValueError("bad depth data")),
])
def test_detector_preserves_real_callback_errors(detector, active, exc):
    module, ros = detector
    ros.spin.side_effect = exc
    ros.ok.return_value = active
    with pytest.raises(type(exc)) as caught:
        module.main()
    assert caught.value is exc
