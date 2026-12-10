"""Cap. 6: o contrato da interface executado, sem rede e sem simulador."""
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from uav_interfaces.action import ExecuteSectorScan
from uav_interfaces.msg import CaptureEvent, UavState
from uav_interfaces.srv import GotoWaypoint

from c06_contracts.state import make_state


def test_state_constants_are_part_of_the_type():
    assert UavState.STATE_SCANNING == 'scanning'


def test_make_state_rejects_unknown_state_and_bad_battery():
    with pytest.raises(ValueError):
        make_state('uav1', 'flying', 0.5)
    with pytest.raises(ValueError):
        make_state('uav1', UavState.STATE_IDLE, 97.0)   # porcentagem, não fração


def test_capture_event_survives_serialization():
    ev = CaptureEvent(uav_id='uav1', image_id='img_0001', waypoint_id=7,
                      fx=3648.0, fy=3648.0, width=5472, height=3648,
                      image_path='/tmp/img_0001.jpg')
    ev.pose.position.z = 12.5
    back = deserialize_message(serialize_message(ev), CaptureEvent)
    assert back == ev


def test_service_and_action_generate_their_parts():
    assert hasattr(GotoWaypoint, 'Request') and hasattr(GotoWaypoint, 'Response')
    for part in ('Goal', 'Result', 'Feedback'):
        assert hasattr(ExecuteSectorScan, part)
