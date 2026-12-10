"""Construtor de UavState que recusa estado fora do contrato (cap. 6)."""
from geometry_msgs.msg import Point
from uav_interfaces.msg import UavState

STATES = (UavState.STATE_IDLE, UavState.STATE_SCANNING,
          UavState.STATE_COMPLETED, UavState.STATE_ERROR)


def make_state(uav_id: str, state: str, battery_pct: float,
               position: tuple = (0.0, 0.0, 0.0)) -> UavState:
    if state not in STATES:
        raise ValueError(f'estado fora do contrato: {state!r}')
    if not 0.0 <= battery_pct <= 1.0:
        raise ValueError(f'battery_pct fora de [0, 1]: {battery_pct}')
    msg = UavState()
    msg.uav_id = uav_id
    msg.backend = 'simulated'
    msg.operational_state = state
    msg.battery_pct = battery_pct
    msg.position = Point(x=position[0], y=position[1], z=position[2])
    return msg
