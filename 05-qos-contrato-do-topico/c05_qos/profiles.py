"""Os três perfis de QoS da série (cap. 5), copiados do porte ros2-lyrical do TCC.

SENSOR  -> qos_profile_sensor_data: best effort, fila curta. É como o MAVROS 2
           publica local_position/* (exp7_roi_serpentine_mission.py).
LATCHED -> confiável e TRANSIENT_LOCAL, profundidade 1: quem chega depois recebe
           o último valor (WIND_QOS / LATCHED no porte).
IMAGE   -> confiável e profundidade 1: só o quadro mais novo importa
           (IMAGE_QOS em exp7_capture_node.py).
"""
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

SENSOR = qos_profile_sensor_data
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
IMAGE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
