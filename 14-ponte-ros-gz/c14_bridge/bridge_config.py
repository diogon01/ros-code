"""O YAML da ponte, gerado a partir da lista de UAVs (cap. 14).

Mesma forma do bridge_yaml() do exp7_stack.launch.py do porte: uma entrada por
tópico, com nome dos dois lados, tipo dos dois lados e direção. As câmeras são
`lazy`: só convertem se houver assinante do lado do ROS.
"""


def entry(ros, gz, ros_type, gz_type, direction, lazy=False) -> dict:
    e = dict(ros_topic_name=ros, gz_topic_name=gz, ros_type_name=ros_type,
             gz_type_name=gz_type, direction=direction)
    if lazy:
        e['lazy'] = True
    return e


def bridge_yaml(uavs, lazy_cameras: bool = True) -> list:
    out = [entry('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', 'GZ_TO_ROS')]
    for u in uavs:
        out += [
            entry(f'/{u}/camera/image_raw', f'/{u}/camera/image_raw',
                  'sensor_msgs/msg/Image', 'gz.msgs.Image', 'GZ_TO_ROS', lazy=lazy_cameras),
            entry(f'/{u}/camera/camera_info', f'/{u}/camera/camera_info',
                  'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo', 'GZ_TO_ROS',
                  lazy=lazy_cameras),
        ]
    return out
