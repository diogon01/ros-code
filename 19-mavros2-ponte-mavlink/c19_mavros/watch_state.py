"""Mostra estado e pose do MAVROS a cada 2 s (cap. 19).

    ros2 run c19_mavros watch_state [--uav uav1] [--seconds 8]

Para ver o que o autopiloto está fazendo depois de uma queda da ponte, sem
depender da missão. Só imprime depois de receber estado e pose; sai com 1 se
isso não aconteceu.
"""
import argparse
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from rclpy.qos import qos_profile_sensor_data


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--uav', default='uav1')
    ap.add_argument('--seconds', type=float, default=8.0)
    a, ros_args = ap.parse_known_args(argv)
    if not a.seconds > 0:
        ap.error('--seconds precisa ser positivo')
    rclpy.init(args=ros_args)
    try:
        node = rclpy.create_node('watch_state')
        st = {}
        ns = f'/{a.uav}/mavros'
        node.create_subscription(State, f'{ns}/state', lambda m: st.update(
            conn=m.connected, mode=m.mode, armed=m.armed, t_state=time.monotonic()), 10)
        node.create_subscription(PoseStamped, f'{ns}/local_position/pose', lambda m: st.update(
            pos=(m.pose.position.x, m.pose.position.y, m.pose.position.z),
            t_pose=time.monotonic(), n_pose=st.get('n_pose', 0) + 1), qos_profile_sensor_data)
        t0, last = time.monotonic(), -10.0
        while time.monotonic() - t0 < a.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic() - t0
            if now - last >= 2.0 and 'pos' in st and 'conn' in st:   # estado e pose
                last = now
                x, y, z = st['pos']
                t = time.monotonic()
                # idade de cada dado e quantas poses chegaram: nada de reimprimir cache sem dizer
                print(f'conectado={st.get("conn")} modo={st.get("mode")} armado={st.get("armed")} '
                      f'pose=({x:.2f}, {y:.2f}, {z:.2f}) idade estado={t - st["t_state"]:.1f} s '
                      f'pose={t - st["t_pose"]:.1f} s ({st["n_pose"]} poses)', flush=True)
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
    if last < 0:
        print(f'sem estado e pose em {ns} em {a.seconds:.0f} s')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
