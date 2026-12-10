# 15 — Sensores e tf2: onde o robô está, e em qual frame (cap. 15)

UAV dinâmico sem autopiloto (`worlds/uav_dyn.sdf.in`): `VelocityControl` (cmd_vel no corpo), `OdometryPublisher` (como o porte, no lugar do p3d), gimbal com `JointPositionController` e `JointStatePublisher` (no lugar do `/gazebo/get_joint_properties`); câmera com `<frame_id>uavN/camera_optical</frame_id>`. `c15_frames/frames.py` é o porte para ROS 2 do `ros_iod/scripts/iod_tf_broadcaster.py` do TCC, que no ramo `ros2-lyrical` continuava em ROS 1, com duas mudanças: carimbo da mensagem de origem (o original usava `rospy.Time.now()` sobre a última odometria) gimbal limitado a ~30 Hz em tempo simulado e frame óptico `camera_link → camera_optical` (REP 103). `frame_probe` usa timer de parede, prazo por imagem (1 s) e total (`total_s`, 30 s; precisa ser finito e positivo).

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c15_frames && source install/setup.bash
ros2 launch c15_frames frames.launch.py            # terminal 1 (uavs:=2, map_world:=true, stamp:=odom)
ros2 run tf2_ros tf2_echo map uav2/camera_link     # terminal 2
ros2 run c15_frames frame_probe --ros-args -p use_sim_time:=true -p uav:=uav2 -p n:=4
ros2 topic pub -t 3 -r 2 /uav2/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 2.0}}'
ros2 topic echo --once /uav2/ground_truth/odom
ros2 topic pub --once /uav2/cmd_vel geometry_msgs/msg/Twist '{}'
colcon test --packages-select c15_frames
colcon test-result --test-result-base build/c15_frames
```

## O que observar (execução de 2026-12-09, RTX 3050 6 GB)

- `tf2_echo map uav2/camera_link`: `[67.700, -0.000, 59.900]`, RPY `-180` graus.
- Sonda: `4/4 poses resolvidas` (`uav2/camera_optical em map (67.70, -0.00, 59.90)`); `tf2_echo map uav2/camera_optical` → RPY `[-90, -0, 90]`. Sem câmera: `prazo total vencido: 0 de 2 imagens`.
- `cmd_vel` x=2 no `uav2` (yaw π): `position.x` 68 → 55,3, `twist.linear.x` 2,0 (twist no `child_frame_id`). 5 s depois do fim do `pub`, x=46,5 (o último comando fica); com `Twist` zerado, parado.
- Tilt 1,0 rad: 0,2 / 0,4 / 0,8 / 1,0 rad em 0,25 / 0,5 / 1,0 / 1,25 s (máx. 0,8 rad/s); 2510 `joint_states` em 2,5 s.
- `/tf`: 2058 Hz sem o limite do gimbal; 119 Hz com ele (2 UAVs).
- `map_world:=false`: `"map" passed to lookupTransform argument target_frame does not exist.` (exit 1).
- `stamp:=wall`: `Lookup would require extrapolation into the past. Requested time 13.389000 but the earliest data is at time 1796864694.731890` (exit 1), e o `tf2_echo` mostra a pose sem erro.
- Testes: `7 tests, 0 errors, 0 failures, 0 skipped`.
