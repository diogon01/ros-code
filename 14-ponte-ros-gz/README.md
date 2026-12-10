# 14 — A ponte ros_gz: o que atravessa, para que lado e em que relógio (cap. 14)

Sobre o mundo do cap. 13 (`c13_world`, sem UAVs no arquivo). Desenho do porte `ros2-lyrical` (`software/ros_ws/src/tcc_gazebo/launch/exp7_stack.launch.py`: `bridge_yaml` 64–92, `parameter_bridge` 141–146, `ros_gz_sim create` 156).

## O que demonstra

- `c14_bridge/bridge_config.py`: YAML da ponte gerado da lista de UAVs (`/clock` GZ→ROS; câmera e `camera_info` GZ→ROS, `lazy` por padrão).
- `launch/ponte.launch.py` (`uavs`, `cam`, `lazy`, `rtf`, `bridge`, `headless`, `nvidia`): mundo vazio de UAVs, um `create` por UAV, ponte.
- `sim_probe`: com `use_sim_time`, espera o primeiro `/clock` (prazo de parede, 10 s; sem ele, exit 1) e mede 5 ticks de 1 s simulado em tempo de parede; `wait:=false` mostra o nó parado no tempo zero.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c14_bridge && source install/setup.bash
ros2 launch c14_bridge ponte.launch.py                       # terminal 1
ros2 topic list                                              # terminal 2
ros2 topic hz /uav1/camera/image_raw
ros2 run c14_bridge sim_probe --ros-args -p use_sim_time:=true
colcon test --packages-select c14_bridge
colcon test-result --test-result-base build/c14_bridge
```

## O que observar (execução de 2026-12-09, RTX 3050 6 GB)

- Com ponte: `/clock`, `/uav1/camera/image_raw`, `/uav1/camera/camera_info`; `hz` 2,08; sonda: 5 ticks em 5,1 s de parede.
- `rtf:=0.5`: `real_time_factor: 0.50`; sonda 10,1 s; `hz` da câmera 1,1 (parede).
- Sem ponte: sonda `nenhum /clock em 10 s` (exit 1); com `wait:=false`, `só 0 ticks em 30.1 s`.
- CPU da ponte (% de um núcleo, 10 s): 20 MP lazy 15 sem assinante / 55 com; sem lazy 48 / 51; 1280×853 lazy 14 / 16, sem lazy 17 / 18. Ponte só com `/clock`: 14 %; `/clock` a 985 Hz (passo de 1 ms).
- `create` com nome repetido: `Entity creation successful`, exit 0, e no log do gz `Entity named [uav1] already exists ... Entity not spawned.` Com `-allow_renaming true`: `uav1_0` criado, dois publicadores em `/uav1/camera/image_raw`, `hz` 4,2.
- Testes: `3 tests, 0 errors, 0 failures, 0 skipped` (o do sistema inteiro pula sem `nvidia-smi`; usa `GZ_PARTITION` e `ROS_DOMAIN_ID` próprios).
