# 06 — Interfaces próprias (cap. 6)

Dois pacotes:

- `uav_interfaces` (`ament_cmake` + `rosidl`): `UavState.msg`, `CaptureEvent.msg`, `GotoWaypoint.srv` e `ExecuteSectorScan.action`, portados de `iod_msgs` do TCC (ramo `main`, catkin). É o **único pacote CMake da série** e o que os próximos volumes herdam (nome semântico, não `cNN_`; DEC-016).
- `c06_contracts` (`ament_python`): constrói e publica `UavState` validando o estado; os testes executam o contrato sem rede.

Diferenças em relação ao `iod_msgs` do TCC: `face_id`/`sector_deg` saíram (um UAV, um setor); `face_id` do goal virou `sector_id`; `wind_mps` saiu do `CaptureEvent` (vento é assunto do Vol. 2); `UavState` ganhou constantes `STATE_*`.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c06_contracts
source install/setup.bash
ros2 interface show uav_interfaces/msg/UavState
ros2 run c06_contracts state_pub
ros2 topic echo --once /state
colcon test --packages-select c06_contracts
colcon test-result --test-result-base build/c06_contracts
```

Se o build de `uav_interfaces` falhar com `ModuleNotFoundError: No module named 'em'`, o CMake pegou outro Python (ex.: um `python3.12` em `~/.local/bin`). Force o do sistema:

```bash
colcon build --packages-up-to c06_contracts --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```
