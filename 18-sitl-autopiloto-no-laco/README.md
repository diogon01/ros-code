# 18 — ArduPilot SITL: um autopiloto de verdade dentro da simulação (cap. 18)

O mundo do cap. 13 com o sistema de IMU e um `iris_with_gimbal` do `ardupilot_gazebo` no chão em (−68, 0); o ArduCopter 4.4.4 SITL (binário estático oficial) acoplado por JSON/UDP 9002, em lock-step; a ponte só do `/clock`. Sem MAVROS: a sonda `mav_probe` lê o MAVLink da TCP 5760 com um leitor mínimo em Python (`mavlink_lite.py`, CRC conferido para HEARTBEAT, SYSTEM_TIME e STATUSTEXT).

## Dependências fora do ROS

Apt (lista do `install-ros2-lyrical.sh` do porte): `ros-lyrical-ros-gz`, `rapidjson-dev`, `libopencv-dev`, `libgstreamer1.0-dev`, `libgstreamer-plugins-base1.0-dev`. SITL: Linux x86-64.

```bash
source /opt/ros/lyrical/setup.bash                # antes do CMake
bash scripts/get_sitl.sh                        # ~/ardupilot_sitl/4.4.4/arducopter; hash conferido antes de virar executável
git clone https://github.com/ArduPilot/ardupilot_gazebo.git ~/ardupilot_gazebo
git -C ~/ardupilot_gazebo checkout 082a0fe      # commit do porte do TCC
GZ_VERSION=jetty cmake -S ~/ardupilot_gazebo -B ~/ardupilot_gazebo/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
GZ_VERSION=jetty cmake --build ~/ardupilot_gazebo/build -j4
```

Outros caminhos: `SITL_BIN=...` e `ARDUPILOT_GAZEBO=...` (launch e teste leem as duas). O `ardupilot_gazebo` é LGPL-3; nada dele é copiado para cá (o modelo e o `gazebo-iris-gimbal.parm` são usados no lugar). `config/streams.parm` (taxas SR0_*) é igual ao `exp7_streams.parm` do porte.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c18_sitl && source install/setup.bash
ros2 launch c18_sitl sitl.launch.py              # terminal 1; anote o pid do [sitl-3], espere "Waiting for connection"
ros2 run c18_sitl mav_probe --seconds 50         # terminal 2
ros2 topic hz /clock --window 1000               # Ctrl+C para sair
read -p 'pid do sitl-3: ' P      # digite o número da linha "[sitl-3]: process started with pid [...]"
[ "$(ps -o comm= -p "$P")" = arducopter ] && kill -9 "$P"; timeout 7 ros2 topic hz /clock --window 1000   # falha controlada: só este SITL
# Ctrl+C no launch; com 5760/9002 livres:
colcon test --packages-select c18_sitl
colcon test-result --test-result-base build/c18_sitl
```

## O que observar (execução de 2026-12-09, RTX 3050 6 GB)

- Sonda: `HEARTBEAT ... autopiloto 3, tipo 2`; `EKF3 IMU0 is using GPS` em ~41 s; `CRC ruim: 0`; `relógio do autopiloto / parede: 1.00`; 11 877 quadros em 50 s.
- `/clock`: 572 Hz com o SITL esperando cliente; 1000 Hz depois que ele começa; sem taxa medida em 7 s depois de `kill -9` no SITL (lock-step). Ctrl+C encerra mesmo assim (launch exit 0).
- Testes: CRC de referência; quadros fatiados e com ruído; quadro corrompido; vetores v1/v2 gerados com os cabeçalhos C oficiais do MAVLink (`/opt/ros/lyrical/include/mavlink/v2.0`), inclusive STATUSTEXT truncado; flag de incompatibilidade desconhecida descartada; mundo com IMU e um UAV; sonda contra servidor falso; sonda sem SITL; sistema inteiro com SITL (espera a linha `Waiting for connection` até 60 s; pula se 5760/9002 estiverem ocupadas; encerra com SIGINT → SIGTERM → SIGKILL e confere que o grupo do launch acabou); encerramento de grupo com órfão (líder saiu, filho ignora SIGINT/SIGTERM) — `10 tests, 0 errors, 0 failures, 0 skipped`. Skip do teste do sistema: sem o binário, sem `libArduPilotPlugin.so` ou sem `nvidia-smi` no PATH.
- O leitor MAVLink não verifica assinatura (pula os 13 bytes) e não autentica nada; depois de lixo, a ressincronização pode engolir quadros (só 3 IDs têm CRC conferido): é ferramenta de observação.
