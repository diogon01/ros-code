# 19 — MAVROS 2: a ponte que traduz MAVLink e precisa saber cair (cap. 19)

O SITL do cap. 18 com o MAVROS 2 (2.16.0, versão empacotada no Lyrical em dez/2026) em `/uav1/mavros/...` e o terceiro adaptador do contrato do cap. 17, `MavrosVehicle`: prontidão (estado ≤ 3 s, conectado, pose ≤ 1 s), modo confirmado por um `state` recebido depois do pedido (não pelo `mode_sent`), arm com insistência só em recusas transitórias (EKF/GPS), decolagem com altura conferida antes do arm, `goto` por setpoint a 10 Hz com uma amostra por passo e precedência parada → prazo → telemetria/modo → chegada, `hold` só com telemetria fresca, pouso em LAND até desarmar perto do chão, `hover` para o laboratório. Depois de uma parada, só sai o `hold` (o "pare aqui", com telemetria fresca); silêncio é TIMEOUT, parada é ABORTED, REJECTED só com recusa.

## Pré-requisitos

Os do cap. 18 (SITL, `ardupilot_gazebo` 082a0fe) mais `ros-lyrical-mavros` e `ros-lyrical-mavros-extras` e os datasets do GeographicLib: `sudo /opt/ros/lyrical/lib/mavros/install_geographiclib_datasets.sh` (o comando do `install-ros2-lyrical.sh` do porte; segundo a nota dele, o MAVROS não sobe sem eles).

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c19_mavros && source install/setup.bash
ros2 launch c19_mavros voo_mavros.launch.py                        # terminal 1
ros2 run c19_mavros flight_check --ros-args -p use_sim_time:=true  # terminal 2
# falha controlada 1: Ctrl+C no terminal 1 e relance SEM as taxas SR0_*
ros2 launch c19_mavros voo_mavros.launch.py streams:=false                    # terminal 1
ros2 run c19_mavros flight_check --ros-args -p use_sim_time:=true             # terminal 2: desiste em 60 s
# falha controlada 2: Ctrl+C no terminal 1 e relance o launch normal; flight_check com pausa
ros2 launch c19_mavros voo_mavros.launch.py                                   # terminal 1
ros2 run c19_mavros flight_check --ros-args -p use_sim_time:=true -p pause_s:=20.0   # terminal 2
# durante "pairar", num TERCEIRO terminal (o flight_check bloqueia o segundo):
read -p 'pid do mavros_node-4: ' P && [ "$(ps -o comm= -p "$P")" = mavros_node ] && kill -9 "$P"
ros2 run c19_mavros watch_state --seconds 8      # uns 3 s depois; mostra a idade de estado e pose
# com o launch parado e 5760/9002 livres:
colcon test --packages-select c19_mavros
colcon test-result --test-result-base build/c19_mavros
```

Argumentos: `mitigations:=true` (aplica `config/mitigacoes.yaml`, igual ao `exp7_mavros.yaml` do porte), `respawn:=true`, e os do cap. 18 (`streams`, `sitl_bin`, `ardupilot_gazebo`, `run_dir`...).

## O que observar (execuções de 2026-12-10, RTX 3050 6 GB)

- Voo (`research/experiments/c19_flight_check_2026-12-10.txt` no repositório do livro, adaptador final): `pronto em 40.2 s ... EKF3 IMU0 is using GPS`; `decolar: chegou em 9.6 s, erro 0.47 m, armou na tentativa 1, 0.7 s depois do GUIDED`; ponto A 3,8 s, ponto B 4,1 s; `pousar: chegou em 27.7 s, erro -0.13 m, no chão e desarmado` (erro do pouso = altura do EKF acima da origem); exit 0. Bateria `nan` (SITL manda 0 V e carga −1). Em oito voos, a pose chegou entre 37,7 e 41,8 s (observação, não critério).
- Sem `SR0_*`: `não ficou pronto em 60 s: sem pose local em /uav1/mavros/local_position/pose (taxas SR0_*?)`, exit 1.
- MAVROS morto durante a pausa (`pause_s:=20`): `pairar: interrompido em 6.5 s ... no voo: pose local parada há 1.1 s`; o launch anuncia `mavros_node caiu (código -9); subindo de novo em 2 s` e sobe `mavros_node-5`; `watch_state`: GUIDED, armado, pose ≈ (0.02, 0.01, 9.90), idade da pose 0,1 s, ~10 poses/s. Ctrl+C depois: launch exit 0. Num ensaio anterior, morto no trajeto para A: as amostras depois do respawn mostravam o drone em ≈ (0.03, 5.02, 14.99). Só SITL: failsafes de rádio/GCS num drone real não foram configurados nem testados.
- Respawn: `OnProcessExit` próprio, só com código ≠ 0 e fora do encerramento (o `respawn=True` do launch volta também numa saída limpa).
- Log do MAVROS: `TM: Timesync mode: NONE`; avisos `plugin_denylist pattern 'image_pub'/'vision_speed_estimate' does not match any declared plugin` (nomes da própria `apm_pluginlists.yaml` do pacote; o `mavros_extras` instalado declara `vision_speed`).
- Testes: 15 contra um MAVROS de mentira (PreArm transitório só pelo começo do motivo, transitório e definitivo, modo que não confirma, nada enviado depois da parada, parada com serviço pendente, altura de decolagem conferida antes do arm, precedência parada/prazo/chegada e perda de pose no voo, sem pose, guardas do `goto`, parada durante o arm, recusas sem PreArm, decolagem longe da origem, pose não finita, pausa com pose parada) e 1 voo completo com SITL (skip sem SITL, plugin ou `nvidia-smi`; pula se 5760/9002 estiverem ocupadas; `flight_check` e launch em grupos próprios, encerrados por `c18_sitl.procs.check_stopped`) — `16 tests, 0 errors, 0 failures, 0 skipped`.
- Encerramento do `flight_check` (DEC-015): o nó sai do executor, o executor para, o fio termina, e só então o nó é destruído. Antes dessa ordem, uma execução imprimiu `The following exception was never retrieved: cannot use Destroyable because destruction was requested`.
- `parameter_bridge` às vezes sai com −11 no Ctrl+C (PEND-011, igual aos caps. 14–18).
