# 17 — O padrão adaptador: o robô não sabe quem é o autopiloto (cap. 17)

Interface enxuta de veículo a partir de `ros_iod/scripts/adapters/base.py` do porte (que junta veículo, planejamento e câmera): `ready`, `position`, `battery`, `goto(x, y, z, timeout_s, should_stop)`, `land`, `hold`. Desfechos com nome: `REACHED`, `REJECTED`, `TIMEOUT`, `ABORTED` (no TCC, os `goto` devolvem sempre `True`). Precedência a cada passo: parada, prazo, chegada; prazo não finito ou ≤ 0 → `REJECTED`. Relógio do prazo: tempo simulado próprio no cinemático, parede no Gazebo. Dois adaptadores: `KinematicVehicle` (sem ROS, para testes; cerca em caixa) e `GzVelocityVehicle` (sobre o UAV do cap. 15, nivelado: odometria + `cmd_vel` no corpo girado só pelo yaw, P saturado em 3 m/s, prazo de parede, velocidade zero ao sair do voo; `land` recusa — sem solo nem autopiloto). `scan_agent`: a action `ExecuteSectorScan` do cap. 9 sobre o veículo, com captura confirmada do cap. 16 (`capture:=true`). `captures_ok` conta só confirmações; parada consultada antes de cada ponto, no voo, na espera da captura e antes do `succeed`; a vaga de uma varredura por vez é reservada no `execute` e devolvida num `finally`; cancelamento e desfecho decididos sob o mesmo lock (cancelamento depois do desfecho é recusado); metas aceitas e ainda não executadas seguram o encerramento.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c17_vehicle && source install/setup.bash
ros2 launch c17_vehicle voo.launch.py                       # terminal 1 (backend:=gz, capture:=true)
# espere no log: 'pronto, fotos em ...' (captura) e 'veículo gazebo (velocidade), captura ligada';
# meta recusada com 'meta recusada: sem odometria' no log = simulador ainda subindo, repita
ros2 action send_goal --feedback /uav1/execute_sector_scan uav_interfaces/action/ExecuteSectorScan \
  "{sector_id: F1, grid_rows: 2, grid_cols: 3, standoff_m: 20.0, z_min: 50.0, z_max: 60.0}"
ls "$(ls -td ~/capturas_c17/uav1/*/ | head -1)"   # diretório desta execução (linha 'pronto, fotos em' do log)
ros2 launch c17_vehicle voo.launch.py backend:=kinematic capture:=false   # sem simulador
colcon test --packages-select c17_vehicle
colcon test-result --test-result-base build/c17_vehicle
```

## O que observar (execução de 2026-12-09, RTX 3050 6 GB)

- Gazebo: `SUCCEEDED`, `captures_ok: 6`, erros de chegada 0,19–0,30 m, 29,7 / 27,4 / 28,4 / 27,6 s de parede; seis JPEG.
- Cinemático: mesma meta, `SUCCEEDED` em 1,1 s de parede, `captures_ok: 0` (câmera desligada).
- `z_max: 150.0`: `ABORTED`, `captures_ok: 3`, `ponto 4 recusado: (-68.0, 5.0, 150.0) fora da cerca`; duas leituras com 2 s de intervalo: mesma posição perto de (−68, 4,7, 50), velocidade zero.
- Testes (sem SITL, sem simulador): plano, desfechos do cinemático (com precedência e prazos inválidos), pouso recusado no Gazebo, varredura completa, cerca, prazo (`ponto 1 prazo vencido: 0.5 s sem chegar`), cancelamento no voo, câmera de mentira (6 confirmações; `captura recusada sem motivo`; `cancelada na captura do ponto 1`), captura indisponível, `goto_timeout_s:=.nan` e backend desconhecido (FATAL), metas de mentira (cancelamento × desfecho sob um lock; meta aceita segura o encerramento; execute sem transição ainda roda; resultado nunca diz sucesso fora do SUCCEEDED), meta inválida — `18 tests, 0 errors, 0 failures, 0 skipped`.
