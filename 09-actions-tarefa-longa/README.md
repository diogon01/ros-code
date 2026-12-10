# 09 — Actions: tarefa longa com feedback e direito a cancelar (cap. 9)

Porte para ROS 2 do `SimpleActionServer` de varredura do agente do TCC (`main:software/ros_ws/src/ros_iod/scripts/iod_uav_agent.py`, `on_scan`, linhas 87–175) e da interface `iod_msgs/action/ExecuteSectorScan.action` (aqui `uav_interfaces`, com `sector_id` no lugar de `face_id`). O voo é simulado: cada ponto leva `step_s` e gasta `battery_per_wp`.

## O que demonstra

- `scan_server`: `ActionServer` em `execute_sector_scan` num `MultiThreadedExecutor(num_threads=4)` (cap. 8). O `execute` roda como tarefa do executor, fora de grupos de callback (`rclpy/action/server.py`, `create_task`); o laço bloqueia, então o cancelamento precisa de outra thread. Recusa meta inválida (grade vazia ou acima de 400 pontos, valor não finito, distância não positiva, `z_min >= z_max`), varredura simultânea (vaga reservada no aceite) e metas novas durante o encerramento; aborta com bateria abaixo de 20 %; aborta a varredura em curso quando o processo recebe SIGINT/SIGTERM (o voo espera em fatias de 0,05 s: com `step_s:=30`, saída em 1,55 s) e dá até 1 s para o resultado sair. Parâmetros `step_s` e `battery_per_wp` validados no construtor (inválido → `[FATAL]`, exit 1) e em `ros2 param set` (`on_set` confere, `post_set` aplica; o par é lido no começo de cada ponto).
- `scan_client ROWS COLS [CANCELAR_APOS_S]`: mostra o feedback e sai com 0 (concluída), 1 (indisponível), 2 (recusada), 3 (abortada), 4 (cancelada) ou 5 (sem resultado no prazo, ou desfecho desconhecido). O cancelamento espera a confirmação do servidor por até 5 s.

## Como rodar

Dois terminais, ambos com `cd ~/ros_ws && source /opt/ros/lyrical/setup.bash`. Num deles: `colcon build --packages-up-to c09_actions`. Depois `source install/setup.bash` nos dois.

Terminal 1 (fica no ar):

```bash
ros2 run c09_actions scan_server --ros-args -r __ns:=/uav1
```

Terminal 2:

```bash
ros2 run c09_actions scan_client 3 4 --ros-args -r __ns:=/uav1; echo $?
ros2 run c09_actions scan_client 6 5 1.0 --ros-args -r __ns:=/uav1; echo $?
ros2 run c09_actions scan_client 0 5 --ros-args -r __ns:=/uav1; echo $?
ros2 action send_goal -f /uav1/execute_sector_scan uav_interfaces/action/ExecuteSectorScan \
  "{sector_id: S2, grid_rows: 1, grid_cols: 2, standoff_m: 6.0, z_min: 5.0, z_max: 25.0}"
```

Bateria curta: no terminal 1, Ctrl+C e `ros2 run c09_actions scan_server --ros-args -r __ns:=/uav1 -p battery_per_wp:=0.05`; no 2, `scan_client 6 5`. Para voltar ao padrão, suba o servidor de novo sem o `-p`.

Testes (terminal 2):

```bash
colcon test --packages-select c09_actions
colcon test-result --test-result-base build/c09_actions
```

## O que observar (execução de 2026-12-09)

- `3 4`: 12 feedbacks e `concluída: fotos=12, detalhe="setor S1 completo"` (0).
- `6 5 1.0`: `cancelada: fotos=5, detalhe="cancelada após o ponto 5"` (4).
- `0 5`: `meta recusada pelo servidor` (2).
- servidor com `-p battery_per_wp:=0.05`, `6 5`: `abortada: fotos=17, detalhe="bateria em 15% no ponto 17: abortada"` (3).
- SIGINT no servidor no meio de `6 5`: cliente `abortada ... "servidor encerrando"` (3), servidor 0, nas 10 tentativas; sem `never retrieved` nem `[ERROR]` na saída (depois de `remove_node`, volta vazia, `shutdown()`, `action.destroy()` e `destroy_node()`). As contagens de fotos na cancelada e na abortada dependem do instante do pedido.
- Falha controlada (`SingleThreadedExecutor` no servidor, `6 5 1.0`): cancelamento não atendido, `concluída: fotos=30`, código 0, 7,1 s.
- Testes: `11 tests, 0 errors, 0 failures, 0 skipped` (inclui duas metas simultâneas: uma aceita, outra recusada; o código 5; YAML com e sem `/**` pelo rcl; `set_parameters` recusado e aceito).
