# 08 — Executores e callbacks: quem roda quando (cap. 8)

Escrito para o livro. Usa o servidor `goto_server` do cap. 7 (`c07_services`) e a interface `GotoWaypoint` (`uav_interfaces`). O modo `thread` reproduz o desenho do porte `ros2-lyrical` (`exp7_roi_serpentine_mission.py:405–408`: `MultiThreadedExecutor` girando numa thread daemon, missão na thread principal).

## O que demonstra

`ros2 run c08_executors mission --ros-args -r __ns:=/uav1 -p mode:=<modo>` visita três pontos chamando `goto`. Um timer de 0,1 s (o "pulso") mostra se o nó continua vivo durante a espera.

| modo | executor | chamada | resultado |
|---|---|---|---|
| `naive` | uma thread | `call()` dentro do timer | `travado`, 0 pulsos |
| `mt` | `MultiThreadedExecutor(num_threads=4)` + grupos separados | `call()` dentro do timer | `chegou` |
| `async` | uma thread | `await call_async()` num callback `async`, com vigia de 3 s no pulso | `chegou` |
| `thread` | `MultiThreadedExecutor` numa thread | `call()` num laço na thread principal | `chegou` |

## Como rodar

Dois terminais, ambos com `cd ~/ros_ws && source /opt/ros/lyrical/setup.bash`. Num deles: `colcon build --packages-up-to c08_executors`. Depois `source install/setup.bash` nos dois.

Terminal 1 (fica no ar):

```bash
ros2 run c07_services goto_server --ros-args -r __ns:=/uav1 -p delay_s:=1.0
```

Terminal 2 (um modo por vez):

```bash
ros2 run c08_executors mission --ros-args -r __ns:=/uav1 -p mode:=naive
ros2 run c08_executors mission --ros-args -r __ns:=/uav1 -p mode:=mt
colcon test --packages-select c08_executors
colcon test-result --test-result-base build/c08_executors
```

## O que observar (execução de 2026-12-09)

- `naive`: três `-> travado (pulsos durante a espera: 0)`, 11,0 s no total, enquanto o servidor registrava `chegou a (...)` para os três pontos.
- `mt`, `async`, `thread`: três `-> chegou`, 10–11 pulsos por espera, 4,7–5,3 s no total.
- Parada no meio de um ponto (servidor com 2 s): `mt`, `async` e `thread` saem com 0 e registram o ponto em curso como `chegou`. Mensagem `never retrieved` na saída: 0/10 por modo, depois de `remove_node` + volta vazia antes do `shutdown()`.
- Testes: `8 tests, 0 errors, 0 failures, 0 skipped` (4 em processo: parada no meio de um ponto em `mt`, `async`, `thread`; `async` contra servidor que leva 30 s).
