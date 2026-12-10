# 11 — Lifecycle: o nó que só trabalha quando mandam (cap. 11, extra)

Escrito para o livro: nem o TCC (ROS 1) nem o porte `ros2-lyrical` usam nós gerenciados. Variante gerenciada do nó de estado do cap. 4 (`c04_state/uav_state.py`): mesmo nome e mesmos tópicos; o resto do livro continua com o nó simples.

## O que demonstra

- `managed_state`: `LifecycleNode` `uav_state` com `period_s` (0,5) e `drain_per_tick` (0,003). `on_configure` valida (FAILURE com valor inválido) e cria publicadores gerenciados; `on_activate` cria o timer; `on_deactivate` destrói o timer (sem isso, a bateria anda com o nó inativo, e o `publish()` descarta em silêncio); `on_cleanup` volta a unconfigured.
- `bring_up`: `configure` + `activate` por `change_state`, com prazo; sai com 0 (estado confirmado `active`), 1 (serviços indisponíveis), 2 (transição recusada) ou 3 (sem resposta no prazo).
- `cleanup` e `shutdown` usam `destroy_lifecycle_publisher` (o publicador sai da lista gerenciada); `shutdown` leva a `finalized [4]`, e o processo segue vivo até o Ctrl+C.

## Como rodar

Dois terminais, ambos com `cd ~/ros_ws && source /opt/ros/lyrical/setup.bash`; num deles `colcon build --packages-up-to c11_lifecycle`; depois `source install/setup.bash` nos dois.

Terminal 1: `ros2 run c11_lifecycle managed_state --ros-args -r __ns:=/uav1`

Terminal 2:

```bash
ros2 lifecycle get /uav1/uav_state
ros2 lifecycle set /uav1/uav_state configure
ros2 lifecycle set /uav1/uav_state activate
ros2 topic echo --once /uav1/battery --field percentage
ros2 lifecycle set /uav1/uav_state deactivate
ros2 lifecycle set /uav1/uav_state cleanup
ros2 run c11_lifecycle bring_up --ros-args -r __ns:=/uav1; echo $?
colcon test --packages-select c11_lifecycle
colcon test-result --test-result-base build/c11_lifecycle
```

## O que observar (execução de 2026-12-09)

- `unconfigured [1]` → `inactive [2]` → ativo; `echo` só recebe com o nó ativo (`0.9879999756813049`).
- `configure` num nó ativo: `Unknown transition requested` (exit 1). `configure` com `period_s` 0: `Transitioning failed`, **exit 0**, nó `unconfigured`, log `configuração recusada: period_s precisa ser positivo`.
- `bring_up`: `uav_state: active` (0); de novo: `transição recusada; uav_state ficou em active` (2).
- Desativado por 5 s: retoma 0,988 → 0,985; sem destruir o timer, 0,988 → 0,955.
- Testes: `8 tests, 0 errors, 0 failures, 0 skipped`; sem as duas linhas do timer, `test_publishes_only_when_active` falha (`0.931 == 0.961`).
