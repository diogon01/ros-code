# 10 — Parâmetros e launch: subir o sistema na ordem certa (cap. 10)

Escrito para o livro, com o desenho do launch do porte `ros2-lyrical` (`software/ros_ws/src/tcc_gazebo/launch/exp7_stack.launch.py`: `OpaqueFunction` 93/227, `TimerAction` 170–173, `OnProcessExit` do warmup 190–193, namespace do MAVROS 180–182) e a ideia do `scripts/exp7_mavlink_warmup.py` (só seguir quando a outra ponta está estável). Sobe os servidores dos caps. 7 (`c07_services`) e 9 (`c09_actions`).

## O que demonstra

- `config/uav.yaml`: parâmetros por nó com chave `/**/<nó>`, que casa em qualquer namespace.
- `wait_ready`: espera o serviço `goto` e a action `execute_sector_scan` aparecerem no grafo (descoberta, sem chamada), com prazo (`timeout_s`, 15 s, finito e positivo); sai com 0 ou com 1 dizendo o que faltou.
- O launch do porte não sobe a missão e sobe o MAVROS em qualquer saída do warmup; conferir o código de saída é melhoria deste laboratório.
- `launch/uav.launch.py` (argumentos `ns`, `gate:=pronto|tempo`, `server_delay`, `rows`, `cols`, `ready_timeout`): `gate:=pronto` sobe a missão no `OnProcessExit` do `wait_ready` com código 0; `gate:=tempo` sobe a missão 2 s depois, sem confirmar. O fim da missão encerra o launch.
- A validação de parâmetros (`check_params` + `add_on_set_parameters_callback`) fica no `scan_server` do cap. 9.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c10_bringup && source install/setup.bash
ros2 launch c10_bringup uav.launch.py
ros2 launch c10_bringup uav.launch.py gate:=tempo server_delay:=8.0
ros2 launch c10_bringup uav.launch.py server_delay:=8.0
ros2 launch c10_bringup uav.launch.py server_delay:=20.0
colcon test --packages-select c10_bringup
colcon test-result --test-result-base build/c10_bringup
```

## O que observar (execução de 2026-12-09)

- padrão: `UAV pronto em 0.3 s`, `concluída: fotos=12`, todos os processos `finished cleanly`.
- `gate:=tempo server_delay:=8.0`: `servidor de varredura indisponível`, cliente com código 1; em 3 de 5 execuções o `scan_server`, ainda subindo, recebeu SIGINT antes de instalar o tratador e morreu com `Traceback` (`KeyboardInterrupt`), `exit code -2`.
- `server_delay:=8.0`: `UAV pronto em 8.3 s` e varredura concluída.
- `server_delay:=20.0`: `não ficou pronto em 15 s: action execute_sector_scan`, `missão cancelada`.
- YAML com `scan_server:` (sem `/**`) e `step_s: 0.5`: o nó em `/uav1` ignora a chave e usa 0,2; varredura de 12 pontos em 2,2 s (contra 5,5 s com `/**`).
- `ros2 launch` sai com 0 em todos os cenários, inclusive com a missão cancelada: o `Shutdown` não propaga o código do filho.
- Testes: `5 tests, 0 errors, 0 failures, 0 skipped`.
