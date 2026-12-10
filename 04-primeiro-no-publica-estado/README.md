# 04 — O primeiro nó: publicar estado (cap. 4)

Escrito para o livro. É a versão mínima, em ROS 2, do estado que o agente de UAV do TCC publicava (`iod_uav_agent.py`, `UavState`), com tipos padrão. A interface própria chega no capítulo 6.

## O que demonstra

- `uav_state` publica `battery` (`sensor_msgs/BatteryState`) e `pose` (`geometry_msgs/PoseStamped`, frame `map`) a 2 Hz, com timer de relógio de parede.
- `battery_watch` assina `battery` e avisa uma vez quando a carga cai abaixo de 95 %. O logger usa `warning()`: o atalho `warn()` não existe mais no rclpy do Lyrical.
- Os testes provam a regra de descarga e que o nó publica as duas mensagens.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-select c04_state && source install/setup.bash
ros2 run c04_state uav_state --ros-args -r __ns:=/uav1
# outro terminal
ros2 run c04_state battery_watch --ros-args -r __ns:=/uav1
ros2 topic list
ros2 topic echo --once /uav1/battery --field percentage
colcon test --packages-select c04_state
colcon test-result --test-result-base build/c04_state
```

## O que observar

- `ros2 topic list` mostra `/uav1/battery` e `/uav1/pose`.
- Depois de cerca de 8 s, o `battery_watch` imprime `[WARN] [...] [uav1.battery_watch]: bateria em 94.9%`.
- `kill -TERM` ou Ctrl+C encerram os dois nós com código 0 e sem traceback.
- `colcon test-result` termina com `4 tests, 0 errors, 0 failures, 0 skipped` (descarga, publicação, SIGINT e SIGTERM).

## Como o `main()` encerra (DEC-015)

SIGINT e SIGTERM só marcam um pedido de parada (`threading.Event`); o rclpy não instala tratadores (`SignalHandlerOptions.NO`). O laço `executor.spin_once(timeout_sec=0.1)` confere o pedido entre um callback e outro, e `executor.shutdown()` espera o que estiver em andamento antes de o `with rclpy.init()` fechar o contexto.

Por quê (2026-12-09): o padrão `with rclpy.init(): rclpy.spin(...)` terminou com `RCLError: failed to initialize wait set: the given context is not valid` em 8 de 8 SIGTERM; tratar SIGTERM em Python com `rclpy.spin` travava nós sem timer (6/6); levantar `KeyboardInterrupt` no tratador interrompia callbacks no meio. A versão atual: 32/32 encerramentos limpos via `ros2 run`. O teste `test_shutdown.py` guarda esse contrato; `c07_services` repete o teste com um nó sem timer.
