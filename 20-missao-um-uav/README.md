# Cap. 20 — A missão: um launch, um UAV, um setor varrido

Um launch sobe tudo o que o livro construiu: o mundo com o UAV do capítulo (template `worlds/uav_ardu.sdf.in`, derivado do `exp7_uav.sdf.in` do porte: `iris_with_standoffs` do `ardupilot_gazebo`, câmera 1280×853 a 2 Hz num braço fixo, odometria de verdade do Gazebo), o SITL e o MAVROS (cap. 19, que inclui o 18), uma ponte para câmera/odometria/junta, a árvore de frames (cap. 15), o nó de captura (cap. 16) e a missão. A missão é o agente do cap. 17 com o adaptador MAVROS (`MissionAgent.make_vehicle`) e um portão de estabilidade antes de cada captura. Ela espera a prontidão, decola, manda a meta da action, cancela no primeiro sinal ao processo `mission`, para o agente e **tenta pousar em qualquer desfecho**, dizendo `no chão` só com o pouso confirmado. Sai 0 só com o setor completo e o UAV no chão.

## Pré-requisitos

Os dos caps. 18 e 19 (SITL 4.4.4, `ardupilot_gazebo` 082a0fe compilado, MAVROS 2 com GeographicLib) e os pacotes dos caps. 6 e 14–17. GPU NVIDIA funcionando: a câmera precisa de renderização.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c20_mission && source install/setup.bash
ros2 launch c20_mission missao.launch.py            # fotos em ~/capturas_c20/uav1/<sessão>/
colcon test --packages-select c20_mission && colcon test-result --test-result-base build/c20_mission
```

Parâmetros da missão (nó `scan_agent`): `sector_id` W1, `rows` 2, `cols` 3, `standoff_m` 20, `z_min` 20, `z_max` 25, `ready_s` 120, `scan_s` 600; portão `settle_max_tilt_deg` 2, `settle_max_speed` 0,2 m/s, `settle_hold_s` 1, `settle_timeout_s` 10.

## Parar a missão

O primeiro SIGINT/SIGTERM **no processo `mission`** cancela a varredura e tenta pousar; o segundo interrompe também o pouso. **Ctrl+C no terminal do launch não pousa:** o launch encerra todos, inclusive o MAVROS. Use `kill -INT <pid>` com o número da linha `[mission-N]: process started with pid [...]`. Nas nossas execuções, o `ros2 launch` saiu com 0 também quando a missão falhou; o código que vale é o do nó `mission` (0 só com setor completo e pouso confirmado).

## O que observar (execuções de 2026-12-10, RTX 3050 6 GB)

- Sem o portão (1ª execução, código anterior): 6 capturas, `SUCCEEDED`, pouso; as fotos saíram com o horizonte inclinado — o UAV ainda freava quando chegou a 0,5 m do ponto (`research/experiments/c20_capturas_sem_portao.jpg` no repositório do livro).
- Com o código final (`research/experiments/c20_missao_final_2026-12-10.txt`): `pronto em 53.2 s`; em cada ponto `estável em 2.2–2.3 s` (inclinação 0,2–1,0°, velocidade 0,08–0,13 m/s); imagem 0,12–0,44 s depois do pedido; `varredura: SUCCEEDED, 6 capturas`; `pouso: chegou, no chão e desarmado`; `missão completa`; launch exit 0 em 138 s. Fotos niveladas: `c20_capturas_com_portao.jpg`.
- EKF × verdade do Gazebo: no portão, `EKF em map` z = 19,97 e a câmera (odom do Gazebo; braço 0,3 m à frente, 0,1 m abaixo) z = 19,14; sobram ~0,7 m a 20 m e ~0,9 m a 25 m (≈ 4 % da altura). Origem não investigada.
- Falha controlada `z_max:=130.0` (cerca em 120 m): `ponto 4 recusado: (-68.0, 5.0, 130.0) fora da cerca`; `varredura: ABORTED, 3 capturas`; pouso; `missão falhou: ...; no chão`; nó `mission` sai com 1. O `ros2 launch` sai com 0 (encerramento pedido pela missão): o código que importa é o da missão.
- Código final (rodada 4g: agente parado antes do LAND; velocidade = maior entre poses novas consecutivas; janela reinicia em buraco > 0,3 s; atitude inválida → `nan`): `estável em 2.3–3.5 s` (0,2–1,0°, 0,03–0,14 m/s), imagem +0,11–0,41 s, `SUCCEEDED, 6 capturas`, pouso, launch 157 s (rodada 4f, mesma lógica de velocidade: 2,6–6,9 s). `kill -INT` no `mission` depois do ponto 2: `servidor encerrando a caminho do ponto 3`, `ABORTED, 2 capturas`, `pouso: chegou, no chão e desarmado`, `missão falhou ...; no chão`, exit 1. EKF − câmera em z: 0,6–0,9 m a 20 m e 0,8–1,1 m a 25 m, já descontado o braço (3–5%).
- Testes (sem simulador): 9 — inclinação (e `nan` para atitude inválida) e o portão com relógio de mentira (estabiliza depois de frear; não estabiliza inclinado, com pose repetida do cache, num vaivém; prazo vence no instante exato; buraco na telemetria recomeça a contagem; parâmetros inválidos; precedência parada/telemetria).
- `parameter_bridge` sai com −11 no encerramento (PEND-011).
