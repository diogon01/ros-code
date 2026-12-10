# 07 — Serviços: pergunta, resposta e o silêncio no meio (cap. 7)

Escrito para o livro, com a interface `uav_interfaces/srv/GotoWaypoint` do capítulo 6. O padrão de cliente (esperar o serviço, `call_async`, prazo, `remove_pending_request`) é o mesmo do porte `ros2-lyrical` (`exp7_roi_serpentine_mission.py:152–164`), aqui sem threads: o cliente é um processo curto que gira o próprio nó.

## O que demonstra

- `goto_server` responde `GotoWaypoint` em `goto`; recusa altitude fora de (0, 50] m; `-p delay_s:=8.0` o torna lento (dorme dentro do callback, de propósito).
- `goto_client X Y Z` sai com 0 (chegou), 1 (serviço indisponível), 2 (sem resposta no prazo) ou 3 (recusado).
- Os testes executam os quatro desfechos.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c07_services && source install/setup.bash
ros2 run c07_services goto_server --ros-args -r __ns:=/uav1
ros2 run c07_services goto_client 1 2 10 --ros-args -r __ns:=/uav1; echo $?
colcon test --packages-select c07_services
colcon test-result --test-result-base build/c07_services
```

## O que observar (execução de 2026-12-09)

- Sem servidor: `serviço goto indisponível`, saída 1.
- Ponto válido: `chegou: err_m=0.00`, saída 0; o servidor registra `chegou a (1.0, 2.0, 10.0)`.
- `z=80`: `servidor recusou o ponto`, saída 3.
- Servidor com `delay_s:=8.0`: `serviço goto não respondeu no prazo`, saída 2, em cerca de 7 s.
- Com espera de descoberta de 2 s, uma rodada declarou indisponível um servidor que estava no ar; por isso a espera padrão é 5 s.
