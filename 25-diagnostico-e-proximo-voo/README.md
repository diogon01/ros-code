# Cap. 25 — Diagnóstico: quando o robô para, por onde começar

Uma cena pequena com a forma de um sintoma real do porte (um assinante recebe, o outro não, e o nó mudo continua rodando; a cena é uma causa possível, não a causa do porte) e uma ferramenta que olha o grafo de fora:

- `ros2 launch c25_diag cena.launch.py [captura_confiavel:=false]`: `publicador` (pose a 10 Hz em `/uav1/pose`, `BEST_EFFORT`), `registro` (`BEST_EFFORT`) e `captura` (`RELIABLE` por padrão: a falha).
- `ros2 run c25_diag diagnosticar <tópico> [--segundos 3]`: lista publicadores e assinantes (nome completo) com o QoS de cada um, aponta os pares incompatíveis pela regra do próprio ROS 2 (`rclpy.qos.qos_check_compatible`), mostra os pares que a regra não decide como `INCONCLUSIVO`, acusa tipos ou definições (hash do tipo) diferentes no tópico, mostra como `INCONCLUSIVO` a definição que não dá para conferir (hash indisponível), só compara pares do mesmo tipo, e escuta como testemunha com `BEST_EFFORT/VOLATILE` (aceita qualquer publicador e conta só tráfego novo). Sai 1 se há par incompatível, tipos diferentes, nenhum publicador ou nenhuma mensagem na janela; um par incompatível não quer dizer que os outros não funcionem. Espera 1 s pela descoberta; `--segundos` precisa ser finito e maior que zero; a fila da testemunha é 10, e num tópico muito rápido, com o processo atrasado, a contagem pode ficar abaixo do real.

## Como rodar

```bash
colcon build --packages-select c25_diag && source install/setup.bash
ros2 launch c25_diag cena.launch.py                      # terminal 1
# terminal 2: o mesmo source install/setup.bash e o mesmo ROS_DOMAIN_ID
ros2 run c25_diag diagnosticar /uav1/pose
ros2 bag record -o cena --topics /uav1/pose              # Ctrl+C depois de ~5 s
ros2 bag info cena
ros2 launch c25_diag cena.launch.py captura_confiavel:=false   # a correção
colcon test --packages-select c25_diag && colcon test-result --test-result-base build/c25_diag
```

## O que observar (2026-12-10, `research/experiments/c25_diagnostico_2026-12-10.txt` no repositório do livro)

- Com a falha: `captura: 0 poses até agora`, `registro: 139 poses`; `diagnosticar` → `testemunha (BEST_EFFORT/VOLATILE): 31 mensagens em 3 s (10.3 Hz)`, `PROBLEMA: /publicador -> /captura incompatível: ERROR: Best effort publisher and reliable subscription;`, exit 1; bag: 44 mensagens em 4,3 s.
- O ROS 2 avisa uma vez, na descoberta, nas duas pontas (`offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY`).
- Com `captura_confiavel:=false`: `captura: 139 poses`, `diagnóstico: sem problema no contrato`, exit 0.
- Domínio vazio: `0 publicador(es)`, `PROBLEMA: ninguém publica neste tópico`, exit 1.
- Testes: 11 (hash indisponível como inconclusivo, sem acusar; par incompatível acusado, grafo compatível limpo, par indecidível como inconclusivo, testemunha compatível com os quatro perfis de publicador, tipos diferentes sem par cruzado, mesma definição com hash diferente, quatro janelas inválidas recusadas e uma válida).
