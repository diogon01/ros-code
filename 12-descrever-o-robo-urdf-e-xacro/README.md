# Cap. 12 — Descrever o robô: URDF, xacro e a árvore de frames

Um robô de quatro pernas, didático, descrito em `urdf/cao.urdf.xacro`. A perna é escrita uma vez (macro `perna`) e usada quatro; cada perna tem três juntas (abdução, quadril e joelho), 12 ao todo. O nó `marcha` publica os ângulos das juntas em `/joint_states` (um trote: pernas em diagonal juntas; parâmetro `passos_por_s` na faixa `(0, 5]`, padrão 1; 5 é um teto com folga: o joelho chega a 9,42 rad/s, abaixo dos 10 rad/s do URDF), e o `robot_state_publisher` junta esses ângulos com o URDF e publica a árvore de frames (`/tf` e `/tf_static`).

Medidas e massas são de um robô de brinquedo, não de um modelo comercial.

## Gerar, conferir e converter (um terminal)

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-select c12_robot && source install/setup.bash
X=$(ros2 pkg prefix c12_robot)/share/c12_robot/urdf/cao.urdf.xacro
xacro $X > /tmp/cao.urdf && check_urdf /tmp/cao.urdf
gz sdf -p /tmp/cao.urdf > /tmp/cao.sdf && grep -c '<link ' /tmp/cao.sdf
```

## Ver o cão andar (dois terminais, os dois com o mesmo `source`)

Terminal 1 (fica no ar até Ctrl+C):

```bash
ros2 launch c12_robot cao.launch.py          # rviz:=true abre o RViz (pacote rviz2)
```

Terminal 2 (pare cada comando com Ctrl+C):

```bash
ros2 topic hz /joint_states
ros2 topic hz /tf
ros2 run tf2_ros tf2_echo base_link fe_pe -r 5
ros2 param set /marcha passos_por_s 9.0      # recusado: Setting parameter failed (código 0)
```

No RViz: *Fixed Frame* `base_link`, adicione *RobotModel* (tópico `/robot_description`) e *TF*.

## A falha controlada

Pare o terminal 1 e suba sem a marcha: `ros2 launch c12_robot cao.launch.py marcha:=false`. No terminal 2, `ros2 run tf2_ros tf2_echo base_link fe_pe` e `ros2 run tf2_ros tf2_echo fe_canela fe_pe`.

## Testes

```bash
colcon test --packages-select c12_robot && colcon test-result --test-result-base build/c12_robot
```

## O que observar (2026-12-10)

- O xacro de 102 linhas vira um URDF de 332, com 17 links e 16 juntas. O `check_urdf` mostra `root Link: base_link has 4 child(ren)` e cada perna como `ombro → coxa → canela → pe`.
- `gz sdf -p` sai com 13 links e 12 juntas: os quatro pés, ligados por junta fixa, são fundidos nas canelas, mas continuam no SDF como `<frame name='fe_pe' ...>`.
- Com a marcha: `/joint_states` a ~30 Hz, `/tf` a ~15 Hz (o `robot_state_publisher` publica no máximo a `publish_frequency`, 20 Hz; com ângulos a cada 33 ms, publica um e pula o seguinte). `tf2_echo ... -r 5` mostra o pé mudando, por exemplo `[0.414, 0.150, -0.389]`, `[0.323, 0.150, -0.393]`, `[0.300, 0.150, -0.375]`. Sem `-r`, o `tf2_echo` lê a 1 Hz, o ritmo da marcha, e o pé parece parado.
- O `robot_state_publisher` avisa que a raiz `base_link` tem inércia e o KDL não usa a inércia da raiz; para a árvore de frames, não muda nada.
- `ros2 param set /marcha passos_por_s 9.0` → `Setting parameter failed: passos_por_s=9.0 fora de (0, 5.0]` (código de saída 0) e o parâmetro fica em 1.0; `2.0` é aceito em execução.
- Com `marcha:=false`: `Invalid frame ID "base_link" ... frame does not exist` (as juntas móveis não têm ângulo, então nada liga o corpo às pernas), mas `tf2_echo fe_canela fe_pe` → `[0.000, 0.000, -0.220]` (a junta fixa vai para `/tf_static`).
- Testes: 19 (12 juntas com eixo e limite; raiz única; toda peça alcançada uma vez a partir do corpo, e uma perna presa num laço é pega; massa em toda peça com corpo; pernas espelhadas; `check_urdf` aceita; a marcha respeita ângulos e velocidades; validação da frequência; mudança em execução aceita e valor inválido recusado sem mudar o parâmetro; trote em pares diagonais).
