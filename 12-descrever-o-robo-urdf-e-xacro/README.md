# Cap. 12 — Descrever o robô: URDF, xacro e a árvore de frames

Um robô de quatro pernas, didático, descrito em `urdf/cao.urdf.xacro`. A perna é escrita uma vez (macro `perna`) e usada quatro; cada perna tem três juntas (abdução, quadril e joelho), 12 ao todo. O nó `marcha` publica os ângulos das juntas em `/joint_states` (um trote: pernas em diagonal juntas), e o `robot_state_publisher` junta esses ângulos com o URDF e publica a árvore de frames (`/tf` e `/tf_static`).

```bash
colcon build --packages-select c12_robot && source install/setup.bash
X=$(ros2 pkg prefix c12_robot)/share/c12_robot/urdf/cao.urdf.xacro
xacro $X > cao.urdf && check_urdf cao.urdf          # a árvore de links
gz sdf -p cao.urdf > cao.sdf                          # o mesmo robô em SDF
ros2 launch c12_robot cao.launch.py                   # rviz:=true abre o RViz
ros2 run tf2_ros tf2_echo base_link fe_pe             # onde está o pé da frente esquerda
ros2 launch c12_robot cao.launch.py marcha:=false     # a falha: sem ângulos, sem árvore
colcon test --packages-select c12_robot && colcon test-result --test-result-base build/c12_robot
```

No RViz: *Fixed Frame* `base_link`, adicione *RobotModel* (tópico `/robot_description`) e *TF*.

## O que observar (2026-12-10)

- O xacro de 102 linhas vira um URDF de 332. O `check_urdf` mostra `root Link: base_link has 4 child(ren)` e cada perna como `ombro → coxa → canela → pe`.
- `gz sdf -p` converte sem erro, mas entrega 13 links e 12 juntas: os quatro pés, ligados por junta fixa, são fundidos nas canelas.
- Com a marcha: `/joint_states` a ~30 Hz, `/tf` a ~15 Hz (o `robot_state_publisher` limita a publicação a `publish_frequency`, 20 Hz por padrão); `tf2_echo base_link fe_pe` → `Translation: [0.302, 0.150, -0.377]` (varia com a marcha).
- Com `marcha:=false`: `Invalid frame ID "base_link" ... frame does not exist` (as juntas móveis não têm ângulo, então nada liga o corpo às pernas), mas `tf2_echo fe_canela fe_pe` → `[0.000, 0.000, -0.220]` (a junta fixa vai para `/tf_static`).
- Testes: 7 (12 juntas com eixo e limite, uma raiz só, massa em toda peça com corpo, pernas espelhadas, `check_urdf` aceita, a marcha respeita os limites, trote em pares diagonais).

Medidas e massas são de um robô de brinquedo, não de um modelo comercial.
