# Cap. 24 — O porte lado a lado: o que mudou e o que quebrou

Um comparador de `package.xml` (`ros2 run c24_porte comparar <antigo> <novo>`) e os pares dos dois pacotes centrais do TCC, copiados dos ramos `main` (ROS 1 Noetic, catkin) e `ros2-lyrical` (ROS 2 Lyrical, ament) do repositório do TCC, com o mantenedor omitido (`exemplos/`). O comparador mostra formato, ferramenta de build, `build_type` exportado e dependências que saíram e entraram; sai com 1 se o pacote novo ainda usa catkin, depende de algo que só existe no ROS 1, não exporta `build_type` ou exporta `build_type` catkin. Lê manifestos de formato 1 (`run_depend`) a 3; não confere `CMakeLists.txt`, `setup.py` nem condições de dependência.

`exemplos/sem_build_type/` é a falha controlada: um pacote `ament_cmake` sem `<export><build_type>`. A pasta `exemplos/` tem `COLCON_IGNORE`, para não entrar no workspace do livro.

## Como rodar

```bash
colcon build --packages-select c24_porte && source install/setup.bash
EX=$(ros2 pkg prefix c24_porte)/share/c24_porte/exemplos
ros2 run c24_porte comparar $EX/tcc_mavros.noetic.xml $EX/tcc_mavros.lyrical.xml
ros2 run c24_porte comparar $EX/tcc_gazebo.noetic.xml $EX/tcc_gazebo.lyrical.xml
# falha controlada, num workspace à parte
mkdir -p ~/ws_c22/src && cp -r 24-porte-lado-a-lado/exemplos/sem_build_type ~/ws_c22/src/
(cd ~/ws_c22 && colcon list && colcon build && source install/setup.bash && ros2 pkg prefix sem_build_type)
colcon test --packages-select c24_porte && colcon test-result --test-result-base build/c24_porte
```

## O que observar (2026-12-10, `research/experiments/c24_porte_2026-12-10.txt` no repositório do livro)

- `tcc_mavros`: `formato 2 -> 3`, `catkin -> ament_cmake`, `build_type exportado: (nenhum) -> ament_cmake`, `rospy -> no ROS 2: rclpy`, `porte do package.xml: ok`.
- `tcc_gazebo`: `gazebo_ros -> no ROS 2: ros_gz_sim, ros_gz_bridge`, `ok`.
- Sem `build_type`: `colcon list` → `(ros.catkin)`; o build termina (`Finished`); `ros2 pkg prefix sem_build_type` → `Package not found` (o `AMENT_PREFIX_PATH` não ganha a pasta do pacote). Com o bloco, `(ros.ament_cmake)` e o pacote é encontrado.
- Testes: 6 (os dois pares passam; o pacote ROS 1 contra si mesmo é acusado; a falta de `build_type` é acusada; `build_type` catkin explícito é acusado; `run_depend` de formato 1 é lido).
