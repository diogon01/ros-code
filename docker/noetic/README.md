# ROS 1 Noetic em Docker (Apêndice A)

O Noetic é para Ubuntu 20.04 e a máquina de referência roda Ubuntu 26.04. Este contêiner, sobre a imagem oficial `ros:noetic-ros-base`, traz um pacote catkin mínimo (`exemplo/`, pacote `ap_a_noetic`): um nó `rospy` que publica `/uav1/mission_state`, um launch XML que sobe o nó e um `rosbag record`.

```bash
docker build -t ros-book-noetic .
mkdir -p ~/ap_a
docker run --rm -it --name noetic -v ~/ap_a:/saida ros-book-noetic    # roslaunch ap_a_noetic demo.launch
# outro terminal:
docker exec -it noetic bash -c 'source /ws/devel/setup.bash; rosnode list; rostopic echo -n 2 /uav1/mission_state'
# Ctrl+C no primeiro terminal fecha o bag; ele fica em ~/ap_a/ap_a.bag (dono root)
docker run --rm -v ~/ap_a:/saida ros-book-noetic bash -c 'source /ws/devel/setup.bash; rosbag info /saida/ap_a.bag'
docker run --rm ros-book-noetic bash -c 'source /ws/devel/setup.bash; rostopic list'   # falha: sem mestre
```

O bag vai para `/saida` (monte uma pasta do host ali: o `--rm` apaga o contêiner e, sem o volume, o bag junto). O `CMD` usa `exec`, para o `roslaunch` ser o PID 1 e receber o Ctrl+C. A pasta `docker/` tem um `COLCON_IGNORE`: este pacote catkin não entra no `colcon build` do ROS 2.

Executado em 2026-12-10 (Docker 29.1.3; `research/experiments/apA_noetic_docker_2026-12-10.txt` no repositório do livro): `rosnode list` → `/estado_uav1`, `/gravador`, `/rosout`; `rostopic echo` → `data: "uav1: IDLE 17"`; depois do SIGINT (o contêiner parou em ~3 s), `rosbag info` num contêiner novo, sobre o volume, → `version: 2.0`, `duration: 8.5s`, 18 mensagens; `Ubuntu 20.04.6 LTS`, `noetic`. Sem mestre: `ERROR: Unable to communicate with master!`.
