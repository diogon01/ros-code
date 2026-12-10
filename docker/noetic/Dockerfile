# ROS 1 Noetic em contêiner, para ler e executar os exemplos do cap. 2 (Apêndice A).
# Imagem oficial do Docker Hub; o Noetic saiu de suporte em 31/05/2025.
FROM ros:noetic-ros-base
SHELL ["/bin/bash", "-c"]
# Um pacote catkin mínimo: um nó rospy, um launch XML e o rosbag.
COPY exemplo /ws/src/ap_a_noetic
RUN source /opt/ros/noetic/setup.bash && cd /ws && catkin_make -DCMAKE_BUILD_TYPE=Release > /dev/null
# O bag vai para /saida: monte uma pasta do host ali para ele sobreviver ao contêiner.
RUN mkdir -p /saida
WORKDIR /ws
# exec: o roslaunch vira o PID 1 e recebe o Ctrl+C (SIGINT) direto.
CMD ["bash", "-c", "source /ws/devel/setup.bash && exec roslaunch ap_a_noetic demo.launch"]
