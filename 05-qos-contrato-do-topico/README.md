# 05 — QoS: todo tópico tem contrato (cap. 5)

Escrito para o livro. Os três perfis em `c05_qos/profiles.py` são cópias dos usados no porte `ros2-lyrical` do TCC: `qos_profile_sensor_data` para a telemetria do MAVROS 2, `WIND_QOS`/`LATCHED` para o vento e `IMAGE_QOS` para a câmera.

## O que demonstra

- `wind_pub` anuncia a velocidade do vento **uma vez**, na partida, com o perfil escolhido (`-p qos:=sensor|latched`).
- `wind_sub` assina com o perfil escolhido e imprime o que chega.
- Os testes executam o contrato: o assinante tardio recebe o último valor só com TRANSIENT_LOCAL dos dois lados; o assinante volátil fica mudo **sem aviso**; publicador best effort com assinante confiável é incompatível e dispara o evento; publicador confiável atende assinante best effort.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-select c05_qos && source install/setup.bash
ros2 run c05_qos wind_pub --ros-args -p qos:=latched
# outro terminal, alguns segundos depois
ros2 run c05_qos wind_sub --ros-args -p qos:=latched
ros2 topic info -v /wind_mps
colcon test --packages-select c05_qos
colcon test-result --test-result-base build/c05_qos
```

## O que observar

Ver a seção "O que observar" do capítulo 5: as saídas reais estão lá.
