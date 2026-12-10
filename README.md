# ros-code — código companheiro do livro de ROS 2 (edição em português)

Uma pasta por capítulo (`NN-slug/`), e cada uma é um pacote ROS 2 com README, testes e as saídas que obtivemos ao rodar. O livro termina com um UAV simulado que decola de uma plataforma *offshore*, varre um setor, fotografa, pousa e deixa um bag que se confere.

## Ambiente

Todo o código foi executado em Ubuntu 26.04 com ROS 2 Lyrical, Gazebo Jetty (gz-sim 10), `ros_gz` 3.0.10, ArduCopter 4.4.4 SITL e MAVROS 2.16.0. Outras versões podem funcionar, mas não foram testadas.

```bash
mkdir -p ~/ros_ws/src && cd ~/ros_ws/src
git clone https://github.com/diogon01/ros-code.git
cd ~/ros_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

Se houver outro `python3` no `PATH` antes do do sistema, os pacotes `ament_cmake` podem pegá-lo; nesse caso, use `colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`.

O SITL do ArduCopter e o plugin `ardupilot_gazebo` não fazem parte deste repositório: o README do capítulo 18 mostra como baixar o binário oficial (com o SHA-256 conferido) e compilar o plugin.

## Capítulos

| Pasta | Assunto |
|---|---|
| `03-workspace-que-a-serie-herda` | workspace e convenções |
| `04-primeiro-no-publica-estado` | o primeiro nó |
| `05-qos-contrato-do-topico` | QoS |
| `06-interfaces-antes-do-codigo` | mensagens, serviços e actions próprios |
| `07-servicos-pergunta-e-resposta` | serviços |
| `08-executores-quem-roda-quando` | executores |
| `09-actions-tarefa-longa` | actions |
| `10-parametros-e-launch` | parâmetros e launch |
| `11-lifecycle-nos-gerenciados` | nós gerenciados |
| `12-descrever-o-robo-urdf-e-xacro` | o robô de quatro pernas em URDF e xacro |
| `13-mundo-e-modelo-em-sdf` | o mundo no Gazebo Jetty |
| `14-ponte-ros-gz` | a ponte Gazebo ↔ ROS |
| `15-sensores-e-tf2` | sensores e transformadas |
| `16-camera-e-evento-de-captura` | câmera e captura confirmada |
| `17-adaptador-de-autopiloto` | o adaptador de autopiloto |
| `18-sitl-autopiloto-no-laco` | ArduCopter SITL no laço |
| `19-mavros2-ponte-mavlink` | MAVROS 2 |
| `20-missao-um-uav` | a missão completa |
| `21-bag-da-missao` | o bag da missão e a conferência |
| `24-porte-lado-a-lado` | o porte ROS 1 → ROS 2 |
| `25-diagnostico-e-proximo-voo` | diagnóstico |
| `docker/noetic` | ROS 1 Noetic em contêiner (cap. 22 e Apêndice A); fora do `colcon` |
| `00-chapter-template` | gabarito das pastas de capítulo |

Os capítulos 1, 2 e 23 são conceituais e não têm pasta; o 22 usa `docker/noetic`.

## Licenças

- Código: MIT (`LICENSE`).
- Modelo da plataforma em `13-mundo-e-modelo-em-sdf/models/oil_rig_benkos/`: "Oil Rig - Low Poly", de Benkos, sob CC BY 4.0, com as alterações descritas em `ATTRIBUTION.md` na mesma pasta.
- O modelo do UAV (`iris_with_gimbal`) e a configuração do ArduPilot vêm do `ArduPilot/ardupilot_gazebo` (LGPL-3.0), usados por referência e não copiados aqui.

## Erratas

Abra uma *issue*. Não publique credenciais nem dados pessoais.
