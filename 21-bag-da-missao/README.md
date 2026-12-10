# Cap. 21 — O bag da missão: gravado, fechado e reproduzível

A missão do cap. 20 com o gravador **dentro do launch** (`launch/gravar.launch.py`): `ros2 bag record -s mcap --storage-preset-profile zstd_fast --use-sim-time --topics <lista>` com a lista seletiva de `config/gravacao.yaml` (sem `image_raw`; a action pelos tópicos internos, com `--include-hidden-topics`). Quando a missão termina, o launch manda SIGINT a todos, e o gravador fecha o mcap. `ros2 run c21_bag conferir <pasta>` confere se o bag fechou (`metadata.yaml`), se cada tópico da lista tem mensagens e se cada tópico tem mensagens (lendo o bag inteiro; o `metadata.yaml` precisa bater com a leitura) e se cada `CaptureEvent` tem id e arquivo próprios e aponta para uma imagem inteira (JPEG com início e fim, ou PNG, que o OpenCV decodifica), e se a meta da action terminou no bag; `--capturas N` exige exatamente N; sai 0 ou 1. Limite: um `metadata.yaml` refeito pelo `reindex` também passa no item "fechado".

## Pré-requisitos

Os do cap. 20 (SITL, `ardupilot_gazebo`, MAVROS 2, GPU). rosbag2 0.33.4 com o plugin mcap (`ros-lyrical-rosbag2-storage-mcap`).

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c21_bag && source install/setup.bash
ros2 launch c21_bag gravar.launch.py                       # diz "gravando em <pasta>"
ros2 run c21_bag conferir <pasta> --capturas 6
export ROS_DOMAIN_ID=77                                    # simulação desligada; nos dois terminais
ros2 run c19_mavros watch_state --seconds 15               # terminal 1, antes do play
ros2 bag play <pasta> --clock --start-offset 60            # terminal 2
# falha controlada: missão de novo; depois de "ponto 2/6":
PASTA=<pasta do "gravando em">; read -p 'pid do gravador-1: ' P && ps -o args= -p "$P" | grep -qF -- "-o $PASTA " && kill -9 "$P"
ros2 run c21_bag conferir <pasta> --capturas 6; ros2 bag reindex <pasta>; ros2 run c21_bag conferir <pasta> --capturas 6
colcon test --packages-select c21_bag && colcon test-result --test-result-base build/c21_bag
```

## O que observar (2026-12-10, `research/experiments/c21_bag_2026-12-10.txt` no repositório do livro)

- Bag conferido: 126,7 s, 12 537 mensagens, 860 KB; state 125, pose 824, statustext 22, odom 3727, 6 capturas com 6 imagens inteiras, feedback 6, status 3, meta SUCCEEDED.
- **`--actions` no rosbag2 0.33.4 corta a descoberta:** com `--actions /execute_sector_scan`, o gravador se inscreveu em três tópicos (a pose e os dois internos da action), declarou `All requested topics are subscribed` quando o MAVROS subiu só a pose, e `state`/`statustext` ficaram com 0. Reproduzido sem simulador (`/a /b /c` + action; `/b` e `/c` 8 s depois: não gravados; sem `--actions`: gravados). Hipótese (não conferida no código do rosbag2): os tópicos da action entram na conta dos pedidos. Contorno: listar `/<action>/_action/feedback` e `/status` com `--include-hidden-topics`.
- `--use-sim-time` sem `/clock`: o gravador espera (`waiting for /clock before starting recording`) e não grava nada.
- Lista posicional (sem `--topics`): a CLI recusa com código 2.
- Gravador em segundo plano num script: SIGINT ignorado (herdado); só SIGTERM fecha. No launch, o SIGINT vem do próprio launch e funciona.
- `kill -9` no gravador: sem `metadata.yaml`; `ros2 bag reindex` recuperou 48,7 s / 4547 mensagens, sem as capturas (que não tinham chegado ao disco). Com o gravador morto 3 s depois de começar, o reindex não abriu o arquivo.
- `ros2 bag info` mostra `Messages: 12528` para o mesmo bag (9 a menos que a soma dos tópicos: os 6 + 3 dos tópicos ocultos da action).
- `StorageFilter` do `rosbag2_py` deixou passar o tópico interno de uma action ao filtrar outro tópico; o `conferir` confere o nome.
- Encerramento no launch: SIGINT ao fim da missão; `sigterm_timeout` 20 s (SIGKILL 5 s depois); medido: `Recording stopped` ~0,3 s depois do SIGINT.
- Testes: 17, contra bags montados no próprio teste (sem simulador): bom, sem `metadata.yaml`, `metadata.yaml` que não bate, tópico/ação vazios, foto ausente, JPEG cortado, JPEG que não decodifica, meta sem estado final (inclusive só no feedback), `--capturas` sem o tópico de captura na lista, foto repetida, capturas de menos/de mais, fora de ordem, linha de comando.
