# 00 — Modelo de pacote de capítulo

Este diretório **não é um capítulo**. É o gabarito dos diretórios reais `NN-slug/`, escrito antes do primeiro exemplo para que a convenção não seja reconstruída de memória a cada capítulo (DEC-010 em `../../ros/editorial/00_CONTROL_ROOM.md`).

Cada `NN-slug/` é um **pacote ROS 2 `ament_python`** com nome curto `cNN_<nome>` (ex.: `c04_state`; pacote ROS não aceita hífen nem começa com dígito; DEC-014). O `main()` dos nós segue a DEC-015: SIGINT e SIGTERM só pedem a parada, e o laço `spin_once(0.1)` sai entre um callback e outro. O `NN-slug` da pasta é idêntico ao do livro (`\codigocap{NN-slug}`). Capítulo conceitual sem código tem só o `README.md`.

## Forma mínima

```
NN-slug/
├── README.md               as 5 seções abaixo
├── package.xml             formato 3, build_type ament_python
├── setup.py / setup.cfg    entry points = executáveis do capítulo
├── resource/cNN_slug       marcador do ament_index
├── cNN_slug/               código (identificadores em inglês)
├── launch/*.launch.py      quando o capítulo sobe mais de um nó
└── test/test_*.py          pytest via colcon; roda também sem pytest
```

## As 5 seções do README de capítulo

1. `# NN — Título curto (cap. N)` e uma frase sobre o que o exemplo é e de onde vem (TCC, porte `ros2-lyrical` ou escrito para o livro).
2. **O que demonstra**: contrato → o que o teste prova.
3. **Como rodar**: `colcon build`, `ros2 run`/`ros2 launch` e `colcon test`.
4. **O que observar**: a saída esperada, linha a linha.
5. **Estrutura**: a árvore, quando passar da forma mínima.

## Como rodar este modelo

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-select c00_chapter_template --symlink-install
source install/setup.bash
ros2 run c00_chapter_template hello            # publica em /status
ros2 launch c00_chapter_template hello.launch.py   # o mesmo nó em /uav1/status
colcon test --packages-select c00_chapter_template && colcon test-result --verbose
```

## O que observar

`ros2 topic echo /status` mostra `uav1 alive #1`, `#2` e assim por diante, a cada `period_s` segundos (parâmetro, padrão 0,5).

## Regras que valem para todo capítulo

1. **Código real e executado.** Um exemplo só vai para o livro depois de rodar, com linha no registro de execução (`../../ros/editorial/06_TECHNICAL_FACT_CHECK.md`) e estado em `09_EXAMPLES_STATUS.md`.
2. **Identificadores em inglês**, iguais no `ros-code` e no `ros-en-code`. Só README, comentários e docstrings são traduzidos.
3. **Determinismo nos testes:** nada aleatório sem semente; um teste de grafo tem prazo explícito.
4. **Sem segredos** e sem dados privados do TCC.
5. **ROS 1 só em Docker** (`../docker/noetic/`).
