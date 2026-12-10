# 03 — O workspace que a série herda (cap. 3)

O primeiro pacote do livro, gerado com `ros2 pkg create --build-type ament_python --license MIT --node-name status_node c03_workspace` no ROS 2 Lyrical e mantido como saiu do gerador. As únicas mudanças são o mantenedor e a descrição.

## O que demonstra

A anatomia de um pacote `ament_python`: `package.xml`, `setup.py`, `setup.cfg` e o marcador em `resource/`. Mostra também o caminho do código-fonte até um executável que o `ros2 run` encontra. Os testes gerados (copyright, flake8, mypy, pep257, xmllint) provam que o pacote segue as convenções do ament.

## Como rodar

Na raiz do workspace (a pasta que contém `src/`):

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-select c03_workspace
source install/setup.bash
ros2 run c03_workspace status_node
colcon test --packages-select c03_workspace && colcon test-result --verbose
```

## O que observar

- `ros2 run` imprime `Hi from c03_workspace.`
- `ros2 pkg prefix c03_workspace` aponta para `install/c03_workspace`.
- `colcon test-result` termina com `5 tests, 0 errors, 0 failures, 1 skipped`.

## Falhas controladas do capítulo

- Num terminal sem `source install/setup.bash`, o `ros2 run` responde `Package 'c03_workspace' not found`.
- Sem o arquivo `resource/c03_workspace`, o `colcon build` falha com `error: can't copy 'resource/c03_workspace': doesn't exist or not a regular file`.
