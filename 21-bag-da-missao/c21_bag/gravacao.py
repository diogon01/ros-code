"""A lista de gravação e a linha de comando do gravador (cap. 21)."""
import yaml


def load(path: str) -> tuple:
    """(tópicos, ações) do YAML de gravação."""
    with open(path) as f:
        g = yaml.safe_load(f)['gravacao']
    return list(g.get('topicos') or []), list(g.get('acoes') or [])


def record_cmd(out: str, topics, actions=()) -> list:
    """`ros2 bag record` com mcap, zstd_fast e tempo simulado.

    No Lyrical, a lista vai depois de `--topics`: posicional, a CLI recusa
    ('unrecognized arguments') e o gravador nem sobe. Tópico oculto na lista
    (os internos de uma action) exige `--include-hidden-topics`.
    """
    cmd = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast',
           '--use-sim-time', '-o', out, '--topics', *topics]
    if any('/_' in t for t in topics):
        cmd.append('--include-hidden-topics')
    if actions:
        cmd += ['--actions', *actions]
    return cmd
