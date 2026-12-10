"""Cap. 12: o URDF gerado pelo xacro e a marcha (sem grafo rodando)."""
import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import xacro

from c12_robot.marcha import JUNTAS, MAX_PASSOS_POR_S, angulos, frequencia_valida

XACRO = os.path.join(os.path.dirname(__file__), '..', 'urdf', 'cao.urdf.xacro')


@pytest.fixture(scope='module')
def urdf():
    return xacro.process_file(XACRO).toxml()


@pytest.fixture(scope='module')
def robot(urdf):
    return ET.fromstring(urdf)


def test_one_macro_four_legs_twelve_joints(robot):
    revolute = [j for j in robot.findall('joint') if j.get('type') == 'revolute']
    assert len(revolute) == 12
    assert sorted(j.get('name') for j in revolute) == sorted(JUNTAS)
    for j in revolute:
        assert j.find('axis') is not None and j.find('limit') is not None


def test_tree_has_one_root(robot):
    links = {l.get('name') for l in robot.findall('link')}
    children = [j.find('child').get('link') for j in robot.findall('joint')]
    assert len(children) == len(set(children))            # ninguém tem dois pais
    assert links - set(children) == {'base_link'}         # uma raiz só
    assert len(links) == 1 + 4 * 4                         # corpo + 4 x (ombro, coxa, canela, pé)


def alcancados(robot):
    """Links alcançados a partir de base_link, ou None se algum aparece duas vezes."""
    filhos = {}
    for j in robot.findall('joint'):
        filhos.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
    vistos, fila = set(), ['base_link']
    while fila:
        n = fila.pop()
        if n in vistos:
            return None
        vistos.add(n)
        fila.extend(filhos.get(n, []))
    return vistos


def test_every_link_is_reached_once_from_the_root(robot):
    assert alcancados(robot) == {l.get('name') for l in robot.findall('link')}


def test_a_leg_closed_in_a_loop_is_caught(urdf):
    """Uma perna presa no próprio pé, solta do corpo, tem de falhar."""
    torto = ET.fromstring(urdf)
    for j in torto.findall('joint'):
        if j.get('name') == 'fe_abducao':
            j.find('parent').set('link', 'fe_pe')
    assert alcancados(torto) != {l.get('name') for l in torto.findall('link')}


def test_every_link_with_body_has_mass(robot):
    for link in robot.findall('link'):
        if link.find('visual') is not None:
            assert float(link.find('inertial/mass').get('value')) > 0, link.get('name')


def test_legs_are_mirrored(robot):
    xyz = {j.get('name'): j.find('origin').get('xyz') for j in robot.findall('joint')
           if j.get('name').endswith('_abducao')}
    fe = [float(v) for v in xyz['fe_abducao'].split()]
    td = [float(v) for v in xyz['td_abducao'].split()]
    assert fe == [-td[0], -td[1], td[2]]


@pytest.mark.skipif(shutil.which('check_urdf') is None, reason='check_urdf ausente')
def test_check_urdf_accepts_it(urdf, tmp_path):
    f = tmp_path / 'cao.urdf'
    f.write_text(urdf)
    out = subprocess.run(['check_urdf', str(f)], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout + out.stderr
    assert 'Successfully Parsed XML' in out.stdout


def test_gait_stays_inside_the_limits(robot):
    limits = {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
              for j in robot.findall('joint') if j.get('type') == 'revolute'}
    for k in range(200):
        for name, value in angulos(k * 0.01).items():
            lo, hi = limits[name]
            assert lo <= value <= hi, (name, value)


def test_gait_speed_stays_inside_the_limits(robot):
    vmax = {j.get('name'): float(j.find('limit').get('velocity'))
            for j in robot.findall('joint') if j.get('type') == 'revolute'}
    f, dt = MAX_PASSOS_POR_S, 1e-4
    for k in range(400):
        t = k * 0.005
        a, b = angulos(t, f), angulos(t + dt, f)
        for name in a:
            assert abs(b[name] - a[name]) / dt <= vmax[name], (name, t)


@pytest.mark.parametrize('f, ok', [(1.0, True), (MAX_PASSOS_POR_S, True), (6.0, False),
                                   (0.0, False), (-1.0, False), (float('nan'), False),
                                   (float('inf'), False), ('2', False)])
def test_frequency_validation(f, ok):
    assert frequencia_valida(f) is ok


def test_frequency_changes_at_runtime_and_invalid_is_refused():
    """Mudar em execução funciona; valor inválido é recusado e o parâmetro não muda."""
    import rclpy
    from rclpy.parameter import Parameter
    from c12_robot.marcha import Marcha
    rclpy.init()
    try:
        node = Marcha()
        ok = node.set_parameters([Parameter('passos_por_s', value=2.0)])[0]
        assert ok.successful and node._frequencia() == 2.0
        node._tick()
        bad = node.set_parameters([Parameter('passos_por_s', value=9.0)])[0]
        assert not bad.successful and 'fora de' in bad.reason
        assert node._frequencia() == 2.0
        node._tick()
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_trot_moves_diagonal_pairs_together():
    a = angulos(0.2)
    assert math.isclose(a['fe_quadril'], a['td_quadril'])
    assert math.isclose(a['fd_quadril'], a['te_quadril'])
    assert not math.isclose(a['fe_quadril'], a['fd_quadril'])
