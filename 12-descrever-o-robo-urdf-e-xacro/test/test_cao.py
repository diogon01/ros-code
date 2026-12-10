"""Cap. 12: o URDF gerado pelo xacro e a marcha (sem grafo rodando)."""
import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import xacro

from c12_robot.marcha import JUNTAS, angulos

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


def test_trot_moves_diagonal_pairs_together():
    a = angulos(0.2)
    assert math.isclose(a['fe_quadril'], a['td_quadril'])
    assert math.isclose(a['fd_quadril'], a['te_quadril'])
    assert not math.isclose(a['fe_quadril'], a['fd_quadril'])
