"""Cap. 24: o comparador de package.xml, contra os pares do porte (sem ROS rodando)."""
import os

from c24_porte.comparar import compare, read

EX = os.path.join(os.path.dirname(__file__), '..', 'exemplos')


def ex(name):
    return read(os.path.join(EX, name))


def test_port_of_tcc_mavros_passes():
    lines, problems = compare(ex('tcc_mavros.noetic.xml'), ex('tcc_mavros.lyrical.xml'))
    text = '\n'.join(lines)
    assert problems == [], text
    assert 'formato 2 -> 3' in text and 'catkin -> ament_cmake' in text
    assert 'rospy -> no ROS 2: rclpy' in text


def test_port_of_tcc_gazebo_passes():
    lines, problems = compare(ex('tcc_gazebo.noetic.xml'), ex('tcc_gazebo.lyrical.xml'))
    assert problems == [], lines
    assert any('gazebo_ros -> no ROS 2: ros_gz_sim' in x for x in lines)


def test_the_old_package_is_flagged_as_ros1():
    _lines, problems = compare(ex('tcc_mavros.noetic.xml'), ex('tcc_mavros.noetic.xml'))
    assert any('catkin' in p for p in problems)
    assert any('rospy' in p for p in problems)
    assert any('build_type' in p for p in problems)


def test_missing_build_type_is_flagged():
    new = read(os.path.join(EX, 'sem_build_type', 'package.xml'))
    _lines, problems = compare(ex('tcc_mavros.noetic.xml'), new)
    assert problems == ['sem <export><build_type>: o colcon trata o pacote como ros.catkin']


def test_explicit_catkin_and_format1_run_depend_are_flagged():
    old = {'name': 'x', 'format': '1', 'buildtool': ['catkin'], 'build_type': None, 'deps': []}
    new = {'name': 'x', 'format': '3', 'buildtool': ['ament_cmake'], 'build_type': 'catkin',
           'deps': []}
    _lines, problems = compare(old, new)
    assert problems == ['build_type catkin: o pacote continua sendo de ROS 1']


def test_format1_run_depend_is_read(tmp_path):
    f = tmp_path / 'package.xml'
    f.write_text('<package><name>v</name><buildtool_depend>catkin</buildtool_depend>'
                 '<run_depend>rospy</run_depend></package>')
    pkg = read(str(f))
    assert pkg['format'] == '1' and pkg['deps'] == ['rospy']
