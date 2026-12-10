"""Compara o package.xml de um pacote antes e depois do porte ROS 1 -> ROS 2 (cap. 24).

    ros2 run c24_porte comparar <antigo/package.xml> <novo/package.xml>

Mostra o formato, a ferramenta de build, o build_type exportado e as
dependências que saíram e entraram. Sai com 1 se o pacote novo ainda tem cara
de ROS 1: ferramenta catkin, dependência que só existe no ROS 1, nenhum
<export><build_type> (o colcon então o trata como ros.catkin) ou um build_type
catkin explícito. Lê manifestos de formato 1 (run_depend) a 3; não confere o
CMakeLists.txt, o setup.py nem as condições de dependência.
"""
import sys
import xml.etree.ElementTree as ET

# Dependências que só existem no ROS 1, com o par usual no ROS 2.
ROS1_ONLY = {
    'catkin': 'ament_cmake ou ament_python',
    'rospy': 'rclpy',
    'roscpp': 'rclcpp',
    'roslaunch': 'launch, launch_ros',
    'rosbag': 'rosbag2 (ros2bag, rosbag2_py)',
    'rostest': 'launch_testing',
    'message_generation': 'rosidl_default_generators',
    'message_runtime': 'rosidl_default_runtime',
    'gazebo_ros': 'ros_gz_sim, ros_gz_bridge',
    'gazebo_plugins': 'sistemas do gz-sim, declarados no SDF',
    'hector_gazebo_plugins': 'sensores do gz-sim (ou o que o autopiloto já fornece)',
    'tf': 'tf2_ros',
}
KINDS = ('depend', 'build_depend', 'build_export_depend', 'exec_depend', 'run_depend',
         'test_depend')


def read(path: str) -> dict:
    root = ET.parse(path).getroot()
    bt = root.find('export/build_type')
    return {
        'name': root.findtext('name', '?'),
        'format': root.get('format', '1'),
        'buildtool': sorted(e.text.strip() for e in root.findall('buildtool_depend')),
        'build_type': bt.text.strip() if bt is not None and bt.text else None,
        'deps': sorted({e.text.strip() for k in KINDS for e in root.findall(k)}),
    }


def compare(old: dict, new: dict) -> tuple:
    """(linhas do relatório, problemas do pacote novo)."""
    out = [f"{new['name']}: formato {old['format']} -> {new['format']}",
           f"  ferramenta de build: {', '.join(old['buildtool']) or '(nenhuma)'} -> "
           f"{', '.join(new['buildtool']) or '(nenhuma)'}",
           f"  build_type exportado: {old['build_type'] or '(nenhum)'} -> "
           f"{new['build_type'] or '(nenhum)'}"]
    gone = sorted(set(old['deps']) - set(new['deps']))
    came = sorted(set(new['deps']) - set(old['deps']))
    out.append(f"  saíram: {', '.join(gone) or '(nenhuma)'}")
    out.append(f"  entraram: {', '.join(came) or '(nenhuma)'}")
    for d in gone:
        if d in ROS1_ONLY:
            out.append(f'    {d} -> no ROS 2: {ROS1_ONLY[d]}')
    problems = []
    if 'catkin' in new['buildtool']:
        problems.append('o pacote novo ainda usa catkin como ferramenta de build')
    left = [d for d in new['deps'] if d in ROS1_ONLY]
    if left:
        problems.append(f"dependência só de ROS 1 no pacote novo: {', '.join(left)}")
    if not new['build_type']:
        problems.append('sem <export><build_type>: o colcon trata o pacote como ros.catkin')
    elif new['build_type'] == 'catkin':
        problems.append('build_type catkin: o pacote continua sendo de ROS 1')
    out += [f'PROBLEMA: {p}' for p in problems]
    out.append('porte do package.xml: ok' if not problems else 'porte do package.xml: NÃO')
    return out, problems


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    lines, problems = compare(read(argv[0]), read(argv[1]))
    print('\n'.join(lines))
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
