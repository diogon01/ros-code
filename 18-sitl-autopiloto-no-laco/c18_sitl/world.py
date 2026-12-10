"""O mundo do cap. 13 com um ArduCopter de verdade (cap. 18).

Duas mudanças sobre o mundo do cap. 13: o sistema de IMU do Gazebo (o plugin
do ArduPilot lê o acelerômetro e o giroscópio do modelo) e um UAV do
`ardupilot_gazebo` com o plugin FDM, no chão, a 20 m da face oeste.
"""
from c13_world.world import build_world

IMU_SYSTEM = ('    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>\n')
# Mesmo ponto em x do uav1 dos caps. 13-17, mas no chão (z do modelo do upstream).
UAV_POSE = '-68 0 0.195 0 0 0'
UAV_BLOCK = '''    <include>
      <uri>model://@MODEL@</uri>
      <name>@NAME@</name>
      <pose>@POSE@</pose>
    </include>
'''


def build_sitl_world(worlds_dir: str, rig: str = 'light', name: str = 'uav1',
                     pose: str = UAV_POSE, model: str = 'iris_with_gimbal') -> str:
    """`model`: nome do modelo no GZ_SIM_RESOURCE_PATH (o cap. 20 passa o seu)."""
    world = build_world(worlds_dir, rig, '1280x853', 0)
    anchor = '    <scene>'
    if anchor not in world or '</world>' not in world:
        raise ValueError('mundo do cap. 13 sem os pontos de inserção esperados')
    world = world.replace(anchor, IMU_SYSTEM + '\n' + anchor, 1)
    uav = UAV_BLOCK.replace('@NAME@', name).replace('@POSE@', pose).replace('@MODEL@', model)
    return world.replace('  </world>', uav + '  </world>', 1)
