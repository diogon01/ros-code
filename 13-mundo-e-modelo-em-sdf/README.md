# 13 — Mundo e modelo: SDF que carrega, renderiza e cabe na VRAM (cap. 13)

Recorte do mundo do porte `ros2-lyrical` (`software/ros_ws/src/tcc_gazebo/worlds/benkos_rig.sdf`) e da técnica de template do `templates/exp7_uav.sdf.in` + `launch/exp7_stack.launch.py`. UAVs estáticos com câmera, sem autopiloto (o ArduPilot entra no cap. 18).

## Créditos do modelo

`models/oil_rig_benkos/`: "Oil Rig - Low Poly", por Benkos (Sketchfab), licença CC-BY-4.0 — https://sketchfab.com/3d-models/oil-rig-low-poly-9bbb61d0e1434d9f8dba7a0ecf28a2fe. Adaptação do TCC: glTF → OBJ, Z para cima, escala real (~209 m), `Kd 1.0` nos materiais com textura (commit `6c7948b` do porte). Duas malhas: `oil_rig_benkos.obj` (58 340 faces) e `oil_rig_benkos_light.obj` (18 000). `oil_rig_benkos_light/` só aponta para a malha leve.

## O que demonstra

- `worlds/inspecao.sdf.in` + `worlds/uav.sdf.in`: templates; `c13_world/world.py` troca os marcadores (`RIG`, `UAVS`; `UAV`, `POSE`, `CAM_W`, `CAM_H`). Os marcadores ficam fora de comentários.
- `launch/inspecao.launch.py` (`rig:=light|full`, `cam:=LxA`, `uavs:=1..4`, `headless:=true`, `nvidia:=true`): acrescenta `models/` ao `GZ_SIM_RESOURCE_PATH`, força a NVIDIA num notebook híbrido (mesmas variáveis do porte) e sobe `gz sim -s -r [--headless-rendering]`.
- `ros2 run c13_world make_world [rig] [cam] [uavs]`: imprime o SDF gerado.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c13_world && source install/setup.bash
ros2 launch c13_world inspecao.launch.py rig:=light cam:=1280x853   # terminal 1
gz topic -l | grep camera                                           # terminal 2
timeout 15 gz topic -f -t /uav1/camera/image_raw
nvidia-smi | grep gz-sim-main
colcon test --packages-select c13_world
colcon test-result --test-result-base build/c13_world
```

## O que observar (execução de 2026-12-09, RTX 3050 6 GB, sem GUI)

- Pronto (stats + tópico da câmera) em 6,3–6,7 s; RTF 0,99–1,0; câmera a 2,0 Hz em todos os casos.
- VRAM do `gz-sim-main`: leve/1280×853 295 MiB; completa/1280×853 304; leve/5472×3648 1813; completa/5472×3648 1822; ×2 UAVs 2387; ×4 UAVs 3515.
- Texturas a 4096×4096 (cópia de experimento, fora do pacote): 280 → 727 MiB.
- Sem `Kd` nos `.mtl`: módulo da plataforma preto; pixels quase pretos 0,3 % → 0,8 % numa vista de longe.
- Sem `GZ_SIM_RESOURCE_PATH`: `Unable to find uri[model://oil_rig_benkos_light]`, saída imediata com **código 0**.
- Testes: `5 tests, 0 errors, 0 failures, 0 skipped` (o da câmera pula sem `nvidia-smi`).
