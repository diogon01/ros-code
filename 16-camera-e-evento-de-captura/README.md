# 16 — Câmera e evento de captura (cap. 16)

Porte do `exp7_capture_node.py` do TCC com captura **confirmada**: serviço `/uavN/capture` (`std_srvs/srv/Trigger`) que só responde `success: true` depois de (1) receber uma imagem com carimbo posterior ao pedido (prazo de 3 s de parede), (2) resolver no tf2 a pose do frame da própria imagem (`uavN/camera_optical`) em `map` no carimbo da imagem, com o `camera_info` do mesmo carimbo e (3) gravar o JPEG e conferir o arquivo. Publica `uav_interfaces/msg/CaptureEvent` em `/uavN/capture_event`. `fresh:=false` reproduz o original (última imagem, de qualquer idade). Uma captura por vez (`captura em andamento`); espera numa `threading.Condition` única; número reservado no início; cada execução grava em `out_dir/<AAAAMMDD-HHMMSS-pid>/`; `waypoint_id: -1`.

## Como rodar

```bash
cd ~/ros_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to c16_capture && source install/setup.bash
ros2 launch c16_capture captura.launch.py                 # terminal 1 (uavs:=2, fresh:=true)
ros2 topic echo --once /uav1/capture_event &              # terminal 2
ros2 service call /uav1/capture std_srvs/srv/Trigger
ls -la "$(ls -td ~/capturas_c16/uav1/*/ | head -1)"
colcon test --packages-select c16_capture
colcon test-result --test-result-base build/c16_capture
```

## O que observar (execução de 2026-12-09, RTX 3050 6 GB)

- `success=True`, `imagem +0.109 s em relação ao pedido, câmera em map (-67.70, 0.00, 59.90), 48099 bytes`; JPEG 1280×853.
- Evento: `frame_id: map`, `fx 853.335`, `fy 853.335`, `cx 640`, `cy 426.5`, `PINHOLE`, `battery_pct: .nan`.
- Imagem da ponte: `encoding=rgb8 1280x853 step=3840`, `frame_id='uav1/base_link/camera'` (não é um frame da árvore).
- `uav2` a 2 m/s (duas execuções): `fresh:=true` → imagem +0,16…+0,48 s depois do pedido; `fresh:=false` → −0,03…−0,50 s, e a odometria no gatilho difere da posição da foto em até 0,77 m.
- Sem câmera (`uav:=uav9`): `success=False`, `nenhuma imagem em 3.0 s`. Diretório da execução sem escrita com o nó no ar: `cv2.imwrite` devolve `False` (sem exceção) → `success=False`, `não gravou .../uav1_c16_00002.jpg`; sem escrita na partida → `[FATAL] [Errno 13]`, exit 1.
- Ao parar: `parameter_bridge` com `exit code -11` em todas as paradas do sistema dos caps. 15–16 (não isolado; a ponte sozinha parou limpa 16/16); `static_transform_publisher` `-2` com Ctrl+C no grupo.
- Calibração casada por carimbo, frame e tamanho (`imagem sem camera_info do mesmo instante, frame e tamanho`); encerramento e prazo conferidos antes de aceitar o par.
- Testes: `6 tests, 0 errors, 0 failures, 0 skipped` (o do sistema confere que o carimbo do evento é de um quadro publicado).
