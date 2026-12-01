# Captura de movimiento corporal con visión artificial, retargeting a Blender y ROS 2 — robot MOON

Práctica de Robótica (EMI). Robot humanoide **MOON** (modelado en Blender) animado por dos caminos:

| Camino | Flujo | Carpeta |
|---|---|---|
| 1 | Webcam → MediaPipe Pose → One Euro → UDP/JSON → Operator Modal en Blender (tiempo real) | `camino_1_vision_artificial/` |
| 2 | Video → Rokoko Vision → FBX → retargeting en Blender → telemetría CSV para ROS 2 (por lotes) | `camino_2_rokoko/` |

## Instalación y ejecución
```bash
pip install -r camino_1_vision_artificial/requirements.txt     # opencv-python, mediapipe, numpy (Python 3.10–3.12)
```
**Camino 1 (en vivo)**
1. Blender: abrir `avatar_humanoide.blend` → Text Editor → `camino_1_vision_artificial/blender_consumer_modal.py` → Alt+P.
2. Terminal: `python camino_1_vision_artificial/mocap_producer.py`
3. Teclas: `c` calibrar cabeza, `s` guardar JointState, `r` reiniciar, `q` salir.

**Camino 2 (Rokoko)**
1. Blender: abrir `camino_2_rokoko/retargeting_humanoide.blend` y pulsar Espacio (la animación ya está horneada).
2. Para regenerarla: abrir `avatar_humanoide.blend`, importar `animacion_capturada.fbx`, ejecutar `retarget_rokoko.py` y luego `extract_telemetry_ros.py` (Alt+P). Salida: `joint_telemetry_ros.csv`.

## Estructura
```
README.md
avatar_humanoide.blend          MOON con Armature de 18 huesos y pesos limpios
foto_personal_referencia.png    foto de referencia
presentacion_defensa.pptx       7 diapositivas (1 por minuto)
video_demostrativo_mocap.mp4    demostración en vivo
camino_1_vision_artificial/     spec.md, mocap_producer.py, blender_consumer_modal.py,
                                teleop_joint_state_payload.json, prompt_history_ai.md,
                                requirements.txt, pose_landmarker_full.task
camino_2_rokoko/                informe_comparativo_industrial.pdf, animacion_capturada.fbx,
                                retargeting_humanoide.blend, retarget_rokoko.py,
                                extract_telemetry_ros.py, joint_telemetry_ros.csv
```

## Integrantes
- Luna Arebalo Carlos David (C10202-4)
- Carlos Ronald Villca Calcina
