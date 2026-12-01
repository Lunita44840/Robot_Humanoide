"""
extract_telemetry_ros.py  --  Camino B (flujo industrial freemium)

Se ejecuta DENTRO de Blender (Text Editor -> Run Script). Recorre la animacion ya
retargeteada en la Armature del robot y guarda, frame a frame, los angulos articulares
de hombros y codos en CSV y JSON, listos para alimentar un joint_trajectory_controller
de ROS 2.

Salidas (junto al .blend; si no esta guardado, en la carpeta home):
    joint_telemetry_ros.csv
    joint_trajectory_ros.json   (trayectoria con la forma de trajectory_msgs/JointTrajectory)

Convenciones (identicas a spec.md):
    - Se mide la direccion de cada hueso en el espacio MUNDO de Blender y se convierte
      a ROS REP 103: (x, y, z)_blender -> (-y, x, z)
    - Brazo colgando = pitch 0, roll 0.  pitch + = hacia adelante, roll + = abduccion.
      Descomposicion d = Rx(roll).Ry(pitch).(0,0,-1): singularidad solo con el brazo al frente.
    - codo = angulo entre hombro->codo y codo->muneca (0 = recto, pi = plegado).
El robot debe mirar hacia -Y (convencion estandar de Blender).
"""
import csv
import json
import math
import os

import bpy
from mathutils import Vector

# --------------------------------------------------------------------------
# CONFIGURACION  (editar)
# --------------------------------------------------------------------------
ARMATURE_NAME = "Armature"
BONES = {  # nombres reales de los huesos del robot
    "left":  {"upper": "upper_arm.L", "fore": "forearm.L"},
    "right": {"upper": "upper_arm.R", "fore": "forearm.R"},
}
JOINT_NAMES = [
    "left_shoulder_pitch", "left_shoulder_roll", "left_elbow_flex",
    "right_shoulder_pitch", "right_shoulder_roll", "right_elbow_flex",
]
# Limites mecanicos (rad): AJUSTAR a los del URDF
LIMITS = {
    "shoulder_pitch": (-1.57, 1.57),
    "shoulder_roll": (-0.35, 3.14),
    "elbow_flex": (0.0, 2.60),
}
SINGULAR_BAND = 0.30         # si cos(pitch) < esto (pitch > ~72 deg, brazo casi al frente) el roll es
                             # indefinido/ruidoso: se mantiene el roll anterior (ver shoulder_pitch_roll)
USE_DEGREES_IN_CSV = False   # True: tambien se agregan columnas en grados
SKIP_FIRST_FRAMES = 1        # Rokoko inserta un frame 1 de T-pose de referencia (roll=90.000, codo=0.000);
                             # no es movimiento real. 0 = exportar todos los frames.


# --------------------------------------------------------------------------
def blender_to_ros(v):
    return Vector((-v.y, v.x, v.z))


def bone_dir_world(obj, pose_bone):
    """Direccion unitaria (mundo) de un hueso en la pose actual, cabeza -> cola."""
    d = obj.matrix_world.to_3x3() @ (pose_bone.tail - pose_bone.head)
    return d.normalized()


def shoulder_pitch_roll(d_ros, side, prev_roll=0.0):
    """
    Descompone la direccion unitaria hombro->codo (marco ROS) en pitch y roll con el modelo
        d = Rx(roll) . Ry(pitch) . (0, 0, -1)        (reposo: brazo colgando)
              =>  d = ( sin p,  cos p * sin r,  -cos p * cos r )   [brazo izquierdo]
    de donde:   pitch = asin(dx)            en [-90, 90] deg  (sin saltos de +-180)
                roll  = atan2(lateral, -dz) en (-180, 180]    (pasa de 90 a 180 al subir el brazo)
    La singularidad (gimbal lock) queda en pitch = +-90 deg (brazo recto al frente/atras), donde
    el roll es indefinido: ahi se mantiene el roll previo. El levantamiento lateral del brazo
    (T-pose, brazos arriba) ya NO pasa por una singularidad.
    pitch + = hacia adelante, roll + = abduccion lateral.
    """
    lateral = d_ros.y if side == "left" else -d_ros.y
    pitch = math.asin(max(-1.0, min(1.0, d_ros.x)))
    if math.hypot(lateral, d_ros.z) > SINGULAR_BAND:         # cos(pitch) > banda
        roll = math.atan2(lateral, -d_ros.z)
        roll += 2.0 * math.pi * round((prev_roll + 0.5 - roll) / (2.0 * math.pi))   # +0.5: desempata hacia +180 (continuidad)
    else:
        roll = prev_roll
    return pitch, roll


def clamp(v, kind):
    lo, hi = LIMITS[kind]
    return max(lo, min(hi, v)), (v < lo or v > hi)


def frame_angles(obj, prev_roll):
    """Devuelve ([6 posiciones en rad], n_limites_excedidos); prev_roll = {lado: roll sin recortar}."""
    out, violations = [], 0
    for side in ("left", "right"):
        up = obj.pose.bones[BONES[side]["upper"]]
        fo = obj.pose.bones[BONES[side]["fore"]]
        d_up, d_fo = bone_dir_world(obj, up), bone_dir_world(obj, fo)
        pitch, roll = shoulder_pitch_roll(blender_to_ros(d_up), side, prev_roll[side])
        prev_roll[side] = roll                         # estado sin recortar (para el unwrap)
        elbow = math.acos(max(-1.0, min(1.0, d_up.dot(d_fo))))
        for val, kind in ((pitch, "shoulder_pitch"), (roll, "shoulder_roll"), (elbow, "elbow_flex")):
            v, bad = clamp(val, kind)
            out.append(v)
            violations += bad
    return out, violations


def main():
    obj = bpy.data.objects.get(ARMATURE_NAME)
    if obj is None or obj.type != "ARMATURE":
        raise RuntimeError(f"No se encontro la Armature '{ARMATURE_NAME}'")
    scene = bpy.context.scene
    fps = scene.render.fps / scene.render.fps_base
    f0, f1 = scene.frame_start + SKIP_FIRST_FRAMES, scene.frame_end
    original_frame = scene.frame_current

    base_dir = os.path.dirname(bpy.data.filepath) or os.path.expanduser("~")
    csv_path = os.path.join(base_dir, "joint_telemetry_ros.csv")
    json_path = os.path.join(base_dir, "joint_trajectory_ros.json")

    header = ["frame", "time_s"] + JOINT_NAMES
    if USE_DEGREES_IN_CSV:
        header += [n + "_deg" for n in JOINT_NAMES]

    points, total_violations = [], 0
    prev_roll = {"left": 0.0, "right": 0.0}
    with open(csv_path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        for f in range(f0, f1 + 1):
            scene.frame_set(f)                     # evalua la animacion en el frame f
            pos, bad = frame_angles(obj, prev_roll)
            total_violations += bad
            t = (f - f0) / fps
            row = [f, round(t, 5)] + [round(p, 6) for p in pos]
            if USE_DEGREES_IN_CSV:
                row += [round(math.degrees(p), 3) for p in pos]
            w.writerow(row)
            points.append({
                "positions": [round(p, 6) for p in pos],
                "time_from_start": {"sec": int(t), "nanosec": int((t % 1) * 1e9)},
            })
    scene.frame_set(original_frame)

    with open(json_path, "w", encoding="utf-8") as fh:
        json.dump({"joint_names": JOINT_NAMES, "points": points}, fh, indent=1)

    print(f"[extract] {f1 - f0 + 1} frames @ {fps:.2f} fps")
    print(f"[extract] CSV : {csv_path}")
    print(f"[extract] JSON: {json_path}")
    print(f"[extract] valores recortados por limites mecanicos: {total_violations}")


if __name__ == "__main__":
    main()
