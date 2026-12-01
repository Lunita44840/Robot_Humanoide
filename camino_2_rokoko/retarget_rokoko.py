"""
retarget_rokoko.py  --  Camino B (flujo industrial freemium: Rokoko Video -> FBX -> MOON)

Se ejecuta DENTRO de Blender (Text Editor -> Alt+P), con:
    - avatar_humanoide.blend abierto (Armature "Armature" con huesos upper_arm.L, etc.)
    - el FBX de Rokoko ya importado (File > Import > FBX). Aparece una 2da Armature.

Que hace: para cada frame de la animacion de Rokoko calcula la DIRECCION de cada segmento
(hombro->codo, codo->muneca, cadera->rodilla, rodilla->tobillo) y orienta el hueso
equivalente del robot. Los resultados se hornean (bake) como keyframes de
rotation_quaternion en el robot.

POR QUE ASI (T-pose vs A-pose): Rokoko exporta en T-pose y MOON descansa con los brazos casi
colgando. Copiar rotaciones locales hueso a hueso deja los brazos torcidos porque los ejes
de rest no coinciden. Al copiar DIRECCIONES en espacio mundo, el resultado no depende de la
pose de rest de ninguno de los dos esqueletos (el desfase de rest queda absorbido en
solve_bone, igual que en el Camino A).

Despues de correrlo: ejecuta extract_telemetry_ros.py para generar joint_telemetry_ros.csv.
"""
import bpy
from mathutils import Matrix, Vector

# --------------------------------------------------------------------------
# CONFIGURACION  (editar)
# --------------------------------------------------------------------------
TARGET_NAME = "Armature"        # robot MOON
SOURCE_NAME = None              # None = autodetecta la otra Armature (la importada del FBX)

# (hueso del robot, hueso fuente inicio, hueso fuente fin)  -> direccion inicio->fin.
# El padre va ANTES que el hijo. Nombres fuente: se comparan sin prefijo "mixamorig:" ni
# "namespace:" y sin distinguir mayusculas. Si tu FBX usa otros nombres, imprime la lista
# (se muestra al correr) y ajusta aqui.
MAPPING = [
    ("upper_arm.L", "LeftArm",     "LeftForeArm"),
    ("forearm.L",   "LeftForeArm", "LeftHand"),
    ("upper_arm.R", "RightArm",    "RightForeArm"),
    ("forearm.R",   "RightForeArm", "RightHand"),
    ("thigh.L",     "LeftThigh",   "LeftShin"),     # Rokoko: Thigh/Shin (Mixamo: UpLeg/Leg)
    ("shin.L",      "LeftShin",    "LeftFoot"),
    ("thigh.R",     "RightThigh",  "RightShin"),
    ("shin.R",      "RightShin",   "RightFoot"),
]
# Alias de nombres por si el FBX usa otra convencion (se prueba cada uno)
ALIASES = {
    "leftarm": ["leftshoulder_arm", "leftupperarm", "upperarm_l", "arm_l", "l_upperarm"],
    "leftforearm": ["leftlowerarm", "lowerarm_l", "forearm_l", "l_forearm"],
    "lefthand": ["hand_l", "l_hand"],
    "rightarm": ["rightupperarm", "upperarm_r", "arm_r", "r_upperarm"],
    "rightforearm": ["rightlowerarm", "lowerarm_r", "forearm_r", "r_forearm"],
    "righthand": ["hand_r", "r_hand"],
    "leftthigh": ["leftupleg", "leftupperleg", "thigh_l", "upleg_l", "l_thigh"],
    "leftshin": ["leftleg", "leftlowerleg", "calf_l", "shin_l", "l_calf"],
    "leftfoot": ["foot_l", "l_foot"],
    "rightthigh": ["rightupleg", "rightupperleg", "thigh_r", "upleg_r", "r_thigh"],
    "rightshin": ["rightleg", "rightlowerleg", "calf_r", "shin_r", "r_calf"],
    "rightfoot": ["foot_r", "r_foot"],
}
KEY_EVERY = 1          # 1 = un keyframe por frame
CLEAR_OLD = True       # borra la accion anterior del robot antes de hornear


# --------------------------------------------------------------------------
# MATEMATICA  (misma solve_bone que blender_consumer_modal.py)
# --------------------------------------------------------------------------
def _pure_rot(m3):
    return m3.to_quaternion().to_matrix()


def solve_bone(R_rest, R_rest_parent, R_pose_parent, target_dir):
    rest_dir = R_rest @ Vector((0.0, 1.0, 0.0))
    q_align = rest_dir.rotation_difference(target_dir)
    R_target = q_align.to_matrix() @ R_rest
    R_ref = R_pose_parent @ R_rest_parent.inverted() @ R_rest
    basis = R_ref.inverted() @ R_target
    return basis.to_quaternion(), R_target


# --------------------------------------------------------------------------
def _norm(name):
    n = name.split(":")[-1].replace(" ", "").replace("-", "").lower()
    return n


def find_bone(src, wanted):
    """Busca un hueso en la armature fuente por nombre normalizado o alias."""
    cands = {_norm(b.name): b.name for b in src.pose.bones}
    key = _norm(wanted)
    if key in cands:
        return cands[key]
    for alt in ALIASES.get(key, []):
        if alt in cands:
            return cands[alt]
    return None


def find_source(target):
    if SOURCE_NAME:
        return bpy.data.objects[SOURCE_NAME]
    for o in bpy.data.objects:
        if o.type == "ARMATURE" and o is not target:
            return o
    raise RuntimeError("No hay una 2da Armature: importa primero el FBX de Rokoko")


def bone_world_head(src, bone_name):
    return src.matrix_world @ src.pose.bones[bone_name].head


def facing_flip(src):
    """True si hay que girar 180 deg en Z. Robot: mira -Y, izquierda = +X."""
    # se usan los muslos (no cambian de lado al mover los brazos); si no hay, los brazos
    l = find_bone(src, "LeftThigh") or find_bone(src, "LeftArm")
    r = find_bone(src, "RightThigh") or find_bone(src, "RightArm")
    if not l or not r:
        return False
    return bone_world_head(src, l).x < bone_world_head(src, r).x


def main():
    tgt = bpy.data.objects.get(TARGET_NAME)
    if tgt is None or tgt.type != "ARMATURE":
        raise RuntimeError(f"No se encontro la Armature '{TARGET_NAME}'")
    src = find_source(tgt)
    scene = bpy.context.scene

    print(f"[retarget] fuente: {src.name}  ({len(src.pose.bones)} huesos)")
    print("[retarget] huesos fuente:", ", ".join(b.name for b in src.pose.bones))

    # resolver nombres
    chain = []
    for tb, s0, s1 in MAPPING:
        n0, n1 = find_bone(src, s0), find_bone(src, s1)
        if tgt.pose.bones.get(tb) is None or n0 is None or n1 is None:
            print(f"[retarget] OMITIDO {tb}: fuente {s0}->{s1} = {n0}->{n1}")
            continue
        chain.append((tb, n0, n1))
    if not chain:
        raise RuntimeError("Ningun hueso mapeado: revisa MAPPING con la lista impresa arriba")

    # rango de frames de la animacion fuente
    act = src.animation_data.action if src.animation_data else None
    if act is not None:
        f0, f1 = int(act.frame_range[0]), int(act.frame_range[1])
        scene.frame_start, scene.frame_end = f0, f1
    else:
        f0, f1 = scene.frame_start, scene.frame_end

    # orientacion: si el personaje fuente no mira -Y, giramos las direcciones
    flip = facing_flip(src)
    Rz = Matrix.Rotation(3.141592653589793, 3, "Z") if flip else Matrix.Identity(3)
    print(f"[retarget] giro de 180 deg en Z para alinear orientacion: {flip}")

    if CLEAR_OLD and tgt.animation_data and tgt.animation_data.action:
        bpy.data.actions.remove(tgt.animation_data.action)
    tgt.animation_data_create()
    tgt.animation_data.action = bpy.data.actions.new("MOON_retarget_rokoko")
    for tb, _, _ in chain:
        tgt.pose.bones[tb].rotation_mode = "QUATERNION"

    w2a = tgt.matrix_world.to_3x3().inverted()
    n_keys = 0
    for f in range(f0, f1 + 1, KEY_EVERY):
        scene.frame_set(f)
        bpy.context.view_layer.update()
        held = {}
        # direcciones fuente en mundo (la fuente ya esta evaluada en este frame)
        for tb, n0, n1 in chain:
            d = bone_world_head(src, n1) - bone_world_head(src, n0)
            if d.length < 1e-6:
                continue
            target = (w2a @ (Rz @ d.normalized())).normalized()
            pb = tgt.pose.bones[tb]
            R_rest = _pure_rot(pb.bone.matrix_local.to_3x3())
            if pb.parent is None:
                R_rest_p = Matrix.Identity(3)
                R_pose_p = Matrix.Identity(3)
            else:
                R_rest_p = _pure_rot(pb.parent.bone.matrix_local.to_3x3())
                R_pose_p = held.get(pb.parent.name)
                if R_pose_p is None:
                    R_pose_p = _pure_rot(pb.parent.matrix.to_3x3())
            q, R_pose = solve_bone(R_rest, R_rest_p, R_pose_p, target)
            pb.rotation_quaternion = q
            held[tb] = R_pose
            pb.keyframe_insert("rotation_quaternion", frame=f)
            n_keys += 1

    scene.frame_set(f0)
    print(f"[retarget] listo: {f1 - f0 + 1} frames, {n_keys} keyframes de rotacion "
          f"en {len(chain)} huesos")
    print("[retarget] siguiente paso: correr extract_telemetry_ros.py")


if __name__ == "__main__":
    main()
