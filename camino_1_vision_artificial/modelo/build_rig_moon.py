"""
build_rig_moon.py  --  Construye el rig (Armature) del robot MOON a partir de tus piezas rigidas.

PROBLEMA QUE RESUELVE
    etapa3_MOON.blend tiene ~85 piezas sueltas (sin Armature, sin padres, sin vertex groups) y
    las piezas ".L" generan el lado derecho con un modificador Mirror respecto de Centro_Simetria.
    Con ese Mirror el brazo derecho NO se puede mover solo: seria siempre el reflejo del izquierdo.

QUE HACE (en orden)
    1. Para cada pieza con Mirror: aplica el Mirror y la separa en dos objetos reales,
       NOMBRE.L (lado +X) y NOMBRE.R (lado -X). Conserva Bevel/Subsurf/Solidify y materiales.
    2. Crea la Armature "Armature" con la jerarquia:
         root > pelvis > spine > chest > neck > head
                chest  > upper_arm.L/R > forearm.L/R > hand.L/R
                pelvis > thigh.L/R > shin.L/R > foot.L/R
       Las posiciones de las articulaciones se toman de TUS esferas articulares
       (Hombro, Codo, Muneca, Cadera, Rodilla, Tobillo), asi que el rig calza con el modelo.
    3. Skinning por PESOS (SKINNING = "WEIGHTS", lo que pide la rubrica):
         - cada pieza rigida recibe un vertex group con el nombre de su hueso, peso 1.0, y un
           modificador Armature (primero en la pila, antes de Bevel/Subsurf);
         - las esferas articulares (Hombro, Codo, Muneca, Cadera, Rodilla, Tobillo) van al hueso
           proximal con peso 1.0: una esfera que gira sobre su propio centro se ve igual con
           cualquier rotacion, y mezclar pesos entre dos huesos la aplastaria (se midio: aristas
           comprimidas hasta x0.16 con 90 grados de flexion de codo).
       Los pesos de cada vertice suman 1.0 y no hay grupos con influencia nula.
       Los objetos que no son malla (textos del gafete) se emparentan al hueso (Bone parent).
       Con SKINNING = "BONE_PARENT" se vuelve al emparentado rigido sin pesos.

COMO USAR
    En Blender: abre etapa3_MOON.blend -> pestana Scripting -> Open -> este archivo -> Alt+P.
    Por consola: blender -b etapa3_MOON.blend -P build_rig_moon.py -- --save avatar_humanoide.blend
    Despues guarda con otro nombre: avatar_humanoide.blend

    Los nombres de hueso (upper_arm.L, forearm.L, thigh.L, shin.L ...) ya coinciden con
    BONE_CHAIN de blender_consumer_modal.py y con BONES de extract_telemetry_ros.py.

CONVENCIONES: robot de frente hacia -Y, lado izquierdo (.L) en +X, Z arriba (como tu modelo).
"""
import re
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

ARMATURE_NAME = "Armature"
RIG_COLLECTION = "Rig"
SKINNING = "WEIGHTS"          # "WEIGHTS" (pesos + Armature modifier) | "BONE_PARENT" (rigido)

# --- Piezas -> hueso. {S} se reemplaza por L o R segun el lado de la pieza -------------------
BASE_TO_BONE = [
    # (regex del nombre sin sufijo de lado, hueso)
    (r"^Pelvis$", "pelvis"),
    (r"^Cadera$", "pelvis"),
    (r"^Abdomen$", "spine"),
    (r"^(Torso|Collar|Gafete|Gafete_Texto|Logo_Texto)$", "chest"),
    (r"^Hombro$", "chest"),                      # esfera del hombro (simetrica): se queda en el torso
    (r"^Cuello(_Anillo\d)?$", "neck"),
    (r"^(Cabeza|Cabello_Base|Visor|Ojo|Oreja|Anillo_Oreja|Mechon\d+)$", "head"),
    (r"^(Hombrera|Brazo|Codo)$", "upper_arm.{S}"),
    (r"^(Antebrazo|Muneca)$", "forearm.{S}"),
    (r"^(Palma|Dorso|Nudillo\d|Dedo\d[ab]|Pulgar_[ab])$", "hand.{S}"),
    (r"^(Muslo|Rodilla)$", "thigh.{S}"),
    (r"^(Pantorrilla|Rodillera|Tobillo)$", "shin.{S}"),
    (r"^(Zapato|Suela)$", "foot.{S}"),
    # Escaner de muneca: esta en el lado -X (derecho) del robot
    (r"^Escaner(_Correa\d|_Laser|_Pantalla)?$", "forearm.R"),
]
# Colecciones cuyas piezas son parte del robot
ROBOT_COLLECTIONS = ("MOON", "MOON_Detalles", "MOON_Mandil")


def log(*a):
    print("[rig]", *a)


# ============================================================================================
# 1. SEPARAR PIEZAS CON MIRROR EN .L / .R
# ============================================================================================
def _islands(bm):
    """Devuelve lista de listas de vertices conectados."""
    seen, out = set(), []
    for v in bm.verts:
        if v.index in seen:
            continue
        stack, comp = [v], []
        seen.add(v.index)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for e in cur.link_edges:
                o = e.other_vert(cur)
                if o.index not in seen:
                    seen.add(o.index)
                    stack.append(o)
        out.append(comp)
    return out


def split_mirrored(obj):
    """Aplica el Mirror de obj y lo divide en obj (.L, +X) y un objeto nuevo .R (-X)."""
    mod = next(m for m in obj.modifiers if m.type == "MIRROR")
    idx = list(obj.modifiers).index(mod)
    if idx != 0:                                   # Mirror primero (para poder aplicarlo)
        obj.modifiers.move(idx, 0)
    if obj.data.users > 1:
        obj.data = obj.data.copy()
    with bpy.context.temp_override(object=obj, active_object=obj,
                                   selected_objects=[obj], selected_editable_objects=[obj]):
        bpy.ops.object.modifier_apply(modifier=mod.name)

    mw = obj.matrix_world
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.verts.ensure_lookup_table()
    side_of = {}
    for comp in _islands(bm):
        x = sum((mw @ v.co).x for v in comp) / len(comp)
        for v in comp:
            side_of[v.index] = x >= 0.0
    sides = set(side_of.values())
    if sides != {True, False}:
        log(f"AVISO: {obj.name} no quedo con una isla en cada lado; no se separa")
        bm.free()
        return None

    def keep_side(positive):
        b = bm.copy()
        b.verts.ensure_lookup_table()
        kill = [b.verts[i] for i, s in side_of.items() if s != positive]
        bmesh.ops.delete(b, geom=kill, context="VERTS")
        return b

    r_name = re.sub(r"\.L$", ".R", obj.name)
    r_obj = obj.copy()
    r_obj.name = r_name
    r_obj.data = obj.data.copy()
    r_obj.data.name = re.sub(r"\.L$", ".R", obj.data.name) if obj.data.name.endswith(".L") else r_name
    for c in obj.users_collection:
        c.objects.link(r_obj)

    b_l, b_r = keep_side(True), keep_side(False)
    b_l.to_mesh(obj.data)
    b_r.to_mesh(r_obj.data)
    for b in (b_l, b_r, bm):
        b.free()
    obj.data.update()
    r_obj.data.update()

    # El .R nace con el origen del .L (+X). Se mueve el origen al lado -X sin mover la malla,
    # para que al seleccionarlo en Blender el pivote quede sobre la propia pieza.
    m_old = r_obj.matrix_world.copy()
    m_new = m_old.copy()
    t = m_old.translation
    m_new.translation = Vector((-t.x, t.y, t.z))
    r_obj.data.transform(m_new.inverted() @ m_old)   # compensa la malla (el padre aun no existe)
    r_obj.matrix_world = m_new
    r_obj.data.update()
    return r_obj


def split_all():
    targets = [o for o in bpy.data.objects
               if o.type == "MESH" and any(m.type == "MIRROR" for m in o.modifiers)]
    n = 0
    for o in targets:
        if split_mirrored(o) is not None:
            n += 1
    log(f"{n} piezas separadas en .L/.R (de {len(targets)} con Mirror)")


# ============================================================================================
# 2. ARMATURE
# ============================================================================================
def loc(name):
    return bpy.data.objects[name].matrix_world.translation.copy()


def eval_world_points(names):
    dg = bpy.context.evaluated_depsgraph_get()
    pts = []
    for n in names:
        o = bpy.data.objects.get(n)
        if o is None or o.type != "MESH":
            continue
        e = o.evaluated_get(dg)
        me = e.to_mesh()
        pts += [e.matrix_world @ v.co for v in me.vertices]
        e.to_mesh_clear()
    return pts


def joint_table():
    """Posiciones (lado izquierdo, +X) desde las esferas articulares del modelo."""
    sh, el, wr = loc("Hombro.L"), loc("Codo.L"), loc("Muneca.L")
    hip, kn, an = loc("Cadera.L"), loc("Rodilla.L"), loc("Tobillo.L")
    hand_pts = eval_world_points(
        [n for n in (f"{p}.L" for p in
                     ("Palma", "Dorso", "Dedo1b", "Dedo2b", "Dedo3b", "Dedo4b", "Pulgar_b"))])
    hand_low = min((p.z for p in hand_pts if p.x > 0), default=wr.z - 0.2)
    foot_pts = [p for p in eval_world_points(["Zapato.L"]) if p.x > 0]
    toe_y = min((p.y for p in foot_pts), default=-0.18)
    head_top = max((p.z for p in eval_world_points(["Cabeza"])), default=1.92)
    neck_pts = eval_world_points(["Cuello"])
    neck_lo = min((p.z for p in neck_pts), default=1.6)
    neck_hi = max((p.z for p in neck_pts), default=1.71)
    return dict(sh=sh, el=el, wr=wr, hip=hip, kn=kn, an=an,
                hand_tip=Vector((wr.x + 0.005, 0.0, hand_low)),
                toe=Vector((an.x, toe_y + 0.03, 0.045)),
                neck_lo=neck_lo, neck_hi=neck_hi, head_top=head_top)


def build_armature():
    if ARMATURE_NAME in bpy.data.objects:
        raise RuntimeError(f"Ya existe '{ARMATURE_NAME}'. Abre una copia limpia de etapa3_MOON.blend.")
    j = joint_table()
    mirror = lambda v: Vector((-v.x, v.y, v.z))

    arm_data = bpy.data.armatures.new(ARMATURE_NAME)
    arm = bpy.data.objects.new(ARMATURE_NAME, arm_data)
    col = bpy.data.collections.get(RIG_COLLECTION) or bpy.data.collections.new(RIG_COLLECTION)
    if col.name not in bpy.context.scene.collection.children:
        bpy.context.scene.collection.children.link(col)
    col.objects.link(arm)
    arm.show_in_front = True
    arm_data.display_type = "OCTAHEDRAL"

    bpy.context.view_layer.objects.active = arm
    arm.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm_data.edit_bones

    def bone(name, head, tail, parent=None):
        b = eb.new(name)
        b.head, b.tail = Vector(head), Vector(tail)
        b.roll = 0.0
        if parent:
            b.parent = eb[parent]
        return b

    z_hip = j["hip"].z
    chest_lo, chest_hi = 1.30, j["neck_lo"]
    bone("root", (0, 0, 0), (0, 0, 0.12))
    bone("pelvis", (0, 0, z_hip), (0, 0, 1.05), "root")
    bone("spine", (0, 0, 1.05), (0, 0, chest_lo), "pelvis")
    bone("chest", (0, 0, chest_lo), (0, 0, chest_hi), "spine")
    bone("neck", (0, 0, chest_hi), (0, 0, j["neck_hi"]), "chest")
    bone("head", (0, 0, j["neck_hi"]), (0, 0, j["head_top"]), "neck")
    for s, f in (("L", lambda v: v), ("R", mirror)):
        bone(f"upper_arm.{s}", f(j["sh"]), f(j["el"]), "chest")
        bone(f"forearm.{s}", f(j["el"]), f(j["wr"]), f"upper_arm.{s}")
        bone(f"hand.{s}", f(j["wr"]), f(j["hand_tip"]), f"forearm.{s}")
        bone(f"thigh.{s}", f(j["hip"]), f(j["kn"]), "pelvis")
        bone(f"shin.{s}", f(j["kn"]), f(j["an"]), f"thigh.{s}")
        bone(f"foot.{s}", f(j["an"]), f(j["toe"]), f"shin.{s}")
    bpy.ops.object.mode_set(mode="OBJECT")
    for pb in arm.pose.bones:
        pb.rotation_mode = "QUATERNION"
    log(f"Armature creada con {len(arm_data.bones)} huesos")
    return arm


# ============================================================================================
# 3. EMPARENTAR PIEZAS A HUESOS
# ============================================================================================
def bone_for(name):
    m = re.match(r"^(.*?)(?:\.([LR]))?$", name)
    base, side = m.group(1), m.group(2)
    for pattern, tmpl in BASE_TO_BONE:
        if re.match(pattern, base):
            if "{S}" in tmpl:
                if side is None:
                    return None
                return tmpl.replace("{S}", side)
            return tmpl
    return None


def parent_to_bone(obj, arm, bone_name):
    b = arm.data.bones[bone_name]
    world = obj.matrix_world.copy()
    obj.parent = arm
    obj.parent_type = "BONE"
    obj.parent_bone = bone_name
    # Con Bone parent la referencia es la COLA del hueso: se compensa para no mover la pieza.
    obj.matrix_parent_inverse = (arm.matrix_world @ b.matrix_local
                                 @ Matrix.Translation((0.0, b.length, 0.0))).inverted()
    obj.matrix_world = world


def skin_to_bones(obj, arm, bone_name):
    """Pesos reales: todos los vertices de la pieza con peso 1.0 en el vertex group de su hueso,
    mas un modificador Armature (primero en la pila) y la pieza hija de la Armature."""
    mw = obj.matrix_world.copy()
    for g in list(obj.vertex_groups):
        obj.vertex_groups.remove(g)
    vg = obj.vertex_groups.new(name=bone_name)
    vg.add(list(range(len(obj.data.vertices))), 1.0, "REPLACE")
    mod = obj.modifiers.new("Armature", "ARMATURE")
    mod.object = arm
    mod.use_vertex_groups = True
    mod.use_bone_envelopes = False
    obj.modifiers.move(list(obj.modifiers).index(mod), 0)          # deformar ANTES de Bevel/Subsurf
    obj.parent = arm
    obj.parent_type = "OBJECT"
    obj.matrix_parent_inverse = arm.matrix_world.inverted()
    obj.matrix_world = mw


def parent_all(arm):
    parts = set()
    for cname in ROBOT_COLLECTIONS:
        c = bpy.data.collections.get(cname)
        if c:
            parts.update(o for o in c.objects)
    done, missing = 0, []
    for o in sorted(parts, key=lambda x: x.name):
        bname = bone_for(o.name)
        if bname is None or bname not in arm.data.bones:
            missing.append(o.name)
            continue
        if SKINNING == "WEIGHTS" and o.type == "MESH":
            skin_to_bones(o, arm, bname)
        else:                                    # textos/curvas o modo rigido
            parent_to_bone(o, arm, bname)
        done += 1
    log(f"{done} piezas enlazadas al rig (modo {SKINNING})")
    if missing:
        log("SIN HUESO (revisar):", missing)
    return done, missing


def main(save_path=None):
    # el .R nace en la(s) misma(s) coleccion(es) que su .L, asi que entra en ROBOT_COLLECTIONS
    split_all()
    arm = build_armature()
    parent_all(arm)
    if save_path:
        bpy.ops.wm.save_as_mainfile(filepath=save_path)
        log("guardado:", save_path)
    return arm


if __name__ == "__main__":
    out = None
    if "--" in sys.argv and "--save" in sys.argv:
        out = sys.argv[sys.argv.index("--save") + 1]
    main(out)
