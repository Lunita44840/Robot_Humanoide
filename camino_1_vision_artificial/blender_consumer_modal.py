"""
blender_consumer_modal.py  --  PROCESO CONSUMIDOR (Camino A, Spec-Driven Development)

Operator Modal de Blender que recibe los datagramas UDP del productor
(mocap_producer.py) con un socket NO bloqueante y actualiza
pose.bones[nombre].rotation_quaternion en cada tick del temporizador de ventana.
No usa bucles `while True` bloqueantes: la interfaz de Blender sigue respondiendo.

NOVEDADES (v2)
 - Cabeza: aplica "head_quaternion" (orientacion de la cabeza respecto a su postura neutra)
   al hueso HEAD_BONE, limitada a HEAD_MAX_DEG.
 - Pose inicial: si no hay persona (paquetes con tracking=false o ningun paquete) durante
   REST_AFTER_S segundos, todos los huesos controlados vuelven suavemente a la pose de rest.
   En cuanto vuelve a aparecer una persona, el robot la sigue otra vez.

USO
 1. Abre avatar_humanoide.blend (la Armature del robot debe existir).
 2. Ajusta ARMATURE_NAME y BONE_CHAIN (abajo) a los nombres reales de tus huesos.
 3. Pega este script en el Text Editor y pulsa Alt+P (Run Script).
 4. Ejecuta mocap_producer.py en otra terminal.
 5. ESC dentro de Blender detiene el operador (hazlo antes de volver a correr el script).

CONVENCIONES (ver spec.md)
 - Paquete UDP "landmarks": marco MediaPipe world (metros).
 - Aqui se convierten a marco Blender: (x, y, z)_mp -> (x, z, -y).
 - El robot debe mirar hacia -Y (convencion estandar de Blender: de frente en vista Front).
 - Cada hueso se orienta alineando su eje Y local (a lo largo del hueso) con la direccion
   landmark_inicio -> landmark_fin; el resultado se convierte a cuaternion LOCAL del hueso
   teniendo en cuenta la pose de rest y la pose del padre.
"""
import json
import math
import socket
import time

import bpy
from mathutils import Matrix, Quaternion, Vector

# --------------------------------------------------------------------------
# CONFIGURACION  (editar)
# --------------------------------------------------------------------------
UDP_HOST = "127.0.0.1"
UDP_PORT = 5005
ARMATURE_NAME = "Armature"          # si no existe se usa el objeto activo (si es Armature)
TIMER_HZ = 60.0                     # frecuencia de sondeo del socket
VIS_MIN = 0.5                       # visibilidad minima para mover un hueso
STALE_TIMEOUT_MS = 500              # sin paquetes nuevos: se mantiene la ultima pose

HEAD_BONE = "head"                  # hueso de la cabeza ("" = desactivar la cabeza)
HEAD_MAX_DEG = 75.0                 # giro maximo total de la cabeza respecto al neutro

RETURN_TO_REST = True               # volver a la pose inicial cuando no hay persona
REST_AFTER_S = 2.0                  # segundos sin persona antes de empezar a volver
REST_TAU_S = 0.25                   # constante de tiempo del regreso (menor = mas rapido)
REST_DONE_DEG = 0.3                 # por debajo de este error se fija la pose exacta

# (hueso, landmark_inicio, landmark_fin). IMPORTANTE: el padre va ANTES que el hijo.
# Indices MediaPipe: 11/12 hombros, 13/14 codos, 15/16 munecas, 23/24 caderas,
# 25/26 rodillas, 27/28 tobillos.  .L = izquierda del personaje (+X en Blender).
BONE_CHAIN = [
    ("upper_arm.L", 11, 13), ("forearm.L", 13, 15),
    ("upper_arm.R", 12, 14), ("forearm.R", 14, 16),
    ("thigh.L", 23, 25),     ("shin.L", 25, 27),
    ("thigh.R", 24, 26),     ("shin.R", 26, 28),
]


# --------------------------------------------------------------------------
# MATEMATICA (solo mathutils -> se puede probar fuera de la UI)
# --------------------------------------------------------------------------
def mp_to_blender(x, y, z):
    """MediaPipe (x der, y abajo, z fondo) -> Blender (x der, y fondo, z arriba)."""
    return Vector((x, z, -y))


def _pure_rot(m3):
    """Matriz 3x3 -> rotacion pura (elimina escala/cizalla)."""
    return m3.to_quaternion().to_matrix()


def solve_bone_rotation(R_rest, R_rest_parent, R_pose_parent, R_target):
    """
    Dada la orientacion deseada del hueso (R_target, espacio armature), devuelve el
    cuaternion LOCAL (rotation_quaternion) que la produce.

    Blender:  pose = pose_padre @ (rest_padre^-1 @ rest_hueso) @ basis
    => basis = R_ref^-1 @ R_target,   R_ref = pose con basis = identidad.
    """
    R_ref = R_pose_parent @ R_rest_parent.inverted() @ R_rest
    return (R_ref.inverted() @ R_target).to_quaternion()


def solve_bone(R_rest, R_rest_parent, R_pose_parent, target_dir):
    """
    Orienta el eje Y del hueso (a lo largo del hueso) hacia target_dir con la rotacion
    minima desde el rest. Devuelve (cuaternion_local, R_pose_hueso).

    R_rest          rotacion de rest del hueso en espacio armature (bone.matrix_local)
    R_rest_parent   rotacion de rest del padre (identidad si no hay padre)
    R_pose_parent   rotacion de pose actual del padre en espacio armature
    target_dir      direccion deseada del hueso, espacio armature, unitaria
    """
    rest_dir = R_rest @ Vector((0.0, 1.0, 0.0))        # el eje Y local apunta a lo largo del hueso
    q_align = rest_dir.rotation_difference(target_dir)
    R_target = q_align.to_matrix() @ R_rest
    return solve_bone_rotation(R_rest, R_rest_parent, R_pose_parent, R_target), R_target


def _parent_rotations(pb, held_R):
    """(R_rest_padre, R_pose_padre) del hueso pb; identidad si no tiene padre."""
    if pb.parent is None:
        return Matrix.Identity(3), Matrix.Identity(3)
    R_rest_p = _pure_rot(pb.parent.bone.matrix_local.to_3x3())
    R_pose_p = held_R.get(pb.parent.name)
    if R_pose_p is None:                                 # padre no controlado por mocap
        R_pose_p = _pure_rot(pb.parent.matrix.to_3x3())
    return R_rest_p, R_pose_p


def clamp_rotation(q, max_deg):
    """Limita el angulo total de un cuaternion (slerp desde la identidad)."""
    lim = math.radians(max_deg)
    if q.w < 0.0:                                        # camino corto (q y -q son la misma rotacion)
        q = q.copy()
        q.negate()
    if q.angle > lim:
        q = Quaternion().slerp(q, lim / q.angle)
    return q


# --------------------------------------------------------------------------
# APLICACION DEL PAQUETE A LA ARMATURE
# --------------------------------------------------------------------------
def controlled_bones():
    names = [b[0] for b in BONE_CHAIN]
    if HEAD_BONE:
        names.append(HEAD_BONE)
    return names


def apply_head(arm_obj, pkt, held_R):
    """Aplica head_quaternion (mundo, relativo al neutro) al hueso de la cabeza. True si se movio."""
    if not HEAD_BONE:
        return False
    hq = pkt.get("joint_rotations", {}).get("head_quaternion")
    pb = arm_obj.pose.bones.get(HEAD_BONE)
    if hq is None or pb is None:
        return False
    try:
        q = clamp_rotation(Quaternion([float(c) for c in hq]).normalized(), HEAD_MAX_DEG)
    except (ValueError, TypeError):
        return False
    if pb.rotation_mode != "QUATERNION":
        pb.rotation_mode = "QUATERNION"
    W = _pure_rot(arm_obj.matrix_world.to_3x3())          # armature -> mundo
    Q_arm = W.inverted() @ q.to_matrix() @ W              # rotacion en espacio armature
    R_rest = _pure_rot(pb.bone.matrix_local.to_3x3())
    R_rest_p, R_pose_p = _parent_rotations(pb, held_R)
    R_target = Q_arm @ R_rest                             # el rest girado por la rotacion de la cabeza
    pb.rotation_quaternion = solve_bone_rotation(R_rest, R_rest_p, R_pose_p, R_target)
    held_R[HEAD_BONE] = R_target
    return True


def apply_packet(arm_obj, pkt, held_R):
    """Actualiza rotation_quaternion de los huesos controlados. Devuelve n huesos movidos."""
    bones = arm_obj.pose.bones
    w2a = arm_obj.matrix_world.to_3x3().inverted()      # mundo -> espacio armature
    lms = pkt["landmarks"]
    moved = 0
    for name, i0, i1 in BONE_CHAIN:
        pb = bones.get(name)
        if pb is None:
            continue
        if pb.rotation_mode != "QUATERNION":
            pb.rotation_mode = "QUATERNION"
        a, b = lms.get(str(i0)), lms.get(str(i1))
        if a is None or b is None or min(a["visibility"], b["visibility"]) < VIS_MIN:
            continue                                     # ocluido: conserva la ultima pose
        d_world = mp_to_blender(b["x"], b["y"], b["z"]) - mp_to_blender(a["x"], a["y"], a["z"])
        if d_world.length < 1e-6:
            continue
        target = (w2a @ d_world.normalized()).normalized()

        R_rest = _pure_rot(pb.bone.matrix_local.to_3x3())
        R_rest_p, R_pose_p = _parent_rotations(pb, held_R)
        q, R_pose = solve_bone(R_rest, R_rest_p, R_pose_p, target)
        pb.rotation_quaternion = q
        held_R[name] = R_pose
        moved += 1
    if apply_head(arm_obj, pkt, held_R):
        moved += 1
    return moved


def ease_to_rest(arm_obj, dt):
    """Un paso de regreso a la pose inicial. Devuelve True cuando todos llegaron al rest."""
    alpha = 1.0 - math.exp(-max(dt, 1e-3) / REST_TAU_S)
    ident = Quaternion()
    worst = 0.0
    for name in controlled_bones():
        pb = arm_obj.pose.bones.get(name)
        if pb is None:
            continue
        if pb.rotation_mode != "QUATERNION":
            pb.rotation_mode = "QUATERNION"
        q = pb.rotation_quaternion.copy()
        q.normalize()
        if q.w < 0.0:
            q.negate()
        worst = max(worst, math.degrees(q.angle))
        pb.rotation_quaternion = q.slerp(ident, alpha)
    if worst < REST_DONE_DEG:
        for name in controlled_bones():
            pb = arm_obj.pose.bones.get(name)
            if pb is not None:
                pb.rotation_quaternion = Quaternion()
        return True
    return False


# --------------------------------------------------------------------------
# OPERADOR MODAL
# --------------------------------------------------------------------------
class MOCAP_OT_udp_consumer(bpy.types.Operator):
    bl_idname = "mocap.udp_consumer"
    bl_label = "Mocap UDP Consumer (modal)"

    _timer = None
    _sock = None

    def _find_armature(self, context):
        obj = bpy.data.objects.get(ARMATURE_NAME)
        if obj is None or obj.type != "ARMATURE":
            obj = context.active_object
        return obj if obj is not None and obj.type == "ARMATURE" else None

    def execute(self, context):
        self.arm = self._find_armature(context)
        if self.arm is None:
            self.report({"ERROR"}, f"No hay Armature (ARMATURE_NAME='{ARMATURE_NAME}' ni objeto activo)")
            return {"CANCELLED"}
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._sock.bind((UDP_HOST, UDP_PORT))
            self._sock.setblocking(False)                # NUNCA bloquear la UI
        except OSError as e:
            self.report({"ERROR"}, f"No se pudo abrir UDP {UDP_HOST}:{UDP_PORT}: {e}")
            return {"CANCELLED"}

        self.held_R = {}
        self.last_ts = 0
        self.last_frame = None
        self.lost = self.received = 0
        self.lat_sum = self.lat_n = 0
        self.last_rx = time.time()
        self.stale_reported = False
        self.last_pose_t = time.time()      # ultima vez que hubo una persona
        self.easing = False                 # regresando a la pose inicial
        self.at_rest = True
        self.last_tick = time.time()

        wm = context.window_manager
        self._timer = wm.event_timer_add(1.0 / TIMER_HZ, window=context.window)
        wm.modal_handler_add(self)
        self.report({"INFO"}, f"Mocap escuchando en udp://{UDP_HOST}:{UDP_PORT} (ESC para detener)")
        return {"RUNNING_MODAL"}

    def invoke(self, context, event):
        return self.execute(context)

    def _redraw(self, context):
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                area.tag_redraw()

    def modal(self, context, event):
        if event.type == "ESC":
            self.cancel(context)
            return {"CANCELLED"}
        if event.type != "TIMER":
            return {"PASS_THROUGH"}

        newest = None
        while True:                                       # vaciar el buffer sin bloquear
            try:
                data, _ = self._sock.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError:                               # p. ej. ConnectionReset en Windows
                break
            try:
                pkt = json.loads(data.decode("utf-8"))
                ts, fid = int(pkt["timestamp_ms"]), int(pkt["frame_id"])
                pkt["landmarks"]                           # valida estructura minima
            except (ValueError, KeyError, TypeError):
                continue                                   # paquete corrupto: se descarta
            if ts <= self.last_ts:
                continue                                   # duplicado / fuera de orden
            if self.last_frame is not None and 0 < fid - self.last_frame - 1 < 1000:
                self.lost += fid - self.last_frame - 1     # frames perdidos por UDP
            self.last_ts, self.last_frame = ts, fid
            self.received += 1
            newest = pkt                                   # solo se aplica el mas reciente

        now = time.time()
        dt, self.last_tick = now - self.last_tick, now
        has_person = (newest is not None and newest.get("tracking", True)
                      and bool(newest["landmarks"]))

        if newest is not None:
            self.last_rx, self.stale_reported = now, False
            self.lat_sum += now * 1000.0 - newest["timestamp_ms"]
            self.lat_n += 1
            if self.received % 120 == 0:
                print(f"[mocap] rx={self.received} perdidos={self.lost} "
                      f"latencia media={self.lat_sum / self.lat_n:.1f} ms")
                self.lat_sum = self.lat_n = 0

        if has_person:
            if self.easing or self.at_rest:
                self.held_R.clear()                        # arranca de la pose de rest
            self.easing = self.at_rest = False
            self.last_pose_t = now
            apply_packet(self.arm, newest, self.held_R)
            self._redraw(context)
        else:
            # sin persona: tras REST_AFTER_S se vuelve a la pose inicial
            if (RETURN_TO_REST and not self.at_rest and not self.easing
                    and now - self.last_pose_t > REST_AFTER_S):
                self.easing = True
                print("[mocap] sin persona: volviendo a la pose inicial")
            if self.easing:
                if ease_to_rest(self.arm, dt):
                    self.easing, self.at_rest = False, True
                    self.held_R.clear()
                    print("[mocap] robot en pose inicial")
                self._redraw(context)
            elif (newest is None and (now - self.last_rx) * 1000.0 > STALE_TIMEOUT_MS
                  and not self.stale_reported):
                self.stale_reported = True
                print("[mocap] sin datos recientes: se mantiene la ultima pose")
        return {"PASS_THROUGH"}

    def cancel(self, context):
        wm = context.window_manager
        if self._timer is not None:
            wm.event_timer_remove(self._timer)
            self._timer = None
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        print(f"[mocap] detenido. recibidos={self.received} perdidos={self.lost}")


def register():
    try:
        bpy.utils.unregister_class(MOCAP_OT_udp_consumer)
    except (RuntimeError, ValueError):
        pass
    bpy.utils.register_class(MOCAP_OT_udp_consumer)


def unregister():
    bpy.utils.unregister_class(MOCAP_OT_udp_consumer)


if __name__ == "__main__":
    register()
    bpy.ops.mocap.udp_consumer("INVOKE_DEFAULT")
