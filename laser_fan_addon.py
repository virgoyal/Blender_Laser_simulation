#REMOVED ABILITY TO CHANGE BASE DIRECTION 
bl_info = {
    "name": "Laser Fan Intersection Tool",
    "author": "Vir",
    "version": (1, 0, 0),
    "blender": (3, 0, 0),
    "location": "View3D > Sidebar > Laser Fan",
    "description": "Create laser fan objects and compute mesh intersections",
    "category": "3D View",
}

import bpy
import bmesh
import math
import os
import time
from mathutils import Vector, Quaternion, Matrix
from mathutils.bvhtree import BVHTree
import csv
from bpy.props import (
    FloatVectorProperty,
    FloatProperty,
    IntProperty,
    StringProperty,
    BoolProperty,
    EnumProperty,
    PointerProperty,
)
from bpy.types import (
    Panel,
    Operator,
    PropertyGroup,
)
import sys
from site import getusersitepackages
from pathlib import Path

def _ensure_user_sitepackages():
    try:
        user_site = getusersitepackages()
    except Exception:
        return

    if not user_site:
        return

    p = Path(user_site)
    if not p.exists():
        return

    if user_site not in sys.path:
        sys.path.append(user_site)

_ensure_user_sitepackages()

# ============================================================
# CONSTANTS
# ============================================================
DEBUG_LOGGING = True
EPS = 1e-7
POINT_RADIUS = 0.03
POSE_PAD_WIDTH = 3

def _unit_scale_mm(scene):
    try:
        scale_length = float(getattr(getattr(scene, "unit_settings", None), "scale_length", 1.0))
    except Exception:
        scale_length = 1.0
    if not scale_length or scale_length <= 0:
        scale_length = 1.0
    return scale_length * 1000.0

PLANE_COLORS = {
    "MINUS": (0.2, 0.6, 1.0, 0.4),
    "CENTER": (1.0, 0.3, 0.3, 0.4),
    "PLUS": (0.2, 1.0, 0.4, 0.4),
}

def _debug(message):
    if DEBUG_LOGGING:
        print(message)

def _is_laser_fan(obj):
    if not obj or not hasattr(obj, "laser_fan_props"):
        return False
    props = obj.laser_fan_props
    if getattr(props, "is_laser_fan", False):
        return True
    if obj.type == 'EMPTY':
        if obj.name.startswith("LaserFan") or obj.name.startswith("LaserStack"):
            return True
        if any(child.name.startswith("Plane_") for child in obj.children):
            return True
    return False

def _maybe_mark_laser_fan(obj):
    if not obj or not hasattr(obj, "laser_fan_props"):
        return
    props = obj.laser_fan_props
    if not getattr(props, "is_laser_fan", False):
        props.is_laser_fan = True

def _get_active_laser_fan(context, allow_write=True):
    obj = context.active_object
    if _is_laser_fan(obj):
        if allow_write:
            _maybe_mark_laser_fan(obj)
            if context.scene.laser_fan_active != obj:
                context.scene.laser_fan_active = obj
        return obj
    if obj and obj.parent and _is_laser_fan(obj.parent):
        if allow_write:
            _maybe_mark_laser_fan(obj.parent)
            if context.scene.laser_fan_active != obj.parent:
                context.scene.laser_fan_active = obj.parent
        return obj.parent
    laser_fan = context.scene.laser_fan_active
    if _is_laser_fan(laser_fan):
        if allow_write:
            _maybe_mark_laser_fan(laser_fan)
        return laser_fan
    return None

def update_base_direction(self, context):
    """Callback when base_direction changes - adjust fan_axis to be perpendicular"""
    obj = context.object
    if _is_laser_fan(obj):
        props = obj.laser_fan_props
        _maybe_mark_laser_fan(obj)
        if context.scene.laser_fan_active != obj:
            context.scene.laser_fan_active = obj
        
        base_dir = Vector(props.base_direction)
        fan_axis = Vector(props.fan_axis)
        _debug(
            "[LASER_FAN DEBUG] base_direction update: "
            f"base={base_dir} len={base_dir.length:.4f} "
            f"fan_axis={fan_axis} len={fan_axis.length:.4f}"
        )
        
        # Check if they're nearly parallel (dot product close to ±1)
        base_norm = base_dir.normalized()
        fan_norm = fan_axis.normalized()
        dot = abs(base_norm.dot(fan_norm))
        
        if dot > 0.99:  # Nearly parallel, need to find new fan_axis
            # Find a perpendicular vector
            new_fan_axis = base_norm.orthogonal()
            props.fan_axis = new_fan_axis
            _debug(
                "[LASER_FAN DEBUG] base/fan nearly parallel, "
                f"dot={dot:.4f} auto fan_axis={new_fan_axis}"
            )
        else:
            # Make fan_axis perpendicular to base_dir
            # Remove component of fan_axis that's parallel to base_dir
            fan_axis_perp = fan_axis - base_norm * fan_axis.dot(base_norm)
            if fan_axis_perp.length > 1e-6:
                props.fan_axis = fan_axis_perp.normalized()
                _debug(
                    "[LASER_FAN DEBUG] base/fan orthogonalized, "
                    f"dot={dot:.4f} fan_axis={props.fan_axis}"
                )
        
        # Update visualization
        refresh_laser_visuals(obj)

def update_plane_length(self, context):
    """Callback when plane_length changes"""
    laser_fan = _get_active_laser_fan(context)
    if laser_fan:
        refresh_laser_visuals(laser_fan)

def update_plane_width(self, context):
    """Callback when plane_width changes"""
    laser_fan = _get_active_laser_fan(context)
    if laser_fan:
        refresh_laser_visuals(laser_fan)

def update_plane_offset(self, context):
    """Callback when plane_offset changes"""
    laser_fan = _get_active_laser_fan(context)
    if laser_fan:
        refresh_laser_visuals(laser_fan)

def update_fan_angle(self, context):
    """Callback when fan_angle changes"""
    laser_fan = _get_active_laser_fan(context)
    if laser_fan:
        refresh_laser_visuals(laser_fan)

def update_laser_mode(self, context):
    """Callback when mode changes"""
    laser_fan = _get_active_laser_fan(context)
    if laser_fan:
        refresh_laser_visuals(laser_fan)

def refresh_laser_visuals(laser_fan):
    if not laser_fan:
        return
    dirs = compute_plane_dirs(laser_fan)
    normals = compute_plane_normals(laser_fan)
    origins = compute_plane_origins(laser_fan, normals)
    labels = ["MINUS", "CENTER", "PLUS"]

    for label, direction, normal, origin in zip(labels, dirs, normals, origins):
        draw_plane_visual(laser_fan, direction, normal, label, origin)



def _get_pose_angles(context):
    sweep = getattr(context.scene, "laser_fan_sweep", None)
    if sweep:
        return sweep.pose_pitch, sweep.pose_roll, sweep.pose_yaw
    return 0.0, 0.0, 0.0


def _format_pose_value(value_deg):
    # Format pose degrees for filenames (signed, zero-padded).
    return f"{int(round(value_deg)):+0{POSE_PAD_WIDTH + 1}d}"


def _inclusive_range(min_val, max_val, step_val):
    if step_val == 0:
        raise ValueError("Step must be non-zero")
    step = abs(step_val)
    direction = 1.0 if max_val >= min_val else -1.0
    delta = abs(max_val - min_val)
    count = int(delta / step)
    values = [min_val + direction * step * i for i in range(count + 1)]
    if not values or abs(values[-1] - max_val) > EPS:
        values.append(max_val)
    return values


def _axis_vector(axis_code):
    if axis_code == "X":
        return Vector((1.0, 0.0, 0.0))
    if axis_code == "Y":
        return Vector((0.0, 1.0, 0.0))
    return Vector((0.0, 0.0, 1.0))


def _world_rotation_quaternion(pitch_deg, roll_deg, yaw_deg, pitch_axis, roll_axis, yaw_axis):
    q = Quaternion(_axis_vector(pitch_axis), math.radians(pitch_deg))
    q = Quaternion(_axis_vector(roll_axis), math.radians(roll_deg)) @ q
    q = Quaternion(_axis_vector(yaw_axis), math.radians(yaw_deg)) @ q
    return q

# ============================================================
# PROPERTY GROUP
# ============================================================
class LaserFanProperties(PropertyGroup):
    """Properties stored on the laser fan object"""
    is_laser_fan: BoolProperty(
        name="Is Laser Fan",
        default=False,
        options={'HIDDEN'},
    )
    mode: EnumProperty(
        name="Mode",
        description="Laser plane arrangement",
        items=[
            ("FAN", "Laser Fan", "Three planes fanned around the base direction"),
            ("STACK", "Laser Stack", "Three parallel planes offset along the plane normal"),
        ],
        default="FAN",
        update=update_laser_mode,
    )
    base_direction: FloatVectorProperty(
        name="Base Direction",
        description="Base laser direction (will be normalized)",
        size=3,
        default=(0.0, 1.0, 0.0),
        update=update_base_direction,
    )
    fan_axis: FloatVectorProperty(
        name="Fan Axis",
        description="Axis to fan planes around (auto-adjusted to be ⊥ to base)",
        size=3,
        default=(1.0, 0.0, 0.0),
    )
    fan_angle: FloatProperty(
        name="Fan Angle (degrees)",
        description="Half-angle for fan in degrees",
        default=5.0,
        min=0.0,
        max=90.0,
        update=update_fan_angle,
    )
    plane_length: FloatProperty(
        name="Plane Length",
        description="How far planes extend from origin",
        default=0.3,
        min=0.1,
        max=100.0,
        update=update_plane_length,
    )
    plane_width: FloatProperty(
        name="Plane Width",
        description="Width of visual plane",
        default=0.14,
        min=0.1,
        max=100.0,
        update=update_plane_width,
    )
    plane_offset: FloatProperty(
        name="Plane Offset",
        description="Center-to-plus/minus distance for Laser Stack",
        default=0.05,
        min=0.0,
        max=100.0,
        update=update_plane_offset,
    )
    raycast_length: FloatProperty(
        name="Ray Length",
        description="Total ray length (0 = auto from plane size)",
        default=0.0,
        min=0.0,
        max=10000.0,
    )
    raycast_density: IntProperty(
        name="Ray Density",
        description="Number of rays across width",
        default=60,
        min=2,
        max=2000,
    )
    point_radius: FloatProperty(
        name="Point Size",
        description="Radius of intersection markers",
        default=0.0015,
        min=1e-5,
        max=1.0,
        subtype='DISTANCE',
    )



class LaserFanSweepProperties(PropertyGroup):
    """Pose sweep settings for batch exports."""
    base_name: StringProperty(
        name="Base Name",
        description="Base filename for pose exports",
        default="scan",
    )
    output_dir: StringProperty(
        name="Output Folder",
        subtype="DIR_PATH",
        default="",
    )
    export_csv: BoolProperty(
        name="CSV",
        description="Export CSV per pose",
        default=True,
    )
    export_pb: BoolProperty(
        name="PB",
        description="Export Protocol Buffers per pose",
        default=False,
    )
    export_per_pose: BoolProperty(
        name="Per Pose",
        description="Write one file per pose",
        default=True,
    )
    export_aggregate: BoolProperty(
        name="Aggregate",
        description="Append all poses into a single sweep file",
        default=False,
    )
    use_delta_rotation: BoolProperty(
        name="Use Delta Rotation",
        description="Apply sweep rotations using delta rotation instead of main rotation",
        default=True,
    )
    use_local_axes: BoolProperty(
        name="Use Local Axes",
        description="Apply pitch/roll/yaw around the object's local axes",
        default=False,
    )
    skip_empty: BoolProperty(
        name="Skip Empty Poses",
        description="Skip exports when no intersection points are found",
        default=True,
    )
    visualize_sweep: BoolProperty(
        name="Update Visualization",
        description="Update plane visuals at each pose (slower)",
        default=False,
    )
    visualize_delay: FloatProperty(
        name="Preview Delay (s)",
        description="Delay after updating visuals (seconds)",
        default=0.0,
        min=0.0,
    )
    pitch_min: FloatProperty(
        name="Pitch Min (deg)",
        default=0.0,
    )
    pitch_max: FloatProperty(
        name="Pitch Max (deg)",
        default=0.0,
    )
    pitch_step: FloatProperty(
        name="Pitch Step (deg)",
        default=5.0,
        min=0.0,
    )
    roll_min: FloatProperty(
        name="Roll Min (deg)",
        default=0.0,
    )
    roll_max: FloatProperty(
        name="Roll Max (deg)",
        default=0.0,
    )
    roll_step: FloatProperty(
        name="Roll Step (deg)",
        default=5.0,
        min=0.0,
    )
    yaw_min: FloatProperty(
        name="Yaw Min (deg)",
        default=0.0,
    )
    yaw_max: FloatProperty(
        name="Yaw Max (deg)",
        default=0.0,
    )
    yaw_step: FloatProperty(
        name="Yaw Step (deg)",
        default=5.0,
        min=0.0,
    )
    pitch_axis: EnumProperty(
        name="Pitch Axis",
        items=[
            ("X", "World X", ""),
            ("Y", "World Y", ""),
            ("Z", "World Z", ""),
        ],
        default="X",
    )
    roll_axis: EnumProperty(
        name="Roll Axis",
        items=[
            ("X", "World X", ""),
            ("Y", "World Y", ""),
            ("Z", "World Z", ""),
        ],
        default="Y",
    )
    yaw_axis: EnumProperty(
        name="Yaw Axis",
        items=[
            ("X", "World X", ""),
            ("Y", "World Y", ""),
            ("Z", "World Z", ""),
        ],
        default="Z",
    )
    pose_pitch: FloatProperty(default=0.0, options={'HIDDEN'})
    pose_roll: FloatProperty(default=0.0, options={'HIDDEN'})
    pose_yaw: FloatProperty(default=0.0, options={'HIDDEN'})


# ============================================================
# UTILITY FUNCTIONS
# ============================================================
def build_plane_frame(direction, fan_axis):
    """
    Correct laser-sheet frame
    D = scan direction
    W = fan axis (sheet width)
    N = plane normal
    """
    D = direction.normalized()
    W = Vector(fan_axis).normalized()

    dot = D.dot(W)
    if abs(dot) > 0.999:
        _debug(
            "[LASER_FAN DEBUG] build_plane_frame degenerate: "
            f"D={D} W={W} dot={dot:.6f}"
        )
        return None  # degenerate

    # Plane normal
    # N = D.cross(W).normalized()
    N = W.cross(D).normalized()
    


    return D, W, N


def build_world_to_plane_matrix(origin_world, W, D, N):
    """Build world-to-plane 4x4 matrix using row basis axes."""
    return Matrix((
        (W.x, W.y, W.z, -W.dot(origin_world)),
        (D.x, D.y, D.z, -D.dot(origin_world)),
        (N.x, N.y, N.z, -N.dot(origin_world)),
        (0.0, 0.0, 0.0, 1.0),
    ))


def orthonormalize(base, axis):
    """Ensure base is perpendicular to axis and both are normalized"""
    axis = axis.normalized()
    # Project base onto axis and subtract to make perpendicular
    base = base - axis * base.dot(axis)
    if base.length < 1e-6:
        # Fallback if user picked nearly-parallel vectors
        base = axis.orthogonal()
    return base.normalized(), axis

def compute_plane_dirs(obj):
    """Compute three fanned plane directions in WORLD space"""
    props = obj.laser_fan_props
    mode = getattr(props, "mode", "FAN")
    
    base_dir_raw = Vector(props.base_direction)
    fan_axis_raw = Vector(props.fan_axis)
    
    # Orthonormalize to ensure perpendicularity and unit length
    base_dir, fan_axis = orthonormalize(base_dir_raw, fan_axis_raw)
    
    scale = obj.matrix_world.to_scale()
    _debug(
        "[LASER_FAN DEBUG] compute_plane_dirs: "
        f"obj={obj.name} base={base_dir} fan_axis={fan_axis} "
        f"angle_deg={props.fan_angle:.3f} rot={obj.rotation_euler} scale={scale}"
    )
    
    if mode == "STACK":
        dir_minus = base_dir
        dir_center = base_dir
        dir_plus = base_dir
    else:
        angle_rad = math.radians(props.fan_angle)
        q_plus = Quaternion(fan_axis, angle_rad)
        q_minus = Quaternion(fan_axis, -angle_rad)
        
        # Local directions
        dir_minus = q_minus @ base_dir
        dir_center = base_dir
        dir_plus = q_plus @ base_dir
    
    # Transform to world space using object's rotation
    rot_matrix = obj.matrix_world.to_3x3()
    
    dir_minus_world = rot_matrix @ dir_minus
    dir_center_world = rot_matrix @ dir_center
    dir_plus_world = rot_matrix @ dir_plus
    _debug(
        "[LASER_FAN DEBUG] world dirs: "
        f"minus={dir_minus_world} center={dir_center_world} plus={dir_plus_world}"
    )

    return dir_minus_world, dir_center_world, dir_plus_world

def compute_plane_normals(obj):
    """Compute plane normals for each fanned plane in WORLD space"""
    props = obj.laser_fan_props
    
    base_dir_raw = Vector(props.base_direction)
    fan_axis_raw = Vector(props.fan_axis)
    
    # Orthonormalize
    base_dir, fan_axis = orthonormalize(base_dir_raw, fan_axis_raw)
    
    # Get world space directions
    dir_minus, dir_center, dir_plus = compute_plane_dirs(obj)
    
    # Transform fan axis to world space
    rot_matrix = obj.matrix_world.to_3x3()
    fan_axis_world = rot_matrix @ fan_axis
    
    # normal_minus = dir_minus.cross(fan_axis_world).normalized()
    # normal_center = dir_center.cross(fan_axis_world).normalized()
    # normal_plus = dir_plus.cross(fan_axis_world).normalized()

    normal_minus  = fan_axis_world.cross(dir_minus).normalized()
    normal_center = fan_axis_world.cross(dir_center).normalized()
    normal_plus   = fan_axis_world.cross(dir_plus).normalized()

    
    return normal_minus, normal_center, normal_plus

def compute_plane_origins(obj, normals=None):
    """Compute plane origins in WORLD space for each plane."""
    props = obj.laser_fan_props
    mode = getattr(props, "mode", "FAN")
    origin_world = obj.matrix_world.translation

    if mode != "STACK":
        return origin_world, origin_world, origin_world

    if normals is None:
        normals = compute_plane_normals(obj)

    center_normal = normals[1].normalized()
    offset = center_normal * props.plane_offset
    return origin_world - offset, origin_world, origin_world + offset

def clear_plane_children(parent):
    """Remove all plane visualization children"""
    objects_to_remove = []
    
    # Find all plane objects that are children of this parent
    for obj in bpy.data.objects:
        if obj.parent == parent and obj.name.startswith("Plane_"):
            objects_to_remove.append(obj)
    
    # Remove collected objects
    for obj in objects_to_remove:
        mesh_data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        if mesh_data and mesh_data.users == 0:
            bpy.data.meshes.remove(mesh_data)

def make_material(name, color):
    """Create or get material with specified color"""
    mat = bpy.data.materials.get(name)
    if not mat:
        mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat.blend_method = 'BLEND'
    if hasattr(mat, "shadow_method"):
        mat.shadow_method = 'NONE'
    mat.diffuse_color = color
    
    nodes = mat.node_tree.nodes
    nodes.clear()

    out = nodes.new("ShaderNodeOutputMaterial")
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")

    bsdf.inputs["Base Color"].default_value = color
    bsdf.inputs["Alpha"].default_value = color[3]

    mat.node_tree.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat

def draw_plane_visual(parent, direction, normal, label, origin_world=None):
    """Draw a single plane extending from origin in local space"""
    props = parent.laser_fan_props
    plane_length = props.plane_length
    plane_width = props.plane_width

    if origin_world is None:
        origin_world = parent.matrix_world.translation
    offset_world = origin_world - parent.matrix_world.translation
    
    # Work in LOCAL space (these directions are already in local)
    # We need to convert world directions back to local
    rot_matrix_inv = parent.matrix_world.to_3x3().inverted()
    direction_local = rot_matrix_inv @ direction
    normal_local = rot_matrix_inv @ normal
    offset_local = rot_matrix_inv @ offset_world

    direction_local = direction_local.normalized()
    normal_local = normal_local.normalized()
    
    width_vec = normal_local.cross(direction_local).normalized()
    
    # Create corners in LOCAL space (relative to parent origin)
    corners = [
        offset_local - width_vec * (plane_width / 2),
        offset_local + width_vec * (plane_width / 2),
        offset_local + width_vec * (plane_width / 2) + direction_local * plane_length,
        offset_local - width_vec * (plane_width / 2) + direction_local * plane_length,
    ]
    
    # Simple unique name
    name = f"Plane_{label}"

    # Check if this plane already exists as a child (remove extras to avoid duplicates)
    candidates = [
        obj for obj in parent.children
        if obj.type == 'MESH' and (obj.name == name or obj.name.startswith(name + "."))
    ]
    existing = candidates[0] if candidates else None
    for extra in candidates[1:]:
        bpy.data.objects.remove(extra, do_unlink=True)
    if existing and existing.data is None:
        bpy.data.objects.remove(existing, do_unlink=True)
        existing = None
    
    if existing:
        existing.hide_select = True
        existing.location = (0, 0, 0)
        # Keep visuals in parent local space (no parent inverse compensation).
        existing.matrix_parent_inverse = Matrix.Identity(4)
        # Update existing plane's mesh
        mesh = existing.data
        mesh.clear_geometry()
        mesh.from_pydata(
            [(p.x, p.y, p.z) for p in corners],
            [],
            [(0, 1, 2, 3)]
        )
        mesh.update()
        mat = make_material(f"PlaneMat_{label}", PLANE_COLORS[label])
        if existing.data.materials:
            existing.data.materials[0] = mat
        else:
            existing.data.materials.append(mat)
        existing.color = PLANE_COLORS[label]

    else:
        # Create new plane
        mesh = bpy.data.meshes.new(f"{name}_mesh")
        new_obj = bpy.data.objects.new(name, mesh)
        
        # Link to collection FIRST
        bpy.context.collection.objects.link(new_obj)
        
        # Set parent relationship immediately
        new_obj.parent = parent
        new_obj.location = (0, 0, 0)  # Always at parent's origin in local space
        # Keep visuals in parent local space (no parent inverse compensation).
        new_obj.matrix_parent_inverse = Matrix.Identity(4)
        new_obj.hide_select = True

        # Now set mesh data
        mesh.from_pydata(
            [(p.x, p.y, p.z) for p in corners],
            [],
            [(0, 1, 2, 3)]
        )
        mesh.update()

        mat = make_material(f"PlaneMat_{label}", PLANE_COLORS[label])
        new_obj.data.materials.append(mat)
        new_obj.color = PLANE_COLORS[label]
def intersect_halfplane_mesh(mesh_obj,
                             plane_origin,
                             plane_direction,
                             fan_axis,
                             plane_width,
                             plane_length,
                             raycast_length=0.0,
                             raycast_density=60):
    """
    One-sided laser plane intersection.
    One ray per width sample.
    """

    frame = build_plane_frame(plane_direction, fan_axis)
    if frame is None:
        return []

    D, W, N = frame

    # Sampling resolution (START SMALL)
    width_samples = max(2, int(raycast_density))

    # Move ray origins OUTSIDE the mesh
    if raycast_length > 0.0:
        ray_length = raycast_length
        ray_offset = ray_length * 0.5
    else:
        ray_offset = max(plane_length, plane_width) * 1.5
        ray_length = ray_offset * 2.0
    ray_origin_base = plane_origin - D * ray_offset
    _debug(
        "[LASER_FAN DEBUG] raycast setup: "
        f"origin={plane_origin} dir={plane_direction} fan_axis={fan_axis} "
        f"D={D} W={W} N={N} dot(D,W)={D.dot(W):.6f} "
        f"plane_len={plane_length:.3f} plane_width={plane_width:.3f} "
        f"ray_len={ray_length:.3f} samples={width_samples}"
    )

    if hasattr(mesh_obj, "bound_box") and mesh_obj.bound_box:
        corners_world = [mesh_obj.matrix_world @ Vector(corner) for corner in mesh_obj.bound_box]
        proj = [(c - ray_origin_base).dot(D) for c in corners_world]
        if proj:
            min_proj = min(proj)
            max_proj = max(proj)
            _debug(
                "[LASER_FAN DEBUG] mesh proj along ray: "
                f"[{min_proj:.4f}, {max_proj:.4f}] vs [0.0, {ray_length:.4f}]"
            )


    # Use evaluated mesh
    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = mesh_obj.evaluated_get(depsgraph)

    # Get evaluated mesh explicitly (Blender-safe)
    # Build BVH from evaluated mesh using BMesh (Blender 5.0 safe)
    bm = bmesh.new()
    eval_mesh = eval_obj.to_mesh(preserve_all_data_layers=False, depsgraph=depsgraph)
    bm.from_mesh(eval_mesh)
    bm.transform(eval_obj.matrix_world)

    try:
        bvh = BVHTree.FromBMesh(bm)
    finally:
        bm.free()
        eval_obj.to_mesh_clear()



    hits = []

    for i in range(width_samples):
        t = (i / (width_samples - 1)) - 0.5
        width_offset = t * plane_width

        ray_origin = (
            ray_origin_base +
            W * width_offset
        )

        location, normal, index, distance = bvh.ray_cast(
            ray_origin,
            D,  # <-- CAST INSIDE THE PLANE
            ray_length
        )


        if location:
            hits.append(location.copy())
    _debug(f"[LASER_FAN DEBUG] raycast hits: {len(hits)}")

    return hits


def _load_laserfan_pb2():
    """Lazy import to avoid breaking addon load if protobuf isn't available."""
    try:
        import laserfan_pb2
    except Exception as exc:
        raise ImportError(
            "laserfan_pb2.py not found or protobuf missing. Generate with protoc."
        ) from exc
    return laserfan_pb2


def collect_lasers_from_scene(pb2_module, unit_scale_mm=1.0):
    """Collect LaserPlane messages from Point_* objects in the scene."""
    points_by_label = {"MINUS": [], "CENTER": [], "PLUS": []}
    for obj in sorted(bpy.data.objects, key=lambda o: o.name):
        if not obj.name.startswith("Point_"):
            continue

        label = obj.name[len("Point_"):]
        if "_" in label:
            label = label.split("_", 1)[0]

        if label not in points_by_label:
            continue

        loc = obj.matrix_world.translation * unit_scale_mm
        points_by_label[label].append((loc.x, loc.y, loc.z))

    planes = []
    for label in ("MINUS", "CENTER", "PLUS"):
        points = points_by_label[label]
        if not points:
            continue

        plane = pb2_module.LaserPlane()
        if label == "MINUS":
            plane.type = pb2_module.LaserType.MINUS
        elif label == "CENTER":
            plane.type = pb2_module.LaserType.CENTER
        elif label == "PLUS":
            plane.type = pb2_module.LaserType.PLUS

        for x, y, z in points:
            p = plane.points_world.add()
            p.x = x
            p.y = y
            p.z = z

        planes.append(plane)

    return planes


def build_reading_from_scene(laser_fan, pb2_module, center_W=None, center_D=None, unit_scale_mm=1.0):
    """Build a Reading from the current scene state."""
    if not _is_laser_fan(laser_fan):
        raise ValueError("No laser object selected")

    planes = collect_lasers_from_scene(pb2_module, unit_scale_mm)
    if not planes:
        raise ValueError("No intersection points found. Compute intersections first.")

    origin_world = laser_fan.matrix_world.translation * unit_scale_mm
    if center_W is None or center_D is None:
        dirs = compute_plane_dirs(laser_fan)
        fan_axis_local = Vector(laser_fan.laser_fan_props.fan_axis)
        fan_axis_world = laser_fan.matrix_world.to_3x3() @ fan_axis_local
        center_D = dirs[1].normalized()
        center_W = fan_axis_world.normalized()

    center_N = center_W.cross(center_D).normalized()
    if center_N.length < 1e-6:
        raise ValueError("Center plane frame degenerate (center direction parallel to fan axis)")
    center_N.normalize()

    center_world_to_plane = build_world_to_plane_matrix(
        origin_world,
        center_W,
        center_D,
        center_N,
    )

    # Row-major flattening to match the protobuf contract.
    matrix_values = [center_world_to_plane[r][c] for r in range(4) for c in range(4)]

    reading = pb2_module.Reading()
    reading.multibeam.planes.extend(planes)
    reading.world_to_plane.m.extend(matrix_values)
    # Export pose separately from the world_to_plane frame matrix.
    if hasattr(reading, "laser_origin_world"):
        reading.laser_origin_world.x = origin_world.x
        reading.laser_origin_world.y = origin_world.y
        reading.laser_origin_world.z = origin_world.z
    pose_pitch, pose_roll, pose_yaw = _get_pose_angles(bpy.context)
    if hasattr(reading, "pose_pitch_deg"):
        reading.pose_pitch_deg = pose_pitch
        reading.pose_roll_deg = pose_roll
        reading.pose_yaw_deg = pose_yaw
    if hasattr(pb2_module, "LaserRigType"):
        if laser_fan.laser_fan_props.mode == "STACK":
            reading.rig_type = pb2_module.LaserRigType.STACK
        else:
            reading.rig_type = pb2_module.LaserRigType.FAN
    return reading


def collect_lasers_from_points(points_by_label, pb2_module, unit_scale_mm=1.0):
    """Collect LaserPlane messages from in-memory points."""
    planes = []
    for label in ("MINUS", "CENTER", "PLUS"):
        points = points_by_label.get(label, [])
        if not points:
            continue

        plane = pb2_module.LaserPlane()
        if label == "MINUS":
            plane.type = pb2_module.LaserType.MINUS
        elif label == "CENTER":
            plane.type = pb2_module.LaserType.CENTER
        elif label == "PLUS":
            plane.type = pb2_module.LaserType.PLUS

        for point in points:
            p = plane.points_world.add()
            p.x = float(point.x) * unit_scale_mm
            p.y = float(point.y) * unit_scale_mm
            p.z = float(point.z) * unit_scale_mm

        planes.append(plane)

    return planes


def build_reading_from_points(
    laser_fan,
    points_by_label,
    pb2_module,
    center_W=None,
    center_D=None,
    unit_scale_mm=1.0,
):
    """Build a Reading from in-memory points."""
    if not _is_laser_fan(laser_fan):
        raise ValueError("No laser object selected")

    planes = collect_lasers_from_points(points_by_label, pb2_module, unit_scale_mm)
    if not planes:
        raise ValueError("No intersection points found. Compute intersections first.")

    origin_world = laser_fan.matrix_world.translation * unit_scale_mm
    if center_W is None or center_D is None:
        dirs = compute_plane_dirs(laser_fan)
        fan_axis_local = Vector(laser_fan.laser_fan_props.fan_axis)
        fan_axis_world = laser_fan.matrix_world.to_3x3() @ fan_axis_local
        center_D = dirs[1].normalized()
        center_W = fan_axis_world.normalized()

    center_N = center_W.cross(center_D).normalized()
    if center_N.length < 1e-6:
        raise ValueError("Center plane frame degenerate (center direction parallel to fan axis)")
    center_N.normalize()

    center_world_to_plane = build_world_to_plane_matrix(
        origin_world,
        center_W,
        center_D,
        center_N,
    )

    matrix_values = [center_world_to_plane[r][c] for r in range(4) for c in range(4)]

    reading = pb2_module.Reading()
    reading.multibeam.planes.extend(planes)
    reading.world_to_plane.m.extend(matrix_values)
    # Export pose separately from the world_to_plane frame matrix.
    if hasattr(reading, "laser_origin_world"):
        reading.laser_origin_world.x = origin_world.x
        reading.laser_origin_world.y = origin_world.y
        reading.laser_origin_world.z = origin_world.z
    pose_pitch, pose_roll, pose_yaw = _get_pose_angles(bpy.context)
    if hasattr(reading, "pose_pitch_deg"):
        reading.pose_pitch_deg = pose_pitch
        reading.pose_roll_deg = pose_roll
        reading.pose_yaw_deg = pose_yaw
    if hasattr(pb2_module, "LaserRigType"):
        if laser_fan.laser_fan_props.mode == "STACK":
            reading.rig_type = pb2_module.LaserRigType.STACK
        else:
            reading.rig_type = pb2_module.LaserRigType.FAN
    return reading


def _compute_intersection_points(
    laser_fan,
    mesh_obj,
    base_dirs=None,
    base_fan_axis_world=None,
    origin_world=None,
    q_world=None,
):
    """Compute intersection points without creating Point_* objects."""
    props = laser_fan.laser_fan_props
    plane_width = props.plane_width
    plane_length = props.plane_length

    if origin_world is None:
        origin_world = laser_fan.matrix_world.translation

    if base_dirs is None:
        base_dirs = compute_plane_dirs(laser_fan)

    if base_fan_axis_world is None:
        fan_axis_local = Vector(props.fan_axis)
        base_fan_axis_world = laser_fan.matrix_world.to_3x3() @ fan_axis_local

    if q_world is None:
        dirs = base_dirs
        fan_axis_world = base_fan_axis_world
    else:
        dirs = tuple(q_world @ d for d in base_dirs)
        fan_axis_world = q_world @ base_fan_axis_world

    normals = tuple(fan_axis_world.cross(d).normalized() for d in dirs)
    if props.mode == "STACK":
        center_normal = normals[1].normalized()
        offset = center_normal * props.plane_offset
        origins = (origin_world - offset, origin_world, origin_world + offset)
    else:
        origins = (origin_world, origin_world, origin_world)

    labels = ["MINUS", "CENTER", "PLUS"]
    points_by_label = {}
    for label, direction, plane_origin in zip(labels, dirs, origins):
        points = intersect_halfplane_mesh(
            mesh_obj,
            plane_origin,
            direction,
            fan_axis_world,
            plane_width,
            plane_length,
            props.raycast_length,
            props.raycast_density,
        )
        points_by_label[label] = points

    return points_by_label, dirs, fan_axis_world


def _export_points_csv(filepath, laser_fan, points_by_label, center_W=None, center_D=None):
    """Export in-memory points to CSV, matching the standard format."""
    if not points_by_label or not any(points_by_label.values()):
        raise ValueError("No intersection points found. Compute intersections first.")

    unit_scale_mm = _unit_scale_mm(bpy.context.scene)
    origin_world = laser_fan.matrix_world.translation
    origin_world_mm = origin_world * unit_scale_mm
    if center_W is None or center_D is None:
        dirs = compute_plane_dirs(laser_fan)
        fan_axis_local = Vector(laser_fan.laser_fan_props.fan_axis)
        fan_axis_world = laser_fan.matrix_world.to_3x3() @ fan_axis_local
        center_D = dirs[1].normalized()
        center_W = fan_axis_world.normalized()

    center_N = center_W.cross(center_D).normalized()
    if center_N.length < 1e-6:
        raise ValueError("Center plane frame degenerate (center direction parallel to fan axis)")
    center_N.normalize()

    center_world_to_plane = build_world_to_plane_matrix(
        origin_world_mm,
        center_W,
        center_D,
        center_N,
    )

    matrix_headers = [f"M{r}{c}" for r in range(4) for c in range(4)]
    matrix_values = [center_world_to_plane[r][c] for r in range(4) for c in range(4)]
    rig_type = "STACK" if laser_fan.laser_fan_props.mode == "STACK" else "FAN"
    pose_pitch, pose_roll, pose_yaw = _get_pose_angles(bpy.context)
    # Export pose separately from the world_to_plane frame matrix.
    csv_header = [
        "ReadingIndex",
        "RigType",
        "MultibeamIndex",
        "Plane",
        "Point_Index",
        "X",
        "Y",
        "Z",
        "LaserOriginX",
        "LaserOriginY",
        "LaserOriginZ",
        "PosePitch",
        "PoseRoll",
        "PoseYaw",
    ] + matrix_headers

    write_header = True
    file_mode = 'w'
    reading_index = 0
    if os.path.exists(filepath) and os.path.getsize(filepath) > 0:
        with open(filepath, 'r', newline='') as csvfile:
            reader = csv.DictReader(csvfile)
            existing_header = reader.fieldnames
            if existing_header != csv_header:
                raise ValueError("CSV header mismatch; not appending.")
            write_header = False
            file_mode = 'a'
            max_index = -1
            for row in reader:
                try:
                    idx = int(row.get("ReadingIndex", -1))
                except (TypeError, ValueError):
                    continue
                if idx > max_index:
                    max_index = idx
            reading_index = max_index + 1

    rows = []
    for label in ("MINUS", "CENTER", "PLUS"):
        for idx, point in enumerate(points_by_label.get(label, [])):
            point_mm = point * unit_scale_mm
            rows.append(
                [
                    reading_index,
                    rig_type,
                    0,
                    label,
                    idx,
                    point_mm.x,
                    point_mm.y,
                    point_mm.z,
                    origin_world_mm.x,
                    origin_world_mm.y,
                    origin_world_mm.z,
                    pose_pitch,
                    pose_roll,
                    pose_yaw,
                ] + matrix_values
            )

    with open(filepath, file_mode, newline='') as csvfile:
        writer = csv.writer(csvfile)
        if write_header:
            writer.writerow(csv_header)
        for row in rows:
            writer.writerow(row)

    return len(rows)




def _collect_points_from_scene():
    """Collect Point_* objects into a label->Vector list map."""
    points_by_label = {"MINUS": [], "CENTER": [], "PLUS": []}
    for obj in bpy.data.objects:
        if not obj.name.startswith("Point_"):
            continue
        label = obj.name[len("Point_") :]
        if "_" in label:
            label = label.split("_", 1)[0]
        if label not in points_by_label:
            continue
        points_by_label[label].append(obj.matrix_world.translation.copy())
    return points_by_label

def _export_points_protobuf(filepath, laser_fan, points_by_label, pb2_module, center_W=None, center_D=None):
    """Export in-memory points to protobuf, matching the standard format."""
    unit_scale_mm = _unit_scale_mm(bpy.context.scene)
    reading = build_reading_from_points(
        laser_fan,
        points_by_label,
        pb2_module,
        center_W,
        center_D,
        unit_scale_mm,
    )

    experiment = pb2_module.Experiment()
    if os.path.exists(filepath):
        with open(filepath, 'rb') as infile:
            data = infile.read()
        if data:
            experiment.ParseFromString(data)

    experiment.readings.append(reading)

    binary = experiment.SerializeToString()
    with open(filepath, 'wb') as outfile:
        outfile.write(binary)

    total_points = sum(len(plane.points_world) for plane in reading.multibeam.planes)
    plane_count = len(reading.multibeam.planes)
    return total_points, plane_count


# ============================================================
# OPERATORS
# ============================================================
def _create_laser_rig(context, name, mode):
    empty = bpy.data.objects.new(name, None)
    empty.empty_display_type = 'ARROWS'
    empty.empty_display_size = 0.5
    context.collection.objects.link(empty)

    props = empty.laser_fan_props
    props.is_laser_fan = True
    props.mode = mode
    props.base_direction = (0.0, 1.0, 0.0)
    props.fan_axis = (1.0, 0.0, 0.0)
    props.fan_angle = 5.0
    props.plane_offset = 0.05
    props.plane_length = 0.3
    props.plane_width = 0.14
    props.raycast_length = 0.0
    props.raycast_density = 60
    unit_scale_mm = _unit_scale_mm(context.scene)
    if unit_scale_mm > 0:
        props.point_radius = 0.0015
    else:
        props.point_radius = 0.0015

    context.scene.laser_fan_active = empty

    bpy.ops.object.select_all(action='DESELECT')
    empty.select_set(True)
    context.view_layer.objects.active = empty

    refresh_laser_visuals(empty)

    return empty

class LASER_FAN_OT_create(Operator):
    """Create a new laser fan object"""
    bl_idname = "laser_fan.create"
    bl_label = "Create Laser Fan"
    bl_options = {'REGISTER', 'UNDO'}
    
    def execute(self, context):
        _create_laser_rig(context, "LaserFan", "FAN")
        self.report({'INFO'}, "Laser fan created")
        return {'FINISHED'}

    def create_visualization(self, laser_fan_obj):
        """Create the three planes"""
        refresh_laser_visuals(laser_fan_obj)

class LASER_STACK_OT_create(Operator):
    """Create a new laser stack object"""
    bl_idname = "laser_stack.create"
    bl_label = "Create Laser Stack"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        _create_laser_rig(context, "LaserStack", "STACK")
        self.report({'INFO'}, "Laser stack created")
        return {'FINISHED'}

class LASER_FAN_OT_compute_intersections(Operator):
    """Compute intersections with selected mesh"""
    bl_idname = "laser_fan.compute_intersections"
    bl_label = "Compute Intersections"
    bl_options = {'REGISTER', 'UNDO'}
    
    def execute(self, context):
        laser_fan = _get_active_laser_fan(context)
        if not laser_fan:
            self.report({'ERROR'}, "Select a Laser Fan or Laser Stack object")
            return {'CANCELLED'}
        _debug(
            "[LASER_FAN DEBUG] compute_intersections: "
            f"laser_fan={laser_fan.name} "
            f"loc={laser_fan.location} rot={laser_fan.rotation_euler} "
            f"scale={laser_fan.matrix_world.to_scale()}"
        )
        
        # Find target mesh
        mesh_obj = context.scene.laser_fan_target_mesh
        if not mesh_obj or mesh_obj.type != 'MESH':
            self.report({'ERROR'}, "No valid mesh selected")
            return {'CANCELLED'}
        _debug(f"[LASER_FAN DEBUG] target mesh: {mesh_obj.name}")
        
        # Clear existing intersection markers
        objects_to_remove = []
        for obj in bpy.data.objects:
            if obj.name.startswith("Point_"):
                objects_to_remove.append(obj)
        
        for obj in objects_to_remove:
            bpy.data.objects.remove(obj, do_unlink=True)
        
        # Get world space origin and directions
        unit_scale_mm = _unit_scale_mm(context.scene)
        origin_world = laser_fan.matrix_world.translation
        origin_world_mm = origin_world * unit_scale_mm
        dirs = compute_plane_dirs(laser_fan)
        normals = compute_plane_normals(laser_fan)
        origins = compute_plane_origins(laser_fan, normals)
        labels = ["MINUS", "CENTER", "PLUS"]
        
        # Get plane dimensions
        props = laser_fan.laser_fan_props
        plane_width = props.plane_width
        plane_length = props.plane_length
        _debug(
            "[LASER_FAN DEBUG] plane settings: "
            f"width={plane_width:.3f} length={plane_length:.3f} "
            f"ray_len={props.raycast_length:.3f} density={props.raycast_density}"
        )
        
        fan_axis_local = Vector(props.fan_axis)
        fan_axis_world = laser_fan.matrix_world.to_3x3() @ fan_axis_local
        
        center_dir_world = dirs[1]
        center_D = center_dir_world.normalized()
        center_W = fan_axis_world.normalized()
        # center_N = center_D.cross(center_W)
        center_N = center_W.cross(center_D).normalized()
        _debug(
            "[LASER_FAN DEBUG] center frame: "
            f"D={center_D} W={center_W} N={center_N} "
            f"dot(D,W)={center_D.dot(center_W):.6f} "
            f"dot(D,N)={center_D.dot(center_N):.6f} "
            f"dot(W,N)={center_W.dot(center_N):.6f}"
        )

        if center_N.length < 1e-6:
            self.report({'ERROR'}, "Center plane frame degenerate (center direction parallel to fan axis)")
            return {'CANCELLED'}
        center_N.normalize()
        
        total_points = 0
        for label, direction, normal, plane_origin in zip(labels, dirs, normals, origins):
            _debug(
                "[LASER_FAN DEBUG] plane cast: "
                f"label={label} dir={direction} normal={normal}"
            )
            points = intersect_halfplane_mesh(
                mesh_obj,
                plane_origin,
                direction,
                fan_axis_world,
                plane_width,
                plane_length,
                props.raycast_length,
                props.raycast_density
            )
            _debug(f"[LASER_FAN DEBUG] plane hits: label={label} count={len(points)}")
            self.draw_points(points, label, props.point_radius)
            total_points += len(points)
        
        # Restore selection to laser fan
        bpy.ops.object.select_all(action='DESELECT')
        laser_fan.select_set(True)
        context.view_layer.objects.active = laser_fan
        
        self.report({'INFO'}, f"Found {total_points} intersection points")
        return {'FINISHED'}
    
    def draw_points(self, points, label, radius=None):
        """Create sphere markers at intersection points"""
        if not points:
            return
        if radius is None or radius <= 0:
            radius = POINT_RADIUS

        color = PLANE_COLORS[label]
        mat = make_material(f"PointMat_{label}", color)
        
        for i, p in enumerate(points):
            bpy.ops.mesh.primitive_uv_sphere_add(
                radius=radius,
                location=p,
                segments=8,
                ring_count=8
            )
            obj = bpy.context.active_object
            obj.name = f"Point_{label}_{i}"
            if obj.data.materials:
                obj.data.materials[0] = mat
            else:
                obj.data.materials.append(mat)
            obj.show_in_front = True

class LASER_FAN_OT_export_csv(Operator):
    """Export intersection data to CSV"""
    bl_idname = "laser_fan.export_csv"
    bl_label = "Export to CSV"
    bl_options = {'REGISTER'}
    
    filepath: StringProperty(subtype="FILE_PATH")
    
    def invoke(self, context, event):
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}
    
    def execute(self, context):
        laser_fan = _get_active_laser_fan(context)
        if not laser_fan:
            self.report({'ERROR'}, "Select a Laser Fan or Laser Stack object")
            return {'CANCELLED'}

        point_objs = [
            obj for obj in bpy.data.objects
            if obj.name.startswith("Point_")
        ]
        if not point_objs:
            self.report({'ERROR'}, "No intersection points found. Compute intersections first.")
            return {'CANCELLED'}

        origin_world = laser_fan.matrix_world.translation
        unit_scale_mm = _unit_scale_mm(context.scene)
        origin_world_mm = origin_world * unit_scale_mm
        dirs = compute_plane_dirs(laser_fan)
        fan_axis_local = Vector(laser_fan.laser_fan_props.fan_axis)
        fan_axis_world = laser_fan.matrix_world.to_3x3() @ fan_axis_local

        center_D = dirs[1].normalized()
        center_W = fan_axis_world.normalized()
        # center_N = center_D.cross(center_W)
        center_N = center_W.cross(center_D).normalized()
        if center_N.length < 1e-6:
            self.report({'ERROR'}, "Center plane frame degenerate (center direction parallel to fan axis)")
            return {'CANCELLED'}
        center_N.normalize()

        center_world_to_plane = build_world_to_plane_matrix(
            origin_world_mm,
            center_W,
            center_D,
            center_N,
        )

        matrix_headers = [f"M{r}{c}" for r in range(4) for c in range(4)]
        matrix_values = [center_world_to_plane[r][c] for r in range(4) for c in range(4)]
        rig_type = "STACK" if laser_fan.laser_fan_props.mode == "STACK" else "FAN"
        pose_pitch, pose_roll, pose_yaw = _get_pose_angles(context)
        # Export pose separately from the world_to_plane frame matrix.
        csv_header = [
            "ReadingIndex",
            "RigType",
            "MultibeamIndex",
            "Plane",
            "Point_Index",
            "X",
            "Y",
            "Z",
            "LaserOriginX",
            "LaserOriginY",
            "LaserOriginZ",
            "PosePitch",
            "PoseRoll",
            "PoseYaw",
        ] + matrix_headers
        
        try:
            write_header = True
            file_mode = 'w'
            reading_index = 0
            if os.path.exists(self.filepath):
                if os.path.getsize(self.filepath) > 0:
                    with open(self.filepath, 'r', newline='') as csvfile:
                        reader = csv.DictReader(csvfile)
                        existing_header = reader.fieldnames
                        if existing_header != csv_header:
                            self.report({'ERROR'}, "CSV header mismatch; not appending.")
                            return {'CANCELLED'}
                        write_header = False
                        file_mode = 'a'
                        max_index = -1
                        for row in reader:
                            try:
                                idx = int(row.get("ReadingIndex", -1))
                            except (TypeError, ValueError):
                                continue
                            if idx > max_index:
                                max_index = idx
                        reading_index = max_index + 1

            csv_data = [csv_header]
            counters = {}
            for obj in sorted(point_objs, key=lambda o: o.name):
                label = "UNKNOWN"
                idx = None
                name = obj.name
                if name.startswith("Point_"):
                    remainder = name[len("Point_"):]
                    if "_" in remainder:
                        label_part, idx_part = remainder.rsplit("_", 1)
                        label = label_part
                        try:
                            idx = int(idx_part)
                        except ValueError:
                            idx = None
                if idx is None:
                    counters.setdefault(label, 0)
                    idx = counters[label]
                    counters[label] += 1

                loc = obj.matrix_world.translation * unit_scale_mm
                csv_data.append(
                    [
                        reading_index,
                        rig_type,
                        0,
                        label,
                        idx,
                        loc.x,
                        loc.y,
                        loc.z,
                        origin_world_mm.x,
                        origin_world_mm.y,
                        origin_world_mm.z,
                        pose_pitch,
                        pose_roll,
                        pose_yaw,
                    ] + matrix_values
                )

            with open(self.filepath, file_mode, newline='') as csvfile:
                writer = csv.writer(csvfile)
                if write_header:
                    writer.writerow(csv_header)
                for row in csv_data[1:]:
                    writer.writerow(row)
            self.report(
                {'INFO'},
                f"Exported {len(csv_data)-1} points to {self.filepath} (Reading {reading_index})"
            )
        except Exception as e:
            self.report({'ERROR'}, f"Export failed: {e}")
            return {'CANCELLED'}
        
        return {'FINISHED'}


class LASER_FAN_OT_export_protobuf(Operator):
    """Export intersection data to Protocol Buffers"""
    bl_idname = "laser_fan.export_protobuf"
    bl_label = "Export Protobuf"
    bl_options = {'REGISTER'}

    filepath: StringProperty(subtype="FILE_PATH")

    def invoke(self, context, event):
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        laser_fan = _get_active_laser_fan(context)
        if not laser_fan:
            self.report({'ERROR'}, "Select a Laser Fan or Laser Stack object")
            return {'CANCELLED'}

        if not self.filepath:
            self.report({'ERROR'}, "No output path selected")
            return {'CANCELLED'}

        try:
            pb2_module = _load_laserfan_pb2()
        except ImportError as exc:
            self.report({'ERROR'}, f"Protobuf module unavailable: {exc}")
            return {'CANCELLED'}

        unit_scale_mm = _unit_scale_mm(context.scene)
        try:
            reading = build_reading_from_scene(laser_fan, pb2_module, unit_scale_mm=unit_scale_mm)
        except ValueError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}

        experiment = pb2_module.Experiment()
        if os.path.exists(self.filepath):
            # Append to the existing Experiment if the file already exists.
            try:
                with open(self.filepath, 'rb') as infile:
                    data = infile.read()
                if data:
                    experiment.ParseFromString(data)
            except Exception as exc:
                self.report({'ERROR'}, f"Failed to read existing protobuf: {exc}")
                return {'CANCELLED'}

        experiment.readings.append(reading)

        try:
            binary = experiment.SerializeToString()
            with open(self.filepath, 'wb') as outfile:
                outfile.write(binary)
        except Exception as exc:
            self.report({'ERROR'}, f"Export failed: {exc}")
            return {'CANCELLED'}

        total_points = sum(len(plane.points_world) for plane in reading.multibeam.planes)
        plane_count = len(reading.multibeam.planes)
        self.report(
            {'INFO'},
            f"Exported {total_points} points across {plane_count} planes to {self.filepath}"
        )
        return {'FINISHED'}



class LASER_FAN_OT_pose_sweep(Operator):
    """Run a pose sweep and export at each pose"""
    bl_idname = "laser_fan.pose_sweep"
    bl_label = "Run Pose Sweep"
    bl_options = {'REGISTER'}

    def execute(self, context):
        laser_fan = _get_active_laser_fan(context)
        if not laser_fan:
            self.report({'ERROR'}, "Select a Laser Fan or Laser Stack object")
            return {'CANCELLED'}

        sweep = getattr(context.scene, "laser_fan_sweep", None)
        if not sweep:
            self.report({'ERROR'}, "Pose sweep settings not available")
            return {'CANCELLED'}

        if not sweep.export_csv and not sweep.export_pb:
            self.report({'ERROR'}, "Select at least one export format (CSV or PB)")
            return {'CANCELLED'}

        pb2_module = None
        if sweep.export_pb:
            try:
                pb2_module = _load_laserfan_pb2()
            except ImportError as exc:
                self.report({'ERROR'}, f"Protobuf module unavailable: {exc}")
                return {'CANCELLED'}

        if not sweep.export_per_pose and not sweep.export_aggregate:
            self.report({'ERROR'}, "Enable per-pose and/or aggregate export")
            return {'CANCELLED'}

        output_dir = bpy.path.abspath(sweep.output_dir) if sweep.output_dir else ""
        if not output_dir:
            self.report({'ERROR'}, "Choose an output folder")
            return {'CANCELLED'}
        if not os.path.isdir(output_dir):
            self.report({'ERROR'}, f"Output folder not found: {output_dir}")
            return {'CANCELLED'}

        axes = [sweep.pitch_axis, sweep.roll_axis, sweep.yaw_axis]
        if len(set(axes)) != 3:
            self.report({'ERROR'}, "Pitch/Roll/Yaw axes must be unique")
            return {'CANCELLED'}

        if sweep.pitch_step <= 0 or sweep.roll_step <= 0 or sweep.yaw_step <= 0:
            self.report({'ERROR'}, "Step values must be > 0")
            return {'CANCELLED'}

        mesh_obj = context.scene.laser_fan_target_mesh
        if not mesh_obj or mesh_obj.type != 'MESH':
            self.report({'ERROR'}, "No valid mesh selected")
            return {'CANCELLED'}

        try:
            pitch_vals = _inclusive_range(sweep.pitch_min, sweep.pitch_max, sweep.pitch_step)
            roll_vals = _inclusive_range(sweep.roll_min, sweep.roll_max, sweep.roll_step)
            yaw_vals = _inclusive_range(sweep.yaw_min, sweep.yaw_max, sweep.yaw_step)
        except ValueError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}

        # Always start from the current (base) pose, then follow the user range order.
        base_pose = (0.0, 0.0, 0.0)
        poses = [base_pose]
        for p in pitch_vals:
            for r in roll_vals:
                for y in yaw_vals:
                    if abs(p) < EPS and abs(r) < EPS and abs(y) < EPS:
                        continue
                    poses.append((p, r, y))

        if laser_fan.rotation_mode in {'QUATERNION', 'AXIS_ANGLE'}:
            base_rot = laser_fan.rotation_quaternion.copy()
            base_delta = laser_fan.delta_rotation_quaternion.copy()
        else:
            # Use Euler values as source of truth in Euler modes.
            base_rot = laser_fan.rotation_euler.to_quaternion()
            base_delta = laser_fan.delta_rotation_euler.to_quaternion()
        base_world = base_rot @ base_delta
        orig_rot_euler = laser_fan.rotation_euler.copy()
        orig_rot_quat = laser_fan.rotation_quaternion.copy()
        orig_delta_euler = laser_fan.delta_rotation_euler.copy()
        orig_delta_quat = laser_fan.delta_rotation_quaternion.copy()
        orig_pose = (sweep.pose_pitch, sweep.pose_roll, sweep.pose_yaw)

        csv_aggregate_path = os.path.join(output_dir, f"{sweep.base_name}_sweep.csv")
        pb_aggregate_path = os.path.join(output_dir, f"{sweep.base_name}_sweep.pb")

        skipped = 0

        try:
            for pitch, roll, yaw in poses:
                q_offset = _world_rotation_quaternion(
                    pitch,
                    roll,
                    yaw,
                    sweep.pitch_axis,
                    sweep.roll_axis,
                    sweep.yaw_axis,
                )
                if sweep.use_local_axes:
                    q_world = base_world @ q_offset @ base_world.inverted()
                else:
                    q_world = q_offset
                if sweep.use_delta_rotation:
                    q_delta = base_rot.inverted() @ q_world @ base_rot @ base_delta
                    laser_fan.rotation_quaternion = base_rot
                    laser_fan.delta_rotation_quaternion = q_delta
                    if laser_fan.rotation_mode not in {'QUATERNION', 'AXIS_ANGLE'}:
                        laser_fan.rotation_euler = base_rot.to_euler(laser_fan.rotation_mode)
                        laser_fan.delta_rotation_euler = q_delta.to_euler(laser_fan.rotation_mode)
                else:
                    q_rot = q_world @ base_rot
                    laser_fan.rotation_quaternion = q_rot
                    laser_fan.delta_rotation_quaternion = base_delta
                    if laser_fan.rotation_mode not in {'QUATERNION', 'AXIS_ANGLE'}:
                        laser_fan.rotation_euler = q_rot.to_euler(laser_fan.rotation_mode)
                        laser_fan.delta_rotation_euler = base_delta.to_euler(laser_fan.rotation_mode)
                context.view_layer.update()
                if sweep.visualize_sweep:
                    refresh_laser_visuals(laser_fan)
                    bpy.ops.wm.redraw_timer(type='DRAW_WIN_SWAP', iterations=1)
                    if sweep.visualize_delay > 0.0:
                        time.sleep(sweep.visualize_delay)

                sweep.pose_pitch = pitch
                sweep.pose_roll = roll
                sweep.pose_yaw = yaw

                points_by_label, dirs, fan_axis_world = _compute_intersection_points(
                    laser_fan,
                    mesh_obj,
                )
                total_points = sum(len(points) for points in points_by_label.values())
                if total_points == 0:
                    # Fallback to Blender operator in case context-dependent data is missing.
                    result = bpy.ops.laser_fan.compute_intersections()
                    if 'CANCELLED' not in result:
                        points_by_label = _collect_points_from_scene()
                        total_points = sum(len(points) for points in points_by_label.values())
                        if total_points > 0:
                            dirs = compute_plane_dirs(laser_fan)
                            fan_axis_local = Vector(props.fan_axis)
                            fan_axis_world = laser_fan.matrix_world.to_3x3() @ fan_axis_local
                    if total_points == 0:
                        if sweep.skip_empty:
                            skipped += 1
                            continue
                        raise RuntimeError("No intersection points found. Compute intersections first.")

                center_D = dirs[1].normalized()
                center_W = fan_axis_world.normalized()

                name = f"{sweep.base_name}P{_format_pose_value(pitch)}R{_format_pose_value(roll)}Y{_format_pose_value(yaw)}"

                if sweep.export_per_pose:
                    if sweep.export_csv:
                        csv_path = os.path.join(output_dir, f"{name}.csv")
                        _export_points_csv(csv_path, laser_fan, points_by_label, center_W, center_D)
                    if sweep.export_pb:
                        pb_path = os.path.join(output_dir, f"{name}.pb")
                        _export_points_protobuf(pb_path, laser_fan, points_by_label, pb2_module, center_W, center_D)

                if sweep.export_aggregate:
                    if sweep.export_csv:
                        _export_points_csv(csv_aggregate_path, laser_fan, points_by_label, center_W, center_D)
                    if sweep.export_pb:
                        _export_points_protobuf(pb_aggregate_path, laser_fan, points_by_label, pb2_module, center_W, center_D)
        except Exception as exc:
            laser_fan.rotation_quaternion = orig_rot_quat
            laser_fan.rotation_euler = orig_rot_euler
            laser_fan.delta_rotation_quaternion = orig_delta_quat
            laser_fan.delta_rotation_euler = orig_delta_euler
            sweep.pose_pitch, sweep.pose_roll, sweep.pose_yaw = orig_pose
            context.view_layer.update()
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}

        laser_fan.rotation_quaternion = orig_rot_quat
        laser_fan.rotation_euler = orig_rot_euler
        laser_fan.delta_rotation_quaternion = orig_delta_quat
        laser_fan.delta_rotation_euler = orig_delta_euler
        sweep.pose_pitch, sweep.pose_roll, sweep.pose_yaw = orig_pose
        context.view_layer.update()

        if skipped:
            self.report({'INFO'}, f"Pose sweep complete ({len(poses)} poses, {skipped} skipped)")
        else:
            self.report({'INFO'}, f"Pose sweep complete ({len(poses)} poses)")
        return {'FINISHED'}

class LASER_FAN_OT_clear_points(Operator):
    """Clear all intersection point markers"""
    bl_idname = "laser_fan.clear_points"
    bl_label = "Clear Points"
    bl_options = {'REGISTER', 'UNDO'}
    
    def execute(self, context):
        count = 0
        objects_to_remove = []
        for obj in bpy.data.objects:
            if obj.name.startswith("Point_"):
                objects_to_remove.append(obj)
        
        for obj in objects_to_remove:
            bpy.data.objects.remove(obj, do_unlink=True)
            count += 1
        
        self.report({'INFO'}, f"Cleared {count} points")
        return {'FINISHED'}

class LASER_FAN_OT_clear_laser_fans(Operator):
    """Clear all LaserFan/LaserStack objects and their plane visuals"""
    bl_idname = "laser_fan.clear_laser_fans"
    bl_label = "Clear Laser Objects"
    bl_options = {'REGISTER', 'UNDO'}
    
    def execute(self, context):
        laser_fans = [obj for obj in bpy.data.objects if _is_laser_fan(obj)]
        plane_children = []
        for fan in laser_fans:
            for child in fan.children:
                if child.name.startswith("Plane_"):
                    plane_children.append(child)
        
        removed = 0
        for obj in plane_children + laser_fans:
            mesh_data = getattr(obj, "data", None)
            bpy.data.objects.remove(obj, do_unlink=True)
            removed += 1
            if mesh_data and hasattr(mesh_data, "users") and mesh_data.users == 0:
                bpy.data.meshes.remove(mesh_data)
        
        if context.scene.laser_fan_active in laser_fans:
            context.scene.laser_fan_active = None
        
        self.report({'INFO'}, f"Cleared {removed} laser objects and planes")
        return {'FINISHED'}

# ============================================================
# UI PANEL
# ============================================================
class LASER_FAN_PT_main_panel(Panel):
    """Main panel for laser fan addon"""
    bl_label = "Laser Fan"
    bl_idname = "LASER_FAN_PT_main_panel"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Laser Fan"
    
    def draw(self, context):
        layout = self.layout
        obj = context.active_object
        laser_fan = _get_active_laser_fan(context, allow_write=False)
        
        # Create laser fan button
        row = layout.row(align=True)
        row.operator("laser_fan.create", text="Create Laser Fan", icon='ADD')
        row.operator("laser_stack.create", text="Create Laser Stack", icon='ADD')
        
        # Show warning if wrong object type is selected
        if obj and not _is_laser_fan(obj):
            box = layout.box()
            box.label(text="⚠ Select a Laser Fan or Laser Stack object", icon='ERROR')
            box.label(text=f"Currently selected: {obj.name}")
        
        if laser_fan:
            props = laser_fan.laser_fan_props
            
            # Show which laser fan is active
            box = layout.box()
            box.label(text=f"Active: {laser_fan.name}", icon='OUTLINER_OB_EMPTY')
            mode_label = "Laser Fan" if props.mode == "FAN" else "Laser Stack"
            box.label(text=f"Type: {mode_label}")
            
            layout.separator()
            
            # Geometry - Secondary settings
            box = layout.box()
            box.label(text="Geometry:", icon='MESH_PLANE')
            if props.mode == "FAN":
                box.prop(props, "fan_angle", slider=True)
            else:
                box.prop(props, "plane_offset", text="Plane Offset")
            box.prop(props, "plane_length")
            box.prop(props, "plane_width")
            layout.separator()

            # Intersection operations
            box = layout.box()
            box.label(text="Mesh Intersection:", icon='MOD_BOOLEAN')

            # Mesh selector
            box.prop(context.scene, "laser_fan_target_mesh", text="Target Mesh")
            box.prop(props, "raycast_length", text="Ray Length (0 = auto)")
            box.prop(props, "raycast_density")
            box.prop(props, "point_radius", text="Point Size")

            if context.scene.laser_fan_target_mesh:
                box.operator("laser_fan.compute_intersections", icon='PLAY')

                row = box.row()
                row.operator("laser_fan.export_csv", icon='EXPORT')
                row.operator("laser_fan.export_protobuf", text="Export Protobuf")
                row.operator("laser_fan.clear_points", icon='X')
                row.operator("laser_fan.clear_laser_fans", icon='TRASH')

            sweep = context.scene.laser_fan_sweep
            box = layout.box()
            box.label(text="Pose Sweep", icon='DRIVER_ROTATIONAL_DIFFERENCE')
            box.prop(sweep, "base_name")
            box.prop(sweep, "output_dir")

            row = box.row(align=True)
            row.prop(sweep, "export_csv")
            row.prop(sweep, "export_pb")

            row = box.row(align=True)
            row.prop(sweep, "export_per_pose")
            row.prop(sweep, "export_aggregate")

            box.prop(sweep, "use_delta_rotation")
            box.prop(sweep, "use_local_axes")

            box.prop(sweep, "skip_empty")

            box.prop(sweep, "visualize_sweep")

            box.prop(sweep, "visualize_delay")

            axis_label = "Axis Mapping (Local)" if sweep.use_local_axes else "Axis Mapping (World)"
            box.label(text=axis_label)
            row = box.row(align=True)
            row.prop(sweep, "pitch_axis", text="Pitch")
            row.prop(sweep, "roll_axis", text="Roll")
            row.prop(sweep, "yaw_axis", text="Yaw")

            box.label(text="Pitch (deg)")
            row = box.row(align=True)
            row.prop(sweep, "pitch_min", text="Min")
            row.prop(sweep, "pitch_max", text="Max")
            row.prop(sweep, "pitch_step", text="Step")

            box.label(text="Roll (deg)")
            row = box.row(align=True)
            row.prop(sweep, "roll_min", text="Min")
            row.prop(sweep, "roll_max", text="Max")
            row.prop(sweep, "roll_step", text="Step")

            box.label(text="Yaw (deg)")
            row = box.row(align=True)
            row.prop(sweep, "yaw_min", text="Min")
            row.prop(sweep, "yaw_max", text="Max")
            row.prop(sweep, "yaw_step", text="Step")

            box.operator("laser_fan.pose_sweep", icon='PLAY')


# ============================================================
# REGISTRATION
# ============================================================

classes = (
    LaserFanProperties,
    LaserFanSweepProperties,
    LASER_FAN_OT_create,
    LASER_STACK_OT_create,
    LASER_FAN_OT_compute_intersections,
    LASER_FAN_OT_export_csv,
    LASER_FAN_OT_export_protobuf,
    LASER_FAN_OT_pose_sweep,
    LASER_FAN_OT_clear_points,
    LASER_FAN_OT_clear_laser_fans,
    LASER_FAN_PT_main_panel,
)

def register():
    for cls in classes:
        bpy.utils.register_class(cls)

    bpy.types.Object.laser_fan_props = PointerProperty(
        type=LaserFanProperties
    )

    bpy.types.Scene.laser_fan_sweep = PointerProperty(
        type=LaserFanSweepProperties
    )

    bpy.types.Scene.laser_fan_target_mesh = PointerProperty(
        type=bpy.types.Object,
        name="Target Mesh",
        description="Mesh object to compute intersections with",
        poll=lambda self, obj: obj.type == 'MESH'
    )


    bpy.types.Scene.laser_fan_active = PointerProperty(
        type=bpy.types.Object,
        name="Active Laser Object",
        description="Currently active laser object",
        poll=lambda self, obj: _is_laser_fan(obj)
    )

def unregister():
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)

    del bpy.types.Object.laser_fan_props
    del bpy.types.Scene.laser_fan_sweep
    del bpy.types.Scene.laser_fan_target_mesh
    del bpy.types.Scene.laser_fan_active

if __name__ == "__main__":
    register()
