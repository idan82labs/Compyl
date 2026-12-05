"""Pose a figure in Blender (the .blend made by the track's bridge) and write the deformed vertices.

    python -I blender_pose.py <fig.blend> <poses.json> <out.json>

Each pose rotation is given in armature space about the bone's rest head (see poses.py); it is
converted to the pose bone's local rotation as rest⁻¹ · R · rest with Blender's own rest matrix,
so Blender composes the chain itself. Vertices come from the evaluated (deformed) mesh in the
armature's space; the Armature modifier settings are left as the bridge made them.
"""
import json
import sys

import bpy
from mathutils import Quaternion, Vector


def main():
    blend, poses_path, out_path = sys.argv[1:4]
    bpy.ops.wm.open_mainfile(filepath=blend)
    mesh = bpy.data.objects["fig"]
    arm = bpy.data.objects["fig_rig"]
    mod = [m for m in mesh.modifiers if m.type == "ARMATURE"][0]
    info = {"preserve_volume": mod.use_deform_preserve_volume,
            "mesh_world_identity": [list(r) for r in mesh.matrix_world],
            "arm_world_identity": [list(r) for r in arm.matrix_world]}
    poses = json.load(open(poses_path))
    out = {"info": info}
    for name, bones in poses.items():
        for pb in arm.pose.bones:
            pb.rotation_mode = "QUATERNION"
            pb.rotation_quaternion = Quaternion((1, 0, 0, 0))
            pb.location = Vector((0, 0, 0))
        for bn, (ax, ay, az, deg) in bones.items():
            pb = arm.pose.bones[bn]
            rest = pb.bone.matrix_local.to_quaternion()
            R = Quaternion(Vector((ax, ay, az)).normalized(), deg * 3.141592653589793 / 180.0)
            pb.rotation_quaternion = rest.inverted() @ R @ rest
        dg = bpy.context.evaluated_depsgraph_get()
        dg.update()
        ev = mesh.evaluated_get(dg)
        m = ev.to_mesh()
        mw = mesh.matrix_world
        out[name] = [list(mw @ v.co) for v in m.vertices]
        ev.to_mesh_clear()
    json.dump(out, open(out_path, "w"))


if __name__ == "__main__":
    main()
