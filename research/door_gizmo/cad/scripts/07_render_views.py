# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Oblique renders of the door handle region (Blender, headless).

Run after 05_export_region.py:
  blender -b --python research/door_gizmo/cad/scripts/07_render_views.py
Reads cad/work/mesh/<group>.stl (door_link frame, mm) and writes
cad/reference/view_outer_oblique.png, view_outer_closeup_top.png,
view_inner_oblique.png and view_inner_closeup_top.png.
"""

import math
import os

import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
MESH = os.path.join(CAD, "work", "mesh")
REF = os.path.join(CAD, "reference")

COLORS = {  # RGBA
  "pane": (0.62, 0.83, 0.94, 0.35),
  "strip": (0.30, 0.32, 0.35, 1.0),
  "pad": (0.95, 0.55, 0.05, 1.0),
  "seal": (0.08, 0.08, 0.08, 1.0),
  "magnet_holder": (0.30, 0.69, 0.31, 1.0),
  "frame": (0.85, 0.78, 0.64, 1.0),
  "frame_plexi": (0.80, 0.90, 0.97, 0.4),
  "screw": (0.55, 0.27, 0.68, 1.0),
  "hinge": (0.95, 0.45, 0.20, 1.0),
}

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
objs = {}
for g, rgba in COLORS.items():
  path = os.path.join(MESH, g + ".stl")
  if not os.path.exists(path):
    continue
  bpy.ops.wm.stl_import(filepath=path, forward_axis="Y", up_axis="Z")
  o = bpy.context.selected_objects[0]
  o.name = g
  mat = bpy.data.materials.new(g)
  mat.use_nodes = True
  bsdf = mat.node_tree.nodes.get("Principled BSDF")
  bsdf.inputs["Base Color"].default_value = rgba
  bsdf.inputs["Roughness"].default_value = 0.6
  if rgba[3] < 1.0:
    bsdf.inputs["Alpha"].default_value = rgba[3]
  if g == "strip":
    bsdf.inputs["Metallic"].default_value = 0.6
  o.data.materials.append(mat)
  objs[g] = o

world = bpy.data.worlds.new("w")
scene.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (
  0.9,
  0.9,
  0.92,
  1,
)
world.node_tree.nodes["Background"].inputs[1].default_value = 0.45
sun = bpy.data.lights.new("sun", "SUN")
sun.energy = 4.0
so = bpy.data.objects.new("sun", sun)
so.rotation_euler = (math.radians(50), math.radians(10), math.radians(200))
scene.collection.objects.link(so)

cam_data = bpy.data.cameras.new("cam")
cam_data.clip_start = 1.0
cam_data.clip_end = 5000.0
cam = bpy.data.objects.new("cam", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam
scene.render.engine = "CYCLES"
scene.cycles.device = "CPU"
scene.cycles.samples = 48
scene.render.film_transparent = False
scene.render.resolution_x = 1600
scene.render.resolution_y = 1200
scene.view_settings.view_transform = "Standard"


def look(cam_pos, target, lens=50.0):
  cam.location = Vector(cam_pos)
  d = Vector(target) - Vector(cam_pos)
  cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
  cam_data.lens = lens


def render(name, cam_pos, target, lens, hide=()):
  for g, o in objs.items():
    o.hide_render = g in hide
  look(cam_pos, target, lens)
  scene.render.filepath = os.path.join(REF, name)
  bpy.ops.render.render(write_still=True)
  print("wrote", name)


# Outer oblique: from the front-right (the user's side, +y), above.
render("view_outer_oblique.png", (-720, 640, 520), (-345, 5, 20), 38)
render("view_outer_closeup_top.png", (-470, 150, 330), (-350, 8, 215), 40)
# Inner oblique: from inside the printer (-y), frame hidden, showing the
# strip's inner leg, its notches, holes and adhesive pads, and the magnet
# holders (green) the leg faces.
render(
  "view_inner_oblique.png",
  (-80, -620, 380),
  (-350, 2, 20),
  40,
  hide=("frame", "frame_plexi", "screw"),
)
render(
  "view_inner_closeup_top.png",
  (-280, -140, 260),
  (-350, 2, 175),
  35,
  hide=("frame", "frame_plexi"),
)
