# Script Blender (bpy) — GÉNÉRÉ par tools/make_blender_batch.py ; non testé sans Blender.
# Usage : blender -b data/SYN/OrthoAlign_C920_5000.blend -P blender_render_job.py -- jobs.json out_dir [bone_names] [cam_names]
import sys, json, math, bpy
from mathutils import Matrix
argv = sys.argv[sys.argv.index("--") + 1:]
jobs = json.load(open(argv[0]))["jobs"]
out_dir = argv[1]
from pathlib import Path
classes = ("Transversale", "Oblique", "Chevron")
scene = bpy.context.scene
scene.render.image_settings.file_format = "PNG"
scene.render.resolution_x, scene.render.resolution_y = 960,540
scene.render.resolution_percentage = 100
if scene.render.engine == 'CYCLES':
    scene.cycles.samples = 4
cams = (argv[3] if len(argv) > 3 else "Cam_Top,Cam_Side").split(",")
LEFT = ["Banc.040", "Banc.041"]
MOBILE = ["Pince_mobile_A", "Pince_mobile_B"]
need = LEFT + MOBILE + cams + [r+"_"+c for r in ("T01","T02") for c in classes]
missing = [n for n in need if n not in bpy.data.objects]
if missing:
    raise SystemExit("objets absents du .blend : %s" % missing)
rest = {n: bpy.data.objects[n].matrix_world.copy() for n in LEFT + MOBILE}     # coordonnées monde au repos
def mat(rows): return Matrix([list(r) for r in rows])
def beige(obj, rgba):
    m = bpy.data.materials.new("beige_" + obj.name); m.use_nodes = True
    m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = rgba
    obj.data.materials.clear(); obj.data.materials.append(m)
for j in jobs:
    bones = [role+"_"+classes[j["class_id"]] for role in ("T01","T02")]
    for o in scene.objects:
        if o.name.startswith(("T01_","T02_")):
            o.hide_render = o.hide_viewport = o.name not in bones
    bpy.data.objects[bones[0]].matrix_world = mat(j["W_T_F1_mm"])
    bpy.data.objects[bones[1]].matrix_world = mat(j["W_T_F2_mm"])
    for n in LEFT:   bpy.data.objects[n].matrix_world = mat(j["jaw_delta_left_W_mm"]) @ rest[n]      # les mors suivent F1
    for n in MOBILE: bpy.data.objects[n].matrix_world = mat(j["jaw_delta_mobile_W_mm"]) @ rest[n]    # les mors suivent P
    for n in LEFT + MOBILE: beige(bpy.data.objects[n], j["jaw_color_rgba_beige"])
    L = j["lighting"]
    sun = next((o for o in bpy.data.objects if o.type == "LIGHT" and o.data.type == "SUN"), None)
    if sun is None:
        d = bpy.data.lights.new("sun_m3", "SUN"); sun = bpy.data.objects.new("sun_m3", d); bpy.context.scene.collection.objects.link(sun)
    sun.data.energy = L["sun_energy"]; sun.data.angle = math.radians(L["shadow_softness_deg"])
    sun.rotation_euler = (math.radians(90 - L["sun_elevation_deg"]), 0, math.radians(L["sun_azimuth_deg"]))
    for c, name in zip(cams, ("top", "side")):
        camera = bpy.data.objects[c]
        camera.matrix_world = mat(j['cameras'][name])
        camera.data.sensor_fit = 'HORIZONTAL'
        camera.data.lens = camera.data.sensor_width / (2*math.tan(math.radians(35.2)))
        if bpy.app.background:
            scene.render.engine = 'CYCLES' 
        bpy.context.scene.camera = bpy.data.objects[c]
        bpy.context.scene.render.filepath = "%s/%s/%s.png" % (out_dir, j["job_id"], name)
        bpy.ops.render.render(write_still=True)
