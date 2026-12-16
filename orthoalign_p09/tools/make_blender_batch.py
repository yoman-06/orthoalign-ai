#!/usr/bin/env python3
"""Lot optique de 24 paires Blender. Sorties RGB et pair.json pour relecture par start.py."""
from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT_DEFAULT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DEFAULT))
sys.path.insert(0, str(ROOT_DEFAULT / "tools"))
from geometry import project as gp  # noqa: E402

N_JOBS = 24
BLEND_REL = "data/SYN/OrthoAlign_C920_5000.blend"


def to_blender_mm(W_T_X: np.ndarray) -> list:
    """Translation m -> mm (unité Blender), une seule fois."""
    T = np.array(W_T_X, float).copy()
    T[:3, 3] *= 1000.0
    return T.tolist()


def build_jobs(root: Path, seed: int = 24024) -> list:
    import make_wide as mw
    cfg = {k: yaml.safe_load((root / f"config/{k}.yaml").read_text()) for k in ("frames", "mounts", "workspace", "classes")}
    cfg["frames"]["B_T_W"] = gp.as_T(cfg["frames"]["B_T_W"], "B_T_W")
    store = mw.Store(root)
    if store.bones(0) is None:
        raise FileNotFoundError(f"OBJ absents : {store.m.missing}")
    rng = np.random.default_rng(seed)
    W_T_B = gp.inv_T(cfg["frames"]["B_T_W"])
    Wg1_home = gp.as_T(cfg["mounts"]["W_T_F1_home_roll0"])           # G1 home (m)
    Wp_home = gp.as_T(cfg["mounts"]["W_T_P_home_generator"])
    jobs = []
    k = 0
    for cls in (0, 1, 2):
        for m in mw.MOUNTS:
            for gap in (100.0, 150.0):
                rpy = [float(rng.choice((0.0, 18.0, -18.0))) for _ in range(3)] if k % 2 else [0.0, 0.0, 0.0]
                t = [0.0, float(rng.choice((-20.0, 0.0, 20.0))), float(rng.choice((-15.0, 0.0, 15.0)))]
                spec = {"class_t01": cls, "class_t02": cls, "mount_deg": list(m), "gap_mm": gap,
                        "platform_delta": {"t_mm": t, "rpy_deg": rpy}}
                P = mw.poses_from_spec(spec, cfg, store)
                F1, F2, Pp = P["F1"], P["F2"], P["P"]
                r1 = math.radians(m[0])
                G1 = F1 @ gp.rx(-r1)                                     # repère de pince gauche (sans montage)
                W_F1, W_F2 = W_T_B @ F1, W_T_B @ F2
                dG1 = (W_T_B @ G1) @ gp.inv_T(Wg1_home)                  # déplacement des mors gauches (repère W, m)
                dP = (W_T_B @ Pp) @ gp.inv_T(Wp_home)                    # déplacement des mors mobiles (repère W, m)
                job = {"job_id": f"rgb{k:02d}", "class_id": cls, "mount_deg": list(m), "gap_target_mm": gap,
                       "W_T_F1_mm": to_blender_mm(W_F1), "W_T_F2_mm": to_blender_mm(W_F2),
                       "jaw_delta_left_W_mm": to_blender_mm(dG1), "jaw_delta_mobile_W_mm": to_blender_mm(dP),
                       "lighting": {"sun_energy": round(float(rng.uniform(1.5, 5.0)), 3),
                                    "sun_azimuth_deg": round(float(rng.uniform(0, 360)), 2),
                                    "sun_elevation_deg": round(float(rng.uniform(25, 70)), 2),
                                    "shadow_softness_deg": round(float(rng.uniform(0.5, 6.0)), 2),
                                    "area_energy_w": round(float(rng.uniform(0, 80)), 2)},
                       "jaw_color_rgba_beige": [0.84, 0.76, 0.60, 1.0],
                       "executable": False, "optical_only": True,
                       "mechanical_flag": mw.mech_flag(np.array(t), np.array(rpy), cfg["workspace"])}
                job["_gt"] = {"B_T_F1": F1.tolist(), "B_T_F2": F2.tolist(), "B_T_P": Pp.tolist(), "gap_x_m": P["gap_x_m"],
                              "origin_gap_m": P["origin_gap_m"], "platform_delta_t_mm": t, "platform_delta_rpy_deg": rpy}
                jobs.append(job)
                k += 1
    assert len(jobs) == N_JOBS
    return jobs


BPY_SCRIPT = r'''# Script Blender (bpy) — GÉNÉRÉ par tools/make_blender_batch.py ; non testé sans Blender.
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
'''


def emit(root: Path, out_rel: str = "data/SYN/wide/rgb", seed: int = 24024) -> dict:
    out = root / out_rel
    jobs = build_jobs(root, seed)
    (out / "gt").mkdir(parents=True, exist_ok=True)
    public = []
    for j in jobs:
        gt = j.pop("_gt")                                              # GT isolé de la spec de rendu
        (out / "gt" / f"{j['job_id']}.json").write_text(json.dumps({"job_id": j["job_id"], **gt}, indent=2, sort_keys=True, allow_nan=False) + "\n")
        frames = yaml.safe_load((root/'config/frames.yaml').read_text())
        W_T_B = gp.inv_T(gp.as_T(frames['B_T_W']))
        j['cameras'] = {name:to_blender_mm(W_T_B @ gp.as_T(frames[key]) @ np.diag([1,-1,-1,1]))
                        for name,key in [('top','design_B_T_Ct_cv'),('side','design_B_T_Cs_cv')]}
        pair = dict(schema_version="1.0",pair_id=j["job_id"],calibration_id="SYN-RGB350",status="SYN",
                    source="SYN",stable=True,pixel_domain="undistorted",
                    clock=dict(type="SIMULATED",period_ns=33333333),views={})
        f = 480/math.tan(math.radians(35.2))
        dest = out / j["job_id"]
        dest.mkdir(exist_ok=True)
        for v in ("Top","Side"):
            pair['views'][v] = dict(image=(dest/(v.lower()+'.png')).relative_to(root).as_posix(),
                size_px=[960,540],K=[[f,0,480],[0,f,270],[0,0,1]],D=[0]*5,
                B_T_C=frames['design_B_T_C'+v[0].lower()+'_cv'],camera_id=v,timestamp_ns=33333333*(len(public)+1))
        (dest/'pair.json').write_text(json.dumps(pair,indent=2))
        public.append(j)
    doc = {"schema": "m3-rgb-jobs-1.0", "seed": seed, "n_jobs": len(public), "blend": BLEND_REL, "unit_blender": "mm",
           "executable": False, "jobs": public}
    (out / "jobs.json").write_text(json.dumps(doc, indent=2, sort_keys=True, allow_nan=False) + "\n")
    (out / "blender_render_job.py").write_text(BPY_SCRIPT)
    return doc


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(ROOT_DEFAULT))
    ap.add_argument("--out", default="data/SYN/wide/rgb")
    ap.add_argument("--seed", type=int, default=24024)
    ap.add_argument("--run", action="store_true", help="lance Blender si disponible")
    a = ap.parse_args(argv)
    root = Path(a.root).resolve()
    try:
        doc = emit(root, a.out, a.seed)
    except FileNotFoundError as e:
        print(f"[blender_batch] ENTRÉES ABSENTES: {e}", file=sys.stderr)
        return 3
    print(f"[blender_batch] {doc['n_jobs']} jobs écrits dans {a.out}/ (rendu NON exécuté)")
    if a.run:
        blend = root / BLEND_REL
        exe = shutil.which("blender")
        if not exe or not blend.is_file():
            print(f"[blender_batch] Blender ou {BLEND_REL} absent : rendu réel EN ATTENTE", file=sys.stderr)
            return 3
        subprocess.run([exe, "-b", str(blend), "--python-exit-code", "1", "-P", str(root / a.out / "blender_render_job.py"), "--",
                        str(root / a.out / "jobs.json"), str(root / a.out)], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
