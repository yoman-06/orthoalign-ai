#!/usr/bin/env python3
"""M2 - Validation indépendante du rig + banc de simulation SYN.

* validate_staged : mire à 45 deg (visible des deux caméras) déplacée dans le volume,
  poses B_T_board MESURÉES (platine) -> reprojection par caméra, triangulation des
  rayons B_T_C, erreur 3D vs vérité platine, rapports hors-mire / hors-centre.
* repeatability : spread de B_T_C après >= 3 remontages + dispersion 3D induite.
* sim : génère données SYN exactes/bruitées (rendu de damier avec point de détrompage,
  distorsion) pour tester toute la chaîne. Rien ici n'est une mesure : statut SYN.
Sans mesures réelles, le verdict reste DESIGN / REAL_PENDING.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration import intrinsics as intr_mod  # noqa: E402
from calibration.rig_to_base import (REPO_ROOT, VIEWS, FaceSpec, Intrinsics, M2Error,  # noqa: E402
                                     MissingMeasurement, Rig, board_object_points, build_rig_doc,
                                     calibrate_extrinsics, design_B_T_C, detect_face_corners, dump_doc,
                                     fingerprint, inv_se3, load_doc, load_jig, load_rig, make_T,
                                     pixel_ray_B, pose_delta, rpy_to_R, triangulate_midpoint,
                                     undistort_points_px, validate_se3)

TARGETS = {"reproj_rms_px": 0.5, "err3d_p95_mm": 1.0, "repeat_mm": 1.0}   # cibles PROPOSÉES
VOLUME_M = (0.36, 0.12, 0.12)
MIRE_MARGIN_M = 0.02
OFFCENTER_R = 0.5          # rayon normalisé image au-delà duquel un point est "hors centre"
MIN_BIN_POINTS = 10


# =========================================================================== SIM
SIM_SIZE = (1920, 1080)


@dataclass
class SimCam:
    role: str
    K: np.ndarray
    D: np.ndarray
    B_T_C: np.ndarray
    size: tuple[int, int] = SIM_SIZE
    _maps: tuple | None = None

    def maps(self):
        """Carte inverse de distorsion : pixel distordu -> pixel idéal (pour remap)."""
        if self._maps is None:
            w, h = self.size
            xs, ys = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
            pts = np.stack([xs, ys], -1).reshape(-1, 1, 2).astype(np.float64)
            und = cv2.undistortPoints(pts, self.K, self.D, P=self.K).reshape(h, w, 2).astype(np.float32)
            self._maps = (und[..., 0].copy(), und[..., 1].copy())
        return self._maps


def sim_fov_intrinsics(size=SIM_SIZE, fov_h_deg=70.4, rng=None):
    """K de conception issu de config/frames.yaml optics_design (fixture, pas une mesure)."""
    w, h = size
    f = (w / 2) / math.tan(math.radians(fov_h_deg / 2))
    cx, cy = w / 2, h / 2
    if rng is not None:
        cx += rng.uniform(-6, 6); cy += rng.uniform(-6, 6); f *= 1 + rng.uniform(-0.01, 0.01)
    return np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])


def make_sim_rig(seed=0, perturb=True) -> dict[str, SimCam]:
    """Caméras vraies = conception perturbée (aléa déterministe) + distorsion plumb_bob."""
    rng = np.random.default_rng(seed)
    des = design_B_T_C()
    cams = {}
    for v in VIEWS:
        T = des[v].copy()
        if perturb:
            dR = rpy_to_R(*np.radians(rng.uniform(-0.6, 0.6, 3)))
            T = T @ make_T(dR, rng.uniform(-0.003, 0.003, 3))
        D = np.array([-0.035, 0.012, 0.0004, -0.0003, 0.0]) * (1 + rng.uniform(-0.2, 0.2))
        cams[v] = SimCam(v, sim_fov_intrinsics(rng=rng), D, validate_se3(T))
    return cams


def make_texture(outer_squares, pitch, paper_tl_local, outer_corner_local, paper_wh,
                 dot_local=None, dot_r=0.0008, ppm=16000):
    """Damier (case (0,0) noire) sur papier blanc, point noir optionnel. Retourne (tex, H_tex2local)."""
    W, H = int(round(paper_wh[0] * ppm)), int(round(paper_wh[1] * ppm))
    tex = np.full((H, W), 215, np.uint8)
    ox = int(round((outer_corner_local[0] - paper_tl_local[0]) * ppm))
    oy = int(round((outer_corner_local[1] - paper_tl_local[1]) * ppm))
    sq = int(round(pitch * ppm))
    for j in range(outer_squares[1]):
        for i in range(outer_squares[0]):
            if (i + j) % 2 == 0:
                tex[oy + j * sq: oy + (j + 1) * sq, ox + i * sq: ox + (i + 1) * sq] = 25
    if dot_local is not None:
        cx = int(round((dot_local[0] - paper_tl_local[0]) * ppm))
        cy = int(round((dot_local[1] - paper_tl_local[1]) * ppm))
        cv2.circle(tex, (cx, cy), int(round(dot_r * ppm)), 25, -1, cv2.LINE_AA)
    tex = cv2.GaussianBlur(tex, (0, 0), 2.0)
    Htl = np.array([[1 / ppm, 0, paper_tl_local[0]], [0, 1 / ppm, paper_tl_local[1]], [0, 0, 1.0]])
    return tex, Htl


def face_texture(face: FaceSpec):
    pw, ph = face.paper_wh_m
    mu = (pw - face.outer_squares[0] * face.pitch_m) / 2
    mv = (ph - face.outer_squares[1] * face.pitch_m) / 2
    return make_texture(face.outer_squares, face.pitch_m, (-mu, -mv), (0.0, 0.0), (pw, ph),
                        dot_local=face.dot_local_m)


def render(cam: SimCam, tex, Htl, C_T_plane, *, noise=0.0, blur=0.7, rng=None, ss=2, bg=110,
           distort=True, flip_mirror=False):
    """Rend un plan texturé vu par `cam` (homographie + sur-échantillonnage ss, puis distorsion)."""
    w, h = cam.size
    Hloc = cam.K @ np.column_stack([C_T_plane[:3, 0], C_T_plane[:3, 1], C_T_plane[:3, 3]])
    S = np.diag([ss, ss, 1.0])
    Hfull = S @ Hloc @ Htl
    big = cv2.warpPerspective(tex, Hfull, (w * ss, h * ss), flags=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=bg)
    img = cv2.resize(big, (w, h), interpolation=cv2.INTER_AREA)
    if distort and np.any(cam.D != 0):
        mx, my = cam.maps()
        img = cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=bg)
    if blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    if noise > 0:
        rng = rng or np.random.default_rng(0)
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    if flip_mirror:
        img = img[:, ::-1].copy()
    return img


def sim_intrinsic_views(cam: SimCam, n: int, seed: int, *, cols=9, rows=6, square=0.02, noise=1.0):
    """Vues SYN d'une mire mobile 9x6 / 20 mm (FIXTURE de test) à distances/inclinaisons variées,
    bords couverts par échantillonnage de la position du centre dans toute l'image."""
    rng = np.random.default_rng(seed)
    tex, Htl = make_texture((cols + 1, rows + 1), square, (-2 * square, -2 * square),
                            (-square, -square), ((cols + 3) * square, (rows + 3) * square))
    obj = board_object_points(cols, rows, square) - np.array([square, square, 0])
    w, h = cam.size
    out = []
    tries = 0
    while len(out) < n and tries < 5000:
        tries += 1
        z = rng.uniform(0.28, 0.6)
        R = rpy_to_R(*np.radians(rng.uniform(-35, 35, 3)))
        if len(out) % 5 == 0:   # vues proches des bords
            u0 = rng.choice([0.12, 0.88]) * w; v0 = rng.uniform(0.12, 0.88) * h
        else:
            u0, v0 = rng.uniform(0.1, 0.9) * w, rng.uniform(0.1, 0.9) * h
        ctr = np.linalg.inv(cam.K) @ np.array([u0, v0, 1.0]) * z
        mid = np.array([(cols - 1) / 2 * square, (rows - 1) / 2 * square, 0.0])
        T = make_T(R, ctr - R @ mid)
        pc = (R @ obj.T).T + T[:3, 3]
        if np.any(pc[:, 2] < 0.15):
            continue
        uv, _ = cv2.projectPoints(obj, cv2.Rodrigues(R)[0], T[:3, 3].reshape(3, 1), cam.K, cam.D)
        uv = uv.reshape(-1, 2)
        if uv[:, 0].min() < 25 or uv[:, 1].min() < 25 or uv[:, 0].max() > w - 25 or uv[:, 1].max() > h - 25:
            continue
        out.append(render(cam, tex, Htl, T, noise=noise, rng=rng))
    if len(out) < n:
        raise M2Error("génération de vues SYN : poses insuffisantes")
    return out


def sim_intrinsics(cams: dict[str, SimCam], seed=0, n_fit=30, n_hold=10, noise=1.0, model="plumb_bob5"):
    """Étalonne les intrinsics SYN de chaque caméra via intrinsics.py (images rendues -> détection)."""
    out, res_all = {}, {}
    for k, v in enumerate(VIEWS):
        cam = cams[v]
        fit = sim_intrinsic_views(cam, n_fit, seed + 10 * k, noise=noise)
        ho = sim_intrinsic_views(cam, n_hold, seed + 10 * k + 5, noise=noise)
        fc = [intr_mod.detect_view(g, 9, 6) for g in fit]
        hc = [intr_mod.detect_view(g, 9, 6) for g in ho]
        if any(c is None for c in fc + hc):
            raise M2Error("détection de la mire mobile SYN en échec")
        res = intr_mod.calibrate_intrinsics(fc, hc, cam.size, 9, 6, 0.02, model)
        doc = intr_mod.build_doc(res, role=v, camera_id=f"SYN-{v}", serial=None, size=cam.size,
                                 model=model, source="SYN", lock_readback=None,
                                 target={"cols": 9, "rows": 6, "square_m": 0.02})
        out[v] = Intrinsics(role=v, camera_id=f"SYN-{v}", size_px=cam.size, K=res["K"], D=res["D"],
                            fingerprint=doc["fingerprint"], source="SYN", doc=doc)
        res_all[v] = res
    return out, res_all


def sim_jig_images(cams, jig, *, noise=1.0, seed=0, rotate180=None, mirror=None, pitch_print=None):
    """Images SYN des deux faces du gabarit. `pitch_print` simule un pas imprimé différent du supposé."""
    rng = np.random.default_rng(seed)
    imgs = {}
    for v in VIEWS:
        face = jig.faces["top" if v == "Top" else "side"]
        if pitch_print is None:
            f2 = face
        else:   # impression à l'échelle : pas, papier et point de détrompage scalés ensemble
            k = pitch_print / face.pitch_m
            f2 = FaceSpec(**{**face.__dict__, "pitch_m": pitch_print,
                             "dot_local_m": tuple(np.array(face.dot_local_m) * k),
                             "paper_wh_m": tuple(np.array(face.paper_wh_m) * k)})
        tex, Htl = face_texture(f2)
        C_T_face = inv_se3(cams[v].B_T_C) @ jig.B_T_face("top" if v == "Top" else "side")
        if rotate180 == v:   # face posée à 180 deg dans son plan
            C_T_face = C_T_face @ make_T(np.diag([-1.0, -1.0, 1.0]),
                                         np.array([face.outer_squares[0] * f2.pitch_m,
                                                   face.outer_squares[1] * f2.pitch_m, 0.0]))
        imgs[v] = render(cams[v], tex, Htl, C_T_face, noise=noise, rng=rng, flip_mirror=(mirror == v))
    return imgs


def board45_pose(center_B, face: FaceSpec) -> np.ndarray:
    """B_T_board d'une mire à 45 deg, normale visible (0,-1,1)/sqrt2 -> vue des deux caméras."""
    s = 1 / math.sqrt(2)
    u, v, w = np.array([1, 0, 0.0]), np.array([0, -s, -s]), np.array([0, s, -s])
    R = np.column_stack([u, v, w])
    assert abs(np.linalg.det(R) - 1) < 1e-12
    half = np.array([face.outer_squares[0] * face.pitch_m / 2, face.outer_squares[1] * face.pitch_m / 2, 0])
    return make_T(R, np.asarray(center_B, float) - R @ half)


def volume_centres(nx=4, ny=3, nz=3, cx=-0.29971825926406):
    xs = np.linspace(cx - 0.14, cx + 0.14, nx)
    ys = np.linspace(-0.05, 0.05, ny)
    zs = np.linspace(-0.05, 0.05, nz)
    return [(x, y, z) for x in xs for y in ys for z in zs]


def sim_validation_shots(cams, face: FaceSpec, *, noise=1.0, seed=1, centres=None):
    rng = np.random.default_rng(seed)
    tex, Htl = face_texture(face)
    shots = []
    for k, c in enumerate(centres or volume_centres()):
        Tb = board45_pose(c, face)
        imgs = {v: render(cams[v], tex, Htl, inv_se3(cams[v].B_T_C) @ Tb, noise=noise, rng=rng)
                for v in VIEWS}
        shots.append({"name": f"shot{k:02d}", "B_T_board": Tb, "images": imgs})
    return shots


# ============================================================== VALIDATION
def _norm_radius(uv, size):
    w, h = size
    return float(math.hypot(uv[0] - w / 2, uv[1] - h / 2) / math.hypot(w / 2, h / 2))


def _stats(x):
    x = np.asarray(x, float)
    if len(x) == 0:
        return {"n": 0, "mean_mm": None, "rms_mm": None, "p95_mm": None, "max_mm": None}
    return {"n": int(len(x)), "mean_mm": float(x.mean()), "rms_mm": float(np.sqrt(np.mean(x ** 2))),
            "p95_mm": float(np.percentile(x, 95)), "max_mm": float(x.max())}


def mire_box(jig, margin=MIRE_MARGIN_M):
    pts = []
    for role, f in jig.faces.items():
        o = board_object_points(f.cols, f.rows, f.pitch_m)
        Tb = jig.B_T_face(role)
        pts.append((Tb[:3, :3] @ o.T).T + Tb[:3, 3])
    pts = np.vstack(pts)
    return pts.min(0) - margin, pts.max(0) + margin


def validate_staged(rig: Rig, intr: dict[str, Intrinsics], shots: list[dict], face: FaceSpec, jig,
                    *, raw_domain=True) -> dict:
    """Validation indépendante. Les shots portent des poses B_T_board MESURÉES (platine)."""
    obj = board_object_points(face.cols, face.rows, face.pitch_m)
    lo, hi = mire_box(jig)
    rows = []
    reproj = {v: [] for v in VIEWS}
    rejected = []
    for s in shots:
        Tb = validate_se3(s["B_T_board"], "B_T_board")
        Xtrue = (Tb[:3, :3] @ obj.T).T + Tb[:3, 3]
        uvs = {}
        try:
            for v in VIEWS:
                c, _ = detect_face_corners(s["images"][v], face)
                uvs[v] = c
        except M2Error as e:
            rejected.append({"shot": s["name"], "reason": f"{type(e).__name__}: {e}"})
            continue
        und = {}
        for v in VIEWS:
            K, D = rig.K[v], rig.D[v]
            rv, tv = cv2.Rodrigues(inv_se3(rig.B_T_C[v])[:3, :3])[0], inv_se3(rig.B_T_C[v])[:3, 3]
            p, _ = cv2.projectPoints(Xtrue.reshape(-1, 1, 3), rv, tv.reshape(3, 1), K, D)
            reproj[v].append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - uvs[v]) ** 2, axis=1)))))
            und[v] = undistort_points_px(uvs[v], K, D)
        o1, d1 = pixel_ray_B(rig.K["Top"], uv=und["Top"], B_T_C=rig.B_T_C["Top"])
        o2, d2 = pixel_ray_B(rig.K["Side"], uv=und["Side"], B_T_C=rig.B_T_C["Side"])
        X, gap = triangulate_midpoint(o1, d1, o2, d2)
        err = np.linalg.norm(X - Xtrue, axis=1) * 1e3
        for k in range(len(X)):
            inside = bool(np.all(Xtrue[k] >= lo) and np.all(Xtrue[k] <= hi))
            off = max(_norm_radius(uvs["Top"][k], rig.size_px["Top"]),
                      _norm_radius(uvs["Side"][k], rig.size_px["Side"])) > OFFCENTER_R
            rows.append({"shot": s["name"], "err_mm": float(err[k]), "gap_mm": float(gap[k] * 1e3),
                         "in_mire": inside, "off_center": off, "X_true_m": Xtrue[k].tolist()})
    e = np.array([r["err_mm"] for r in rows])
    sel = lambda f: [r["err_mm"] for r in rows if f(r)]
    P = np.array([r["X_true_m"] for r in rows]) if rows else np.zeros((0, 3))
    span = (P.max(0) - P.min(0)).tolist() if len(P) else [0, 0, 0]
    cov = [span[i] / VOLUME_M[i] for i in range(3)]
    rep = {"in_mire": _stats(sel(lambda r: r["in_mire"])), "out_of_mire": _stats(sel(lambda r: not r["in_mire"])),
           "center": _stats(sel(lambda r: not r["off_center"])), "off_center": _stats(sel(lambda r: r["off_center"])),
           "all": _stats(e)}
    rms_px = {v: (float(np.sqrt(np.mean(np.square(reproj[v])))) if reproj[v] else None) for v in VIEWS}
    checks = {
        "reproj_rms_le_0p5_each": all(r is not None and r <= TARGETS["reproj_rms_px"] for r in rms_px.values()),
        "err3d_p95_le_1mm_all": bool(rep["all"]["n"] and rep["all"]["p95_mm"] <= TARGETS["err3d_p95_mm"]),
        "err3d_p95_le_1mm_out_of_mire": bool(rep["out_of_mire"]["n"] >= MIN_BIN_POINTS
                                             and rep["out_of_mire"]["p95_mm"] <= TARGETS["err3d_p95_mm"]),
        "err3d_p95_le_1mm_off_center": bool(rep["off_center"]["n"] >= MIN_BIN_POINTS
                                            and rep["off_center"]["p95_mm"] <= TARGETS["err3d_p95_mm"]),
        "bins_populated": bool(rep["out_of_mire"]["n"] >= MIN_BIN_POINTS and rep["off_center"]["n"] >= MIN_BIN_POINTS),
        "volume_coverage_ge_0p8": bool(all(c >= 0.8 for c in cov))}
    return {"n_points": len(rows), "n_shots_used": len({r["shot"] for r in rows}), "rejected_shots": rejected,
            "reproj_rms_px": rms_px, "err3d_mm": rep, "volume_span_m": span, "volume_coverage_ratio": cov,
            "checks": checks, "all_pass": bool(all(checks.values())), "targets_proposed": TARGETS,
            "per_point": rows}


def mean_pose(Ts):
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    M = np.mean([T[:3, :3] for T in Ts], axis=0)
    U, _, Vt = np.linalg.svd(M)
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return make_T(R, t)


def repeatability(rigs: list[Rig], seed=0) -> dict:
    """Dispersion de B_T_C sur >= 3 remontages, et dispersion 3D induite sur le volume."""
    if len(rigs) < 3:
        raise M2Error("répétabilité : au moins 3 remontages requis")
    out = {"n_sessions": len(rigs), "cameras": {}}
    for v in VIEWS:
        Ts = [r.B_T_C[v] for r in rigs]
        m = mean_pose(Ts)
        d = [pose_delta(m, T) for T in Ts]
        out["cameras"][v] = {"max_dt_mm": max(x[0] for x in d) * 1e3,
                             "max_dang_deg": math.degrees(max(x[1] for x in d))}
    ref = rigs[0]
    mT = {v: mean_pose([r.B_T_C[v] for r in rigs]) for v in VIEWS}
    pts = np.array([(x, y, z) for x, y, z in volume_centres(5, 3, 3)])
    px = {}
    for v in VIEWS:
        pc = (inv_se3(mT[v])[:3, :3] @ pts.T).T + inv_se3(mT[v])[:3, 3]
        px[v] = (ref.K[v] @ (pc / pc[:, 2:3]).T).T[:, :2]
    Xs = []
    for r in rigs:
        o1, d1 = pixel_ray_B(ref.K["Top"], uv=px["Top"], B_T_C=r.B_T_C["Top"])
        o2, d2 = pixel_ray_B(ref.K["Side"], uv=px["Side"], B_T_C=r.B_T_C["Side"])
        Xs.append(triangulate_midpoint(o1, d1, o2, d2)[0])
    Xs = np.array(Xs)
    disp = np.linalg.norm(Xs - Xs.mean(0), axis=2).max() * 1e3
    out["induced_3d_max_mm"] = float(disp)
    out["target_mm"] = TARGETS["repeat_mm"]
    out["pass"] = bool(disp <= TARGETS["repeat_mm"])
    return out


# ============================================================ SIM END-TO-END
def run_sim(seed=0, noise=1.0, n_fit=30, n_hold=10, outdir: Path | None = None, remounts=3,
            ctx: dict | None = None) -> dict:
    """Chaîne complète SYN : intrinsics -> extrinsics -> validation -> répétabilité."""
    cams = make_sim_rig(seed)
    intr, intr_res = sim_intrinsics(cams, seed, n_fit, n_hold, noise)
    jig = load_jig(allow_nominal=True)
    vf = jig.faces["top"]
    shots = sim_validation_shots(cams, vf, noise=noise, seed=seed + 100)
    rigs, cals = [], []
    for k in range(remounts):
        imgs = sim_jig_images(cams, jig, noise=noise, seed=seed + 200 + k)
        cal = calibrate_extrinsics(imgs, intr, jig, source="SYN")
        doc = build_rig_doc(cal, intr, jig, "SYN")
        import tempfile, os
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "rig.yaml"; dump_doc(p, doc); rigs.append(load_rig(p)); cals.append(cal)
    val = validate_staged(rigs[0], intr, shots, vf, jig)
    if ctx is not None:
        ctx.update(cams=cams, intr=intr, jig=jig, rigs=rigs, cals=cals, shots=shots, vface=vf, val=val)
    rep = repeatability(rigs)
    truth = {v: {"dt_mm": pose_delta(cams[v].B_T_C, rigs[0].B_T_C[v])[0] * 1e3,
                 "dang_deg": math.degrees(pose_delta(cams[v].B_T_C, rigs[0].B_T_C[v])[1])} for v in VIEWS}
    intr_err = {v: {"K_fx_err_px": float(abs(intr[v].K[0, 0] - cams[v].K[0, 0])),
                    "K_c_err_px": float(np.hypot(intr[v].K[0, 2] - cams[v].K[0, 2], intr[v].K[1, 2] - cams[v].K[1, 2])),
                    "fit_rms_px": intr_res[v]["rms_px"], "holdout_rms_px": intr_res[v]["holdout"]["rms_px"],
                    "zones_holdout": intr_res[v]["holdout"]["zones"], "checks": intr_res[v]["checks"],
                    "diversity": intr_res[v]["diversity"]} for v in VIEWS}
    report = {"status": "SYN", "disclaimer": "Données simulées : aucune valeur ci-dessous n'est une mesure "
              "du banc. Elles valident le code, pas la précision réelle.", "seed": seed, "noise_gray": noise,
              "intrinsics": intr_err, "extrinsics_vs_sim_truth": truth,
              "ambiguity": {v: {"ratio": cals[0]["views"][v]["ambiguity_ratio"], "ambiguous": cals[0]["views"][v]["ambiguous"]} for v in VIEWS},
              "design_consistency": cals[0]["design_consistency"],
              "extrinsic_reproj_rms_px": {v: cals[0]["views"][v]["reproj_rms_px"] for v in VIEWS},
              "validation": {k: v for k, v in val.items() if k != "per_point"}, "repeatability": rep}
    if outdir:
        outdir.mkdir(parents=True, exist_ok=True)
        dump_doc(outdir / "sim_report.json", report, overwrite=True)
        dump_doc(outdir / "sim_validation_points.json", val["per_point"], overwrite=True)
    return report


def run_cases(ctx: dict, outdir: Path | None = None) -> dict:
    """Tableau par CAS (SYN), rejets inclus. Intrinsics exactes de la sim pour isoler l'extrinsèque.
    Sans objet pour M2 : performances par classe de fragment (M2 ne manipule aucune classe)."""
    from calibration import capture_lock as cl
    cams, jig = ctx["cams"], ctx["jig"]
    ex = {v: Intrinsics(v, f"SYN-{v}", SIM_SIZE, cams[v].K, cams[v].D, "t", "SYN") for v in VIEWS}
    rows = {}

    def calib_case(name, **kw):
        noise = kw.pop("noise", 1.0)
        swap = kw.pop("swap", False)
        try:
            imgs = sim_jig_images(cams, jig, noise=noise, seed=77, **kw)
            if swap:
                imgs = {"Top": imgs["Side"], "Side": imgs["Top"]}
            cal = calibrate_extrinsics(imgs, ex, jig, source="SYN")
            row = {"status": "ACCEPTED", "per_view": {v: {
                "dt_mm_vs_truth": pose_delta(cams[v].B_T_C, cal["views"][v]["B_T_C"])[0] * 1e3,
                "dang_deg_vs_truth": math.degrees(pose_delta(cams[v].B_T_C, cal["views"][v]["B_T_C"])[1]),
                "reproj_rms_px": cal["views"][v]["reproj_rms_px"],
                "ambiguous": cal["views"][v]["ambiguous"]} for v in VIEWS}}
            if kw.get("pitch_print"):
                import tempfile
                with tempfile.TemporaryDirectory() as d:
                    pth = Path(d) / "r.json"; dump_doc(pth, build_rig_doc(cal, ex, jig, "SYN"))
                    val = validate_staged(load_rig(pth), ex, ctx["shots"], ctx["vface"], jig)
                row["independent_validation"] = {"err3d_p95_mm": val["err3d_mm"]["all"]["p95_mm"],
                                                 "all_pass": val["all_pass"]}
                if not val["all_pass"]:
                    row["status"] = "ACCEPTED_BY_CALIBRATION_REJECTED_BY_VALIDATION"
            rows[name] = row
        except M2Error as e:
            rows[name] = {"status": "REJECTED", "reason": f"{type(e).__name__}: {e}"}

    calib_case("extrinsics_exact_noise0", noise=0.0)
    calib_case("extrinsics_noise1", noise=1.0)
    calib_case("extrinsics_noise3", noise=3.0)
    calib_case("face_rotated_180_Top", rotate180="Top")
    calib_case("face_mirrored_Top", mirror="Top")
    calib_case("cameras_swapped", swap=True)
    calib_case("wrong_pitch_10p5mm_assumed_10mm", pitch_print=0.0105)
    # --- capture (horloge simulée, images SYN)
    cfg = cl.CaptureConfig(max_dt_ns=300_000_000, max_age_ns=200_000_000, max_jump_ns=100_000_000,
                           sharpness_min=5.0, motion_max_px=0.5, stability_frames=4, purge_frames=2)
    rng = np.random.default_rng(1)
    img = cv2.GaussianBlur((rng.random((1080, 1920)) * 255).astype(np.uint8), (0, 0), 1.2)
    base = lambda t0: [cl.Frame(img.copy(), t0 + k * 33_000_000) for k in range(12)]
    now0 = 6 * 33_000_000 + 10_000_000
    def cap_case(name, tf=None, sf=None, now=now0):
        tf, sf = tf or base(0), sf or base(1_000_000)
        try:
            o = cl.acquire_pair(cl.ListSource(tf), cl.ListSource(sf), cfg, now_fn=lambda: now)
            rows[name] = {"status": "ACCEPTED", "dt_ms": abs(o["dt_ns"]) / 1e6}
        except cl.PairRejected as e:
            rows[name] = {"status": "REJECTED", "reasons": e.reasons}
    cap_case("capture_clean")
    cap_case("capture_stale_source", now=now0 + 5_000_000_000)
    s2 = base(1_000_000); s2[4] = cl.Frame(s2[4].image, s2[4].t_ns + 900_000_000); s2[5] = cl.Frame(s2[5].image, s2[5].t_ns + 900_000_000)
    cap_case("capture_time_jump", sf=s2)
    cap_case("capture_dt_2s", sf=[cl.Frame(f.image, f.t_ns + 2_000_000_000) for f in base(1_000_000)], now=now0 + 2_000_000_000)
    cap_case("capture_blur", tf=[cl.Frame(cv2.GaussianBlur(f.image, (0, 0), 12), f.t_ns) for f in base(0)])
    cap_case("capture_motion", tf=[cl.Frame(np.roll(f.image, 3 * k, axis=1), f.t_ns) for k, f in enumerate(base(0))])
    out = {"status": "SYN", "cases": rows,
           "per_class": "sans objet pour M2 (aucune classe de fragment manipulée)"}
    if outdir:
        outdir.mkdir(parents=True, exist_ok=True)
        dump_doc(outdir / "cases.json", out, overwrite=True)
    return out


# ====================================================================== CLI
PENDING = {"status": "DESIGN", "real_trials": "PENDING",
           "needs": ["jig.real.B_T_J_as_built", "jig.real.J_T_faces_as_built", "jig.real.printed_pitch",
                     "calibration/top.yaml & side.yaml (mire mobile mesurée, 25 vues + série indépendante)",
                     "platine de validation : poses B_T_board mesurées", "3 remontages"]}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("sim"); s.add_argument("--seed", type=int, default=0)
    s.add_argument("--noise", type=float, default=1.0)
    s.add_argument("--out", default=str(REPO_ROOT / "reports/M2/sim"))
    s = sub.add_parser("cases"); s.add_argument("--out", default=str(REPO_ROOT / "reports/M2/sim"))
    s = sub.add_parser("status"); s.add_argument("--jig", default=str(REPO_ROOT / "calibration/jig.yaml"))
    s = sub.add_parser("repeat"); s.add_argument("rigs", nargs="+")
    s = sub.add_parser("staged"); s.add_argument("--rig", required=True); s.add_argument("--shots", required=True)
    a = ap.parse_args(argv)
    try:
        if a.cmd == "sim":
            r = run_sim(a.seed, a.noise, outdir=Path(a.out))
            print(json.dumps({"status": r["status"], "validation_all_pass": r["validation"]["all_pass"],
                              "repeatability": r["repeatability"]["induced_3d_max_mm"]}, indent=2))
        elif a.cmd == "cases":
            ctx: dict = {}
            run_sim(0, 1.0, 25, 8, None, 3, ctx)
            r = run_cases(ctx, Path(a.out))
            for k, v in r["cases"].items():
                print(f"{k:42s} {v['status']}", v.get("reason") or v.get("reasons") or "")
        elif a.cmd == "status":
            try:
                load_jig(a.jig)
                print(json.dumps({"status": "READY_FOR_REAL_CALIBRATION"}))
            except MissingMeasurement as e:
                print(json.dumps({**PENDING, "reason": str(e)}, indent=2, ensure_ascii=False))
        elif a.cmd == "repeat":
            print(json.dumps(repeatability([load_rig(p) for p in a.rigs]), indent=2))
        elif a.cmd == "staged":
            rig = load_rig(a.rig)
            path = Path(a.shots)
            spec = load_doc(path)
            if rig.source != "REAL" or spec.get("calibration_id") != rig.calibration_id:
                raise M2Error("Référence réelle et identifiant concordant requis")
            jig = load_jig()
            face = jig.faces[spec["face"]]
            intr = {v: Intrinsics(v, rig.doc["cameras"][v]["camera_id"], rig.size_px[v],
                                  rig.K[v], rig.D[v], rig.fingerprint, "REAL") for v in VIEWS}
            shots = []
            for item in spec["shots"]:
                images = {}
                for v in VIEWS:
                    img = cv2.imread(str(path.parent / item["images"][v]), cv2.IMREAD_GRAYSCALE)
                    if img is None or img.shape[::-1] != rig.size_px[v]:
                        raise M2Error(f"Image absente ou taille incorrecte {v}")
                    images[v] = img
                shots.append(dict(name=item["name"], images=images, B_T_board=item["B_T_board"]))
            if not shots or len(set(s["name"] for s in shots)) != len(shots):
                raise M2Error("Série vide ou noms dupliqués")
            r = validate_staged(rig, intr, shots, face, jig)
            r.update(calibration_id=rig.calibration_id, fingerprint=rig.fingerprint)
            dump_doc(path.with_suffix(".report.json"), r, overwrite=True)
            print(json.dumps({"all_pass": bool(r["all_pass"]), "n_points": r["n_points"]}))
            return 0 if r["all_pass"] else 2
    except (M2Error, OSError, TypeError, KeyError, ValueError) as e:
        print(f"REFUS: {type(e).__name__}: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
