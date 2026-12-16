#!/usr/bin/env python3
"""M4 - Admissibilité : cinématique des 6 bielles, trajectoire entière, portes d'estimation,
observabilité, garde de boucle fermée, fabrication de result.json / command.json.

Les commandes restent des PROPOSITIONS HORS LIGNE : physical_emission_allowed est toujours faux,
motion_enabled=false (config/limits.yaml) force HOLD pour toute émission physique.
Chaque champ réel null interdit sa fonction ; les fixtures SIM (allow_sim) sont étiquetées.
Aucun écrêtage servo isolé : une seule voie hors limite invalide TOUTE la trajectoire.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration.rig_to_base import (REPO_ROOT, SCHEMA_VERSION, M2Error, MissingMeasurement,  # noqa: E402
                                     dump_doc, inv_se3, load_doc, make_T, validate_se3)
from control.targets import log_so3  # noqa: E402

SERVOS = ("S0", "S1", "S2", "S3", "S4", "S5")


# ------------------------------------------------------------------- limites
@dataclass
class Limits:
    horn_max_deg: float            # |delta cor| autour de l'ancrage 90 deg : soft [47,133] => 43
    max_abs_ratio: float           # |cos| max de la branche (singularité)
    rod_len_tol_m: float
    max_condition: float | None    # conditionnement : voir note
    rod_rod_min_m: float
    keepout_boxes_B: list          # boîtes d'exclusion (P08/carters) en B : [[xmin,ymin,zmin],[xmax,...]]
    mapping: dict                  # servo -> indice de jambe
    motion_enabled: bool
    source: str                    # "REAL" | "SIM_FIXTURE"
    s7_commissioned: bool
    carriage_range_m: tuple | None
    notes: list = field(default_factory=list)


def load_limits(*, allow_sim: bool = False, keepout_boxes=None) -> Limits:
    L = load_doc(REPO_ROOT / "config" / "limits.yaml")
    car = load_doc(REPO_ROOT / "config" / "carriage.yaml")
    real = L["real"]
    soft = L["fw_pwm"]["soft_deg"]
    anchor = L["fw_pwm"]["calibration_anchor_deg"][1]
    horn = min(anchor - soft[0], soft[1] - anchor)                 # 43 deg
    mapping = {m["servo"]: m["blender_leg_by_geometric_correspondence"] for m in L["mapping"] if m["servo"] != "S7"}
    nulls = [k for k in ("collision_limits", "measured_home_us_polarities_and_stops", "physical_channel_order")
             if real.get(k) is None]
    if nulls and not allow_sim:
        raise MissingMeasurement("limits.real." + ", ".join(nulls) + " = null : admissibilité physique interdite")
    s7 = real.get("physical_channel_order") is not None and car["real"].get("S7_channel_verified") is True and car["real"].get("S7_us_to_x_table_both_directions") is not None
    cr = None
    if car["real"].get("x_min_m") is not None and car["real"].get("x_max_m") is not None:
        cr = (car["real"]["x_min_m"], car["real"]["x_max_m"])
    elif allow_sim:
        dx = car["P04_full_support_geometric_dx_only_mm"]
        cr = (dx[0] * 1e-3, dx[1] * 1e-3)                          # base CAD, SIM seulement
    return Limits(horn_max_deg=float(horn), max_abs_ratio=L["fw_ik_mm_deg"]["max_abs_ratio"],
                  rod_len_tol_m=L["fw_ik_mm_deg"]["max_rod_length_error_mm"] * 1e-3,
                  max_condition=L["fw_ik_mm_deg"]["max_condition_F"],
                  rod_rod_min_m=0.003 if nulls else 0.003,       # FIXTURE SIM (diamètre de bielle inconnu)
                  keepout_boxes_B=keepout_boxes or [], mapping=mapping,
                  motion_enabled=bool(L["motion_enabled"]), source="SIM_FIXTURE" if nulls else "REAL",
                  s7_commissioned=bool(s7), carriage_range_m=cr,
                  notes=["sim: polarités = +1, zéro servo = home générateur"] if nulls else [])


# ------------------------------------------------------------ cinématique
def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class Stewart:
    """Cinématique inverse géométrique à partir des lignes de jambes du générateur
    (assets/mesh_frames.yaml : centre d'arbre, axe unitaire, rotule palonnier home, rotule plateforme home).
    Chaque servo : rotation d'angle theta (delta par rapport au home) autour de l'axe ; bielle de longueur fixe."""

    def __init__(self):
        mf = load_doc(REPO_ROOT / "assets" / "mesh_frames.yaml")
        fr = load_doc(REPO_ROOT / "config" / "frames.yaml")
        B_T_W = validate_se3(fr["B_T_W"], "B_T_W")
        self.B_T_P_home = validate_se3(fr["CAD_B_T_P_home"], "B_T_P_home")      # base CAD : SIM
        rows = np.array(mf["generator_leg_rows_W_mm_axis_unit"], float)         # 6 x 4 x 3
        mm = 1e-3
        R, t = B_T_W[:3, :3], B_T_W[:3, 3]
        self.c = np.array([R @ (r[0] * mm) + t for r in rows])
        self.a = np.array([R @ r[1] for r in rows])
        self.h0 = np.array([R @ (r[2] * mm) + t for r in rows])
        p0 = np.array([R @ (r[3] * mm) + t for r in rows])
        self.pl = (inv_se3(self.B_T_P_home)[:3, :3] @ p0.T).T + inv_se3(self.B_T_P_home)[:3, 3]   # dans P
        self.rod = np.linalg.norm(self.h0 - p0, axis=1)
        self.u = self.h0 - self.c

    def platform_balls(self, B_T_P: np.ndarray) -> np.ndarray:
        return (B_T_P[:3, :3] @ self.pl.T).T + B_T_P[:3, 3]

    def horn_point(self, i: int, theta: float) -> np.ndarray:
        a, u = self.a[i], self.u[i]
        upar = a * (a @ u)
        uperp = u - upar
        return self.c[i] + upar + math.cos(theta) * uperp + math.sin(theta) * np.cross(a, uperp)

    def ik(self, B_T_P: np.ndarray) -> dict:
        """theta[i] (rad), ratio[i]=gamma/R, erreur de longueur. Branche la plus proche du home."""
        pb = self.platform_balls(B_T_P)
        th, ratio, err, reach = np.zeros(6), np.zeros(6), np.zeros(6), True
        for i in range(6):
            a, u = self.a[i], self.u[i]
            upar = a * (a @ u)
            uperp = u - upar
            d = pb[i] - self.c[i]
            al, be = 2 * d @ uperp, 2 * d @ np.cross(a, uperp)
            ga = d @ d + u @ u - 2 * d @ upar - self.rod[i] ** 2
            Rr = math.hypot(al, be)
            if Rr < 1e-12 or abs(ga) > Rr:
                reach = False
                ratio[i] = float("inf")
                th[i] = float("nan")
                continue
            ratio[i] = ga / Rr
            base = math.atan2(be, al)
            cands = [wrap(base + s * math.acos(ratio[i])) for s in (1, -1)]
            th[i] = min(cands, key=abs)
            err[i] = np.linalg.norm(self.horn_point(i, th[i]) - pb[i]) - self.rod[i]
        return {"theta": th, "ratio": ratio, "rod_err": err, "reachable": reach}

    def rods(self, theta: np.ndarray, B_T_P: np.ndarray):
        pb = self.platform_balls(B_T_P)
        return [(self.horn_point(i, theta[i]), pb[i]) for i in range(6)]

    def jacobian_condition(self, B_T_P: np.ndarray, th0: np.ndarray) -> float:
        """Conditionnement du jacobien dtheta/dpose normalisé (1 mm, 1 deg). Interprétation de
        max_condition_F à confirmer (unités non documentées) : rapporté, gating seulement si demandé."""
        J = np.zeros((6, 6))
        eps_t, eps_r = 1e-4, 1e-3
        for k in range(6):
            dT = np.eye(4)
            if k < 3:
                dT[k, 3] = eps_t
            else:
                w = np.zeros(3); w[k - 3] = eps_r
                dT[:3, :3] = _exp(w)
            r = self.ik(dT @ B_T_P if k >= 3 else dT @ B_T_P)
            if not r["reachable"]:
                return float("inf")
            J[:, k] = (r["theta"] - th0) / (eps_t if k < 3 else eps_r)
        S = np.diag([1e-3] * 3 + [math.radians(1)] * 3)
        s = np.linalg.svd(J @ S, compute_uv=False)
        return float(s[0] / s[-1]) if s[-1] > 0 else float("inf")


def _exp(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def seg_seg_dist(p1, q1, p2, q2) -> float:
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    b, c = d1 @ d2, d1 @ r
    den = a * e - b * b
    s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-14 else 0.0
    t = (b * s + f) / e
    if t < 0:
        t, s = 0.0, np.clip(-c / a, 0, 1)
    elif t > 1:
        t, s = 1.0, np.clip((b - c) / a, 0, 1)
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def seg_box_hit(p, q, box) -> bool:
    """Intersection exacte segment / boîte alignée (méthode des dalles)."""
    lo, hi = np.array(box[0], float), np.array(box[1], float)
    d = q - p
    t0, t1 = 0.0, 1.0
    for k in range(3):
        if abs(d[k]) < 1e-15:
            if p[k] < lo[k] or p[k] > hi[k]:
                return False
        else:
            a, b = (lo[k] - p[k]) / d[k], (hi[k] - p[k]) / d[k]
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
            if t0 > t1:
                return False
    return True


# ----------------------------------------------------- convention firmware
def pose_to_firmware(B_T_P: np.ndarray, B_T_P_home: np.ndarray) -> dict:
    """Pose cible absolue -> commande dans la convention du firmware, RELATIVE AU HOME.
    pose_basis : tr=[hauteur()-X,-Y,Z], R=Rz(yaw)Ry(-pitch)Rx(-roll). HYPOTHÈSE à confirmer sur banc
    (limits.real.measured_home...) : axes firmware alignés sur B => X=-dx, Y=-dy, Z=dz,
    roll=-rx, pitch=-ry, yaw=+rz."""
    D = inv_se3(B_T_P_home) @ B_T_P
    dt = D[:3, 3]
    from scipy.spatial.transform import Rotation
    w = Rotation.from_matrix(D[:3,:3]).as_euler("xyz")
    return {"X_m": -dt[0], "Y_m": -dt[1], "Z_m": dt[2], "roll_rad": -w[0], "pitch_rad": -w[1], "yaw_rad": w[2]}


def firmware_to_pose(cmd: dict, B_T_P_home: np.ndarray) -> np.ndarray:
    w = np.array([-cmd["roll_rad"], -cmd["pitch_rad"], cmd["yaw_rad"]])
    from calibration.rig_to_base import rpy_to_R
    D = make_T(rpy_to_R(*w), [-cmd["X_m"], -cmd["Y_m"], cmd["Z_m"]])
    return B_T_P_home @ D


# ------------------------------------------------------------ vérifications
def require_home(allow_sim: bool, stew: Stewart) -> np.ndarray:
    real = load_doc(REPO_ROOT / "config" / "frames.yaml")["real"]["P_home_measured"]
    if real is not None:
        return validate_se3(real, "P_home_measured")
    if not allow_sim:
        raise MissingMeasurement("frames.real.P_home_measured = null : comparaison à la cible absolue interdite")
    return stew.B_T_P_home


def check_pose(stew: Stewart, lim: Limits, B_T_P: np.ndarray, *, gate_condition: bool = False) -> dict:
    """Le conditionnement (7 IK) n'est calculé que si gate_condition : coûteux sur une trajectoire."""
    ik = stew.ik(B_T_P)
    reasons = []
    margin = float("inf")
    if not ik["reachable"]:
        return {"feasible": False, "reasons": ["IK : pose hors atteignable (|gamma|>R)"], "margin": -1.0,
                "horn_deg": None, "ratio": None}
    horn = np.degrees(ik["theta"])
    for s in SERVOS:
        i = lim.mapping[s]
        m = (lim.horn_max_deg - abs(horn[i])) / lim.horn_max_deg
        margin = min(margin, m)
        if abs(horn[i]) > lim.horn_max_deg:
            reasons.append(f"{s}: delta palonnier {horn[i]:.1f} deg > {lim.horn_max_deg:.0f}")
    mr = (lim.max_abs_ratio - np.abs(ik["ratio"]).max()) / lim.max_abs_ratio
    margin = min(margin, mr)
    if np.abs(ik["ratio"]).max() > lim.max_abs_ratio:
        reasons.append(f"singularité : |ratio| {np.abs(ik['ratio']).max():.3f} > {lim.max_abs_ratio}")
    if np.abs(ik["rod_err"]).max() > lim.rod_len_tol_m:
        reasons.append("erreur de longueur de bielle hors tolérance")
    rods = stew.rods(ik["theta"], B_T_P)
    dmin = min(seg_seg_dist(*rods[i], *rods[j]) for i in range(6) for j in range(i + 1, 6))
    if dmin < lim.rod_rod_min_m:
        reasons.append(f"collision bielle-bielle : {dmin * 1e3:.2f} mm < {lim.rod_rod_min_m * 1e3:.1f} mm")
    margin = min(margin, (dmin - lim.rod_rod_min_m) / 0.01)
    for k, box in enumerate(lim.keepout_boxes_B):
        for i, (p, q) in enumerate(rods):
            if seg_box_hit(p, q, box):
                reasons.append(f"collision zone d'exclusion {k} (P08/carter) : bielle {i}")
                margin = min(margin, -1.0)
                break
    cond = stew.jacobian_condition(B_T_P, ik["theta"]) if gate_condition else None
    if gate_condition and lim.max_condition is not None and cond > lim.max_condition:
        reasons.append(f"conditionnement {cond:.1f} > {lim.max_condition}")
    return {"feasible": not reasons, "reasons": reasons, "margin": float(margin),
            "horn_deg": {s: float(horn[lim.mapping[s]]) for s in SERVOS},
            "ratio_max": float(np.abs(ik["ratio"]).max()), "rod_rod_min_mm": dmin * 1e3, "condition": cond}


def interp_pose(Ta: np.ndarray, Tb: np.ndarray, s: float) -> np.ndarray:
    D = inv_se3(Ta) @ Tb
    return Ta @ make_T(_exp(s * log_so3(D[:3, :3])), s * D[:3, 3])


def check_trajectory(stew: Stewart, lim: Limits, P_from: np.ndarray, P_to: np.ndarray, n: int = 40) -> dict:
    """Valide la trajectoire ENTIÈRE (pas seulement la cible) : limites couplées, singularités, collisions."""
    worst, bad = float("inf"), []
    for k in range(n + 1):
        r = check_pose(stew, lim, interp_pose(P_from, P_to, k / n))
        worst = min(worst, r["margin"])
        if not r["feasible"]:
            bad.append({"step": k, "reasons": r["reasons"]})
            break                                         # un pas invalide invalide tout : pas d'écrêtage
    return {"feasible": not bad, "n_steps": n, "worst_margin": worst, "first_violation": bad[0] if bad else None}


def channel_order_check(physical_order) -> list[str]:
    """Ordre de canaux mesuré vs limits.yaml : toute permutation (ex. S2/S3) => HOLD."""
    L = load_doc(REPO_ROOT / "config" / "limits.yaml")
    ref = {m["servo"]: m["channel"] for m in L["mapping"] if m["servo"] != "S7"}
    if physical_order is None:
        return ["limits.real.physical_channel_order = null : ordre des canaux non vérifié"]
    return [f"{s}: canal mesuré {physical_order.get(s)} != {c}" for s, c in ref.items() if physical_order.get(s) != c]


# ------------------------------------------------------ portes d'estimation
@dataclass
class Gates:
    """Seuils PROPOSÉS (non mesurés) ; chaque dépassement est documenté dans reason."""
    residual_px_max: float = 3.0
    iou_min: float = 0.6
    visibility_min: float = 0.5
    cond_norm_max: float = 1e3
    rank_min: int = 6
    stability_mm_max: float = 1.0
    stability_deg_max: float = 1.0
    score_gap_min: float = 0.05
    scales: tuple = (1e-3, 1e-3, 1e-3, math.radians(1), math.radians(1), math.radians(1))


def observability(H: np.ndarray, gates: Gates, roll_axis_index: int = 3) -> dict:
    """H : hessien 6x6 de F2 (ordre trans xyz, rot xyz dans F2). Variables normalisées (1 mm, 1 deg).
    Retourne rang, conditionnement, direction la plus faible, roll_discernible."""
    H = np.asarray(H, float)
    if H.shape != (6, 6) or not np.all(np.isfinite(H)):
        raise M2Error("hessien 6x6 fini requis")
    S = np.diag(np.array(gates.scales))        # hessien par rapport aux variables normalisées x/scale
    Hn = S @ H @ S
    Hn = (Hn + Hn.T) / 2
    w, V = np.linalg.eigh(Hn)
    wmax = max(w[-1], 1e-30)
    rank = int(np.sum(w > 1e-6 * wmax))
    cond = float(wmax / w[0]) if w[0] > 0 else float("inf")
    weak = V[:, 0]
    roll_content = float(abs(weak[roll_axis_index]))
    roll_ok = not (w[0] <= 1e-6 * wmax and roll_content > 0.7)
    return {"rank": rank, "condition": cond if math.isfinite(cond) else None, "weakest_eig": float(w[0]),
            "weakest_dir": weak.tolist(), "roll_discernible": bool(roll_ok)}


def gate_estimate(est: dict, gates: Gates, *, independent_roll_constraint: bool = False) -> list[str]:
    """est : residual_px{4 vues}, iou_by_view, visibility, H (6x6), stability{mm,deg}, score_gap,
    stale (bool), class_ok (bool). Retourne la liste des motifs de rejet (vide = admis)."""
    r = []
    if est.get("stale"):
        r.append("données périmées")
    if not est.get("class_ok", True):
        r.append("classes incompatibles entre vues/branches")
    for k, v in (est.get("residual_px") or {}).items():
        if v is None:
            r.append(f"résidu {k} indisponible")
        elif v > gates.residual_px_max:
            r.append(f"résidu de contour {k} {v:.2f} px > {gates.residual_px_max}")
    for k, v in (est.get("iou_by_view") or {}).items():
        if v < gates.iou_min:
            r.append(f"IoU {k} {v:.2f} < {gates.iou_min}")
    for k, v in (est.get("visibility") or {}).items():
        if v < gates.visibility_min:
            r.append(f"visibilité {k} {v:.2f} < {gates.visibility_min} (occlusion)")
    if est.get("H") is None:
        r.append("observabilité non fournie")
    else:
        ob = observability(est["H"], gates)
        if ob["rank"] < gates.rank_min:
            r.append(f"rang {ob['rank']} < {gates.rank_min}")
        if ob["condition"] is None or ob["condition"] > gates.cond_norm_max:
            r.append(f"conditionnement normalisé {ob['condition']} > {gates.cond_norm_max}")
        if not ob["roll_discernible"] and not independent_roll_constraint:
            r.append("roll indiscernible sans contrainte de montage indépendante mesurée")
    st = est.get("stability") or {}
    if st.get("mm", 0) > gates.stability_mm_max or st.get("deg", 0) > gates.stability_deg_max:
        r.append("estimation instable entre itérations")
    if est.get("score_gap") is not None and est["score_gap"] < gates.score_gap_min:
        r.append(f"écart de score entre branches {est['score_gap']:.3f} < {gates.score_gap_min}")
    return r


# --------------------------------------------------- boucle fermée (garde)
@dataclass
class ClosedLoopGuard:
    """Après chaque mouvement autorisé : arrêt, observation NEUVE, nouvelle estimation ;
    limite d'itérations ; arrêt sur non-progrès."""
    max_iter: int = 5
    min_progress: float = 0.2          # réduction relative minimale de l'erreur (norme normalisée)
    ttl_ns: int = 2_000_000_000
    sequence: int = 0
    iteration: int = 0
    last_err: float | None = None
    last_motion_end_ns: int | None = None
    last_action: str | None = None
    done: bool = False

    def next_sequence(self) -> int:
        self.sequence += 1
        return self.sequence

    def begin(self, obs_ts_ns: int, err_norm: float, tol: float) -> str | None:
        """None = on peut proposer ; sinon motif de HOLD / 'DONE'."""
        if self.last_motion_end_ns is not None and obs_ts_ns <= self.last_motion_end_ns:
            return "observation non neuve : antérieure à la fin du dernier mouvement"
        if err_norm <= tol:
            self.done = True
            return "DONE"
        if self.iteration >= self.max_iter:
            return f"limite d'itérations ({self.max_iter}) atteinte"
        if (self.last_action != "CARRIAGE_X" and self.last_err is not None
                and err_norm > (1 - self.min_progress) * self.last_err):
            return f"non-progrès : erreur {err_norm:.4g} vs {self.last_err:.4g}"
        self.last_err = err_norm
        self.iteration += 1
        return None

    def motion_done(self, t_ns: int):
        self.last_motion_end_ns = t_ns


# -------------------------------------------------------- command / result
def hold_command(pair_id, cal_id, source, seq, now_ns, reason, ttl_ns=2_000_000_000, advisory=None) -> dict:
    return {"schema_version": SCHEMA_VERSION, "pair_id": pair_id, "calibration_id": cal_id, "status": "HOLD",
            "source": source, "sequence": int(seq), "frame": "B", "units": ["m", "rad"], "action": "HOLD",
            "target": None, "expires_ns": int(now_ns + ttl_ns), "admissible": False, "reason": reason,
            "physical_emission_allowed": False, "advisory": advisory}


def build_command(*, pair_id, cal_id, source, seq, now_ns, ttl_ns, action, target, reason, advisory=None,
                  expired_check_ns: int | None = None, lim: Limits | None = None, force_hold: str | None = None) -> dict:
    """Fabrique command.json. Tout défaut/expiration/motion_enabled=false => HOLD pour émission physique."""
    if force_hold:
        return hold_command(pair_id, cal_id, source, seq, now_ns, force_hold, ttl_ns, advisory)
    if expired_check_ns is not None and expired_check_ns >= now_ns + ttl_ns:
        return hold_command(pair_id, cal_id, source, seq, now_ns, "commande expirée", ttl_ns, advisory)
    if action == "HOLD":
        return hold_command(pair_id, cal_id, source, seq, now_ns, reason, ttl_ns, advisory)
    d = {"schema_version": SCHEMA_VERSION, "pair_id": pair_id, "calibration_id": cal_id,
         "status": "SYN" if source == "SYN" else "PROPOSAL", "source": source, "sequence": int(seq),
         "frame": "B", "units": ["m", "rad"], "action": action, "target": target,
         "expires_ns": int(now_ns + ttl_ns), "admissible": True, "reason": reason,
         "physical_emission_allowed": False, "advisory": advisory}
    if lim is not None and not lim.motion_enabled:
        d["reason"] += " | motion_enabled=false : proposition hors ligne, aucune émission"
    return d


def write_run(run_dir: Path, result: dict | None, command: dict | None):
    run_dir = Path(run_dir)
    for name, doc in (("result.json", result), ("command.json", command)):
        if doc is not None:
            dump_doc(run_dir / name, doc)            # refuse d'écraser un résultat existant
