#!/usr/bin/env python3
"""tools/make_schema_examples.py — génère schemas/examples/{pair,observations}.{valid,invalid.*}.json
à partir d'une sortie verify_syn réelle (sur FIXTURE) puis de mutations ciblées (une faute par exemple)."""
import copy, json, shutil, sys, tempfile
from pathlib import Path
REPO = Path(__file__).resolve().parents[1]
for p in (REPO, REPO / "tools", REPO / "tests"):
    sys.path.insert(0, str(p))
import fixture_syn as fx, migrate_syn as mig, verify_syn as ver  # noqa: E402


def main():
    out = REPO / "schemas/examples"
    out.mkdir(parents=True, exist_ok=True)
    for old in out.glob("*.json"):
        old.unlink()
    with tempfile.TemporaryDirectory() as t:
        root = fx.make_repo_root(Path(t) / "r")
        fx.make_raw_dataset(root, "SYN", n_train=1, n_val=1, n_test=1, include_old_id2=False)
        mig.migrate(root, log=lambda *_: None)
        ver.run(root)
        stem = sorted(p.name for p in (root / "runs").iterdir())[0]
        pair = json.loads((root / "runs" / stem / "pair.json").read_text())
        obs = json.loads((root / "runs" / stem / "observations.json").read_text())
    dump = lambda name, d: (out / name).write_text(json.dumps(d, indent=2, sort_keys=True, allow_nan=False) + "\n")
    dump("pair.valid.json", pair)
    dump("observations.valid.json", obs)
    raw_pair = copy.deepcopy(pair)
    raw_pair.update(source="REAL", pixel_domain="raw", stable=False)
    raw_pair.pop("clock")
    for v in raw_pair["views"].values():
        v["D"] = [-0.1, 0.02, 0.0, 0.0, 0.0]
    dump("pair.valid.real_raw_domain.json", raw_pair)  # hors SYN : pas d'horloge simulée, D non nul accepté en domaine raw
    def mut(src, name, fn):
        d = copy.deepcopy(src); fn(d); dump(name, d)
    mut(pair, "pair.invalid.missing_side_view.json", lambda d: d["views"].pop("Side"))
    mut(pair, "pair.invalid.bad_pixel_domain.json", lambda d: d.update(pixel_domain="rectified"))
    mut(pair, "pair.invalid.K_not_3x3.json", lambda d: d["views"]["Top"].update(K=d["views"]["Top"]["K"][:2]))
    mut(pair, "pair.invalid.B_T_C_last_row.json", lambda d: d["views"]["Top"]["B_T_C"].__setitem__(3, [0, 0, 0.5, 1]))
    mut(pair, "pair.invalid.timestamp_float.json", lambda d: d["views"]["Side"].update(timestamp_ns=1.5e9 + 0.5))
    mut(pair, "pair.invalid.syn_without_clock.json", lambda d: d.pop("clock"))
    mut(pair, "pair.invalid.undistorted_with_nonzero_D.json", lambda d: d["views"]["Top"].update(D=[0.1, 0, 0, 0, 0]))
    mut(pair, "pair.invalid.absolute_image_path.json", lambda d: d["views"]["Top"].update(image="/home/x/img.jpg"))
    mut(pair, "pair.invalid.schema_version.json", lambda d: d.update(schema_version="2.0"))
    mut(obs, "observations.invalid.class_id_3.json", lambda d: d["views"]["Top"]["instances"][0].update(class_id=3))
    mut(obs, "observations.invalid.score_gt_1.json", lambda d: d["views"]["Top"]["instances"][0].update(score=1.2))
    mut(obs, "observations.invalid.missing_mask_png.json", lambda d: d["views"]["Side"]["instances"][0].pop("mask_png"))
    mut(obs, "observations.invalid.source_lowercase.json", lambda d: d.update(source="gt"))
    mut(obs, "observations.invalid.instance_id_zero.json", lambda d: d["views"]["Top"]["instances"][1].update(instance_id=0))
    mut(obs, "observations.invalid.missing_view.json", lambda d: d["views"].pop("Top"))
    print(sorted(p.name for p in out.glob("*.json")))


if __name__ == "__main__":
    main()
