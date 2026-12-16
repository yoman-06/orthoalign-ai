#!/usr/bin/env python3
"""Fusionne les primitives d'un GLB par matériau à l'intérieur de chaque mesh.

La maquette ORTHOALIGN exportée de CAD contient ~54 000 primitives (souvent une
par facette), ce qui rend le chargement Three.js très lent. Chaque mesh n'utilise
qu'un seul matériau : fusionner les primitives par mesh conserve strictement les
noms de nœuds, les matériaux et les positions, tout en réduisant le nombre de
draw calls à ~une par pièce.
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
from collections import OrderedDict
from pathlib import Path

import numpy as np

GLB_MAGIC = 0x46546C67
JSON_CHUNK = 0x4E4F534A
BIN_CHUNK = 0x004E4942
FLOAT = 5126
UINT16 = 5123
UINT32 = 5125
ARRAY_BUFFER = 34962
ELEMENT_ARRAY_BUFFER = 34963


def read_glb(path: Path):
    data = path.read_bytes()
    magic, version, total = struct.unpack_from("<III", data, 0)
    if magic != GLB_MAGIC or version != 2:
        raise SystemExit("GLB invalide (magic/version)")
    off = 12
    gltf = None
    binary = b""
    while off < total:
        length, ctype = struct.unpack_from("<II", data, off)
        off += 8
        chunk = data[off:off + length]
        off += length
        if ctype == JSON_CHUNK:
            gltf = json.loads(chunk.decode("utf-8"))
        elif ctype == BIN_CHUNK:
            binary = chunk
    if gltf is None:
        raise SystemExit("chunk JSON absent")
    return gltf, binary


def accessor_array(gltf, binary, index, dtype):
    acc = gltf["accessors"][index]
    if "sparse" in acc:
        raise SystemExit("accessor sparse non géré")
    view = gltf["bufferViews"][acc["bufferView"]]
    start = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
    if acc["componentType"] != dtype:
        raise SystemExit(f"type de composant inattendu pour accessor {index}")
    count = acc["count"]
    type_ = acc["type"]
    comps = {"SCALAR": 1, "VEC3": 3}[type_]
    arr = np.frombuffer(binary, dtype=np.dtype("<f4") if dtype == FLOAT else np.uint16,
                        count=count * comps, offset=start)
    return arr.reshape(count, comps) if comps > 1 else arr


def merge_glb(input_path: Path, output_path: Path):
    gltf, binary = read_glb(input_path)
    if gltf.get("animations"):
        raise SystemExit("animations présentes : cas non prévu")
    for mesh in gltf["meshes"]:
        for prim in mesh["primitives"]:
            if prim.get("mode", 4) != 4:
                raise SystemExit("primitive non triangles non gérée")
            attrs = set(prim.get("attributes", {}))
            if attrs != {"POSITION", "NORMAL"}:
                raise SystemExit(f"attributs inattendus : {sorted(attrs)}")

    new_meshes = []
    blocks = []  # (mesh_index, pos, norm, idx, material, min, max)

    for mi, mesh in enumerate(gltf["meshes"]):
        groups: OrderedDict[int, dict] = OrderedDict()
        for prim in mesh["primitives"]:
            material = prim.get("material", 0)
            group = groups.setdefault(material, {"pos": [], "norm": [], "idx": [], "count": 0})
            pos = accessor_array(gltf, binary, prim["attributes"]["POSITION"], FLOAT)
            norm = accessor_array(gltf, binary, prim["attributes"]["NORMAL"], FLOAT)
            idx = accessor_array(gltf, binary, prim["indices"], UINT16).astype(np.int64) + group["count"]
            group["pos"].append(pos)
            group["norm"].append(norm)
            group["idx"].append(idx)
            group["count"] += len(pos)
        mesh_new = {k: v for k, v in mesh.items() if k != "primitives"}
        prims = []
        for material, group in groups.items():
            pos = np.concatenate(group["pos"], axis=0).astype(np.float32)
            norm = np.concatenate(group["norm"], axis=0).astype(np.float32)
            idx = np.concatenate(group["idx"], axis=0).astype(np.uint32)
            if idx.size and int(idx.max()) >= len(pos):
                raise SystemExit(f"indice hors bornes dans mesh {mi}")
            block = {
                "mesh_index": mi, "pos": pos, "norm": norm, "idx": idx,
                "material": material, "min": pos.min(axis=0).tolist(), "max": pos.max(axis=0).tolist(),
            }
            blocks.append(block)
            prims.append(block)
        mesh_new["primitives"] = prims
        # Tous les meshes n'ont qu'un matériau ; on conserve un seul primitif.
        if len(prims) != 1:
            raise SystemExit(f"mesh {mi} a plusieurs matériaux : cas non prévu")
        new_meshes.append(mesh_new)

    # Agencement : positions de tous les blocs, puis normales, puis indices.
    pos_bytes = bytearray()
    norm_bytes = bytearray()
    idx_bytes = bytearray()
    accessors = []
    for block in blocks:
        pos_off = len(pos_bytes)
        pos_bytes.extend(block["pos"].tobytes(order="C"))
        norm_off = len(norm_bytes)
        norm_bytes.extend(block["norm"].tobytes(order="C"))
        idx_off = len(idx_bytes)
        idx_bytes.extend(block["idx"].tobytes(order="C"))
        pos_acc = len(accessors)
        accessors.append({
            "bufferView": 0, "byteOffset": pos_off, "componentType": FLOAT,
            "count": int(len(block["pos"])), "type": "VEC3",
            "min": block["min"], "max": block["max"],
        })
        norm_acc = len(accessors)
        accessors.append({
            "bufferView": 1, "byteOffset": norm_off, "componentType": FLOAT,
            "count": int(len(block["norm"])), "type": "VEC3",
        })
        idx_acc = len(accessors)
        accessors.append({
            "bufferView": 2, "byteOffset": idx_off, "componentType": UINT32,
            "count": int(len(block["idx"])), "type": "SCALAR",
        })
        block["pos_acc"] = pos_acc
        block["norm_acc"] = norm_acc
        block["idx_acc"] = idx_acc

    # Remplace les primitives des meshes par les accesseurs fusionnés.
    for mesh, block in zip(new_meshes, blocks):
        mesh["primitives"] = [{
            "attributes": {"POSITION": block["pos_acc"], "NORMAL": block["norm_acc"]},
            "indices": block["idx_acc"], "material": block["material"], "mode": 4,
        }]

    # Le buffer choisi est l'agencement contigu.
    bin_new = bytes(pos_bytes) + bytes(norm_bytes) + bytes(idx_bytes)
    # Aligne le buffer final sur 4 octets (les positions et normales le sont déjà).
    pad = (-len(bin_new)) % 4
    if pad:
        bin_new += b"\0" * pad
    gltf["meshes"] = new_meshes
    gltf["accessors"] = accessors
    gltf["bufferViews"] = [
        {"buffer": 0, "byteOffset": 0, "byteLength": len(pos_bytes), "target": ARRAY_BUFFER},
        {"buffer": 0, "byteOffset": len(pos_bytes), "byteLength": len(norm_bytes), "target": ARRAY_BUFFER},
        {"buffer": 0, "byteOffset": len(pos_bytes) + len(norm_bytes), "byteLength": len(idx_bytes), "target": ELEMENT_ARRAY_BUFFER},
    ]
    gltf["buffers"] = [{"byteLength": len(bin_new)}]
    gltf.setdefault("asset", {})["generator"] = "ORTHOALIGN twin mesh merger (ORTHOALIGN_AI_optimized)"
    json_bytes = json.dumps(gltf, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    json_bytes += b" " * ((-len(json_bytes)) % 4)
    total = 12 + 8 + len(json_bytes) + 8 + len(bin_new)
    out = bytearray()
    out.extend(struct.pack("<III", GLB_MAGIC, 2, total))
    out.extend(struct.pack("<II", len(json_bytes), JSON_CHUNK))
    out.extend(json_bytes)
    out.extend(struct.pack("<II", len(bin_new), BIN_CHUNK))
    out.extend(bin_new)
    output_path.write_bytes(out)
    print(f"{input_path} : {sum(len(m['primitives']) for m in gltf['meshes'])} primitives -> {len(accessors)//3} primitives")
    print(f"écrit {output_path} ({len(out)} octets)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input", type=Path)
    ap.add_argument("output", type=Path)
    a = ap.parse_args()
    merge_glb(a.input, a.output)


if __name__ == "__main__":
    main()
