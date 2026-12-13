# Integration du pipeline du collegue (M3 / M3T)

Source : `D:\project_files\OrthoAlign` (= `/mnt/d/project_files/OrthoAlign`).
Ce document dit ce qui est **exploitable tel quel**, ce qui **manque**, et
comment le brancher sur notre workspace ROS 2.

---

## 1. Ce que contient le dossier

| Dossier | Role | Utilisable ? |
|---|---|---|
| `assets/bones/` | les 6 maillages CAO (T01/T02 x oblique/chevron/transversale) | oui, directement |
| `assets/occluders/` | les 4 mors | oui |
| `vendor/m3t-kit/` | sources DLR du recalage RGB (M3T) + `replay.cpp` | oui, mais a compiler |
| `m3t/` | `CMakeLists.txt` + `replay.cpp` (point d'entree M3T) | oui |
| `control/` | M4 : admissibilite, cible, repartition | oui (Python) |
| `geometry/`, `calibration/`, `config/` | projections, etalonnage, limites | oui |
| `schemas/` | contrats JSON (`pair`, `observations`, `candidates`, `result`, `command`) | oui, c'est le contrat |
| `tools/` | `run_yolo.py`, benchmarks, generation | oui |
| `data/demo/` | 2 paires pilotes avec masques et verite terrain | oui, pour tester sans camera |
| **`weights/`** | **vide** | **NON** |

## 2. Les poids YOLO : resolu

`weights/` etait vide dans le dossier du collegue, mais le modele existait
ailleurs :

| Source | Fichier |
|---|---|
| `digital twin/best.pt` (ce repo) | YOLO26s-seg, classes `transversale` / `oblique_30` / `chevron` |
| `D:\New folder\orthoalign_yolo26s_seg_best_e2e.onnx` | export ONNX, NMS integree |

`run_yolo.py` exige exactement ces trois classes et cherche, dans l'ordre,
`weights/model.onnx`, `weights/best.pt`, `weights/model.engine` — **un seul
fichier a la fois**, sinon il leve `ModelUnavailable`.

Choix retenu : ONNX (40 Mo) + `onnxruntime` (CPU), sans torch ni ultralytics.
Copie en `weights/model.onnx`. Verifie : `Detection YOLO` -> M3 -> decision.

Reste a demander au collegue : sur quelles images le modele a ete entraine.
Sur les rendus Blender de `data/demo/`, il declenche `LOW_SCORE` alors que les
masques fournis, eux, passent le meme test — indice d'un ecart de domaine.

## 3. Ce que le pipeline produit

Un cycle = un dossier `runs/<identifiant>/` :

    pair.json -> observations.json -> candidates.json
              -> refine_input/output.json -> diagnostic.json
              -> result.json -> command.json

`result.json` porte la decision (schema `schemas/result.schema.json`) :

| Champ | Sens |
|---|---|
| `status` | `OK` / `REJECTED` / `SYN` |
| `delta_t_B_m` | translation residuelle, **en metres** (3 valeurs) |
| `delta_R_B` | rotation residuelle, **matrice 3x3** |
| `observability` | rang, conditionnement, `roll_discernible` |
| `reason` | pourquoi on accepte ou on refuse |

`command.json` porte la cible admissible pour la machine (repartition
chariot / P11).

## 4. Comment le brancher sur `/ortho`

Notre `alignment_node` attend un `OrthoError` en **pixels et radians**
(`surge_px`, `roll_rad`...). Le pipeline sort des **metres**. Deux options :

**Option A (rapide, sans changer le noeud)** — convertir m -> px avec l'echelle
provisoire de `params.yaml` (`calib_scale: 0.001` m/px, soit 1000 px/m) :

    surge_px = delta_t_B_m[0] * 1000
    sway_px  = delta_t_B_m[1] * 1000
    heave_px = delta_t_B_m[2] * 1000
    roll/pitch/yaw_rad = angles extraits de delta_R_B

C'est approximatif tant que `calib_scale` n'est pas mesure (role S02).

**Option B (propre)** — ajouter un message `Correction` en metres et faire
consommer directement les metres par `planning.py`. Plus de justesse, mais
touche a l'interface et au noeud d'alignement.

## 5. Etat de l'integration

- [x] Contrat identifie (`result.json`, `command.json`, schemas)
- [x] Sources M3T localisees et compilables (`vendor/m3t-kit`)
- [x] `build/refine` compile (GLFW extrait sans sudo, voir `setup_native.sh`)
- [x] poids ONNX recuperes (`weights/model.onnx`)
- [x] noeud ROS `pipeline_node` qui lance `start.py` et publie `/ortho/error`
- [x] ecoute des reponses de webhooks cote ROS (voir plus bas)
- [ ] calibration reelle (M2) pour passer de la paire de demo aux cameras

## 5 bis. Mesures faites le 2026-12-13

| Etape | Temps |
|---|---|
| M3 avec rasteriseur Python | > 300 s (timeout) |
| M3 avec `build/raster.so` | 68 s |
| M3T seul (`build/refine`) | 0,63 s |
| M4 (decision) | < 1 s |
| **cycle complet avec YOLO** | **85 s** |

Decision sur la paire pilote `test_0001` : `REJECTED` (HOLD), raisons
`LOW_SCORE, LOW_IOU, AMBIGUOUS_MARGIN, MOUNT_UNDETERMINED, LOW_VISIBILITY`,
visibilite laterale 0.45/0.49, conditionnement 3428 > 1000, ecart entre
branches 0.003 < 0.05. C'est le comportement decrit par le guide, pas une panne.

## 5 ter. Strategie de boucle : M3 une fois, M3T en suivi

85 s par mesure interdit une boucle fermee a 15 fps. Le DLR prevoit l'inverse :

1. `pipeline_node` fait **une mesure complete** (M3 + M3T + M4) au debut de l'essai
   -> pose initiale et decision ;
2. a chaque iteration, **M3T seul** reutilise `refine_input.json` en mettant a jour
   les poses de depart -> **0,63 s** par mesure.

`pipeline_adapter.track(run_dir, poses)` implemente l'etape 2 et a ete mesure a
0,63 s. Reste a calculer la correction a partir des poses suivies : c'est le role
de `control/` (M4) du collegue, a brancher quand il aura confirme le contrat.

## 5 quater. Utilisation

    ros2 launch orthoalign_core ortho.launch.py mode:=real perception:=pipeline
    ros2 service call /ortho/measure std_srvs/srv/Trigger

- `perception:=stub` (defaut) : l'ancien mode a valeurs fixes.
- `perception:=pipeline` : `pipeline_node` remplace le stub et ne publie
  `/ortho/error` que sur demande du service.
- La derniere erreur et l'etat de la mesure sont aussi publies sur
  `/ortho/pipeline_status`.

**Contrainte du schema** : les chemins d'image de `pair.json` doivent etre
**relatifs a la racine du pipeline** (les chemins absolus sont rejetes par
`schemas/pair.schema.json`). `prepare_run` s'en charge.

## 5 quinquies. Reconstruire les binaires natifs

    cd /home/sa3d/ortho-pipeline && ./setup_native.sh

Le script compile `build/raster.so`, extrait GLFW dans `~/.local/glfw` (pas de
sudo) et compile `build/refine`. Sans lui, M3 depasse 300 s et M3T est absent.

## 6. Reponses de webhooks, cote ROS

Le gateway ecoute maintenant les retours de F-Automation :

| Sens | Mecanisme |
|---|---|
| sortant | `POST` vers WF1..WF4 ; si la reponse contient du JSON, elle est publiee sur `/ortho/workflow_response` |
| entrant | `POST http://<gateway>:8000/api/webhook/<wf>` accepte un rappel de F-Automation |
| lecture | `GET /api/webhook/last` renvoie la derniere reponse recue |

Tout arrive dans ROS sur `/ortho/workflow_response` (`std_msgs/String`, JSON
`{source, payload, timestamp}`), donc n'importe quel noeud peut s'y abonner.

Rappel : les 5 URLs de staging renvoient aujourd'hui `404 No webhook
registered` ; le cablage est pret, il manque des webhooks actifs cote Hafsa.
