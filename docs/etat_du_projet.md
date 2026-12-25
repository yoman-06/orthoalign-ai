# Etat du projet ORTHOALIGN AI

Mis a jour : 2026-12-21 (integration banc P09 hybride). Ce document dit ce qui est **verifie**, ce qui est
**pret mais non valide**, et ce qui **bloque** — pour eviter de confondre
« ca compile » et « ca marche ».


## Intégration du banc P09 hybride (2026-12-21)

- L'ancien poids unique `weights/best.pt` est retiré. Le pipeline utilise
  `orthoalign_p09/weights/model.onnx` (SEG 3 classes, ONNX) et
  `orthoalign_p09/weights/pose.onnx` (POSE T01/T02, 7 repères).
- Le serveur `hybrid_bench/server.py` expose le flux SEG+POSE et les actions
  d'alignement/servos ; le même serveur équipe le panneau **Banc P09** du
  digital twin. La liaison série vise le firmware `P09_REAL`.
- Vérifié hors ligne : décodage/letterbox, appariement SEG/POSE, convergence de
  l'asservissement visuel sur 48 scénarios simulés, et inférence du modèle SEG
  avec le décodeur M3 existant. Le détail est dans `hybrid_bench/README.md`.
- Non vérifié ici : caméras réelles, NVS/calibration du banc, mouvements
  physiques. La validation sur banc reste obligatoire avant tout essai moteur.

- Le mode Simulation du twin ne tire plus de fracture aléatoire : il suit la pose
  réelle du banc P09 et l'écart os/plateforme estimé par SEG+POSE, puis anime le
  retour vers HOME. Le générateur `sim_plan.py --random` et les champs
  `random_fracture`/`fracture_seed` du gateway ont été retirés.

---

## 1. Verifie sur le banc

| Element | Preuve |
|---|---|
| Liaison WSL -> ESP32 -> PCA9685 -> servos | `SRV` manuel, 6 canaux bougent |
| Butage par servo | `SRV 0 9999` -> `ACK SRV 2124` (ramene dans la plage) |
| Sens et course des 6 servos | `identify` + `sweep` fluides, retour exact au home |
| Firmware : `CAL`, `WHERE`, `HOME n`, `STOP` (fige) | testes sur la carte |
| Identification des canaux | chaque servo bouge seul, S0..S5 |
| **IK** : pose -> 6 impulsions | verifie sur le banc (MOVE 2 mm, retour exact au home) |
| Pipeline M3/M3T/M4 | 85 s par mesure, decision HOLD conforme au guide |

La pose nulle redonne exactement les homes (1757 / 1464 / 1688 / 1480 / 1734 /
1384), ce qui valide la chaine de conversion angle -> impulsion.

## 2. Verifie en simulation (sans materiel)

    tools/firmware_sim/run.sh

Compile `main.cpp` du projet PlatformIO (`hexap/src/`) avec des en-tetes Arduino simules et
rejoue des commandes serie : pose nulle, sway +5 mm, pose hors portee, `STOP`
puis `MOVE` refuse, `HOME`, `SRV` hors plage, `CAL`/`WHERE`/`HOME n`.
7 scenarios, tous verts.

## 3. Pret mais **non valide** : les webhooks F-Automation

Les 5 URLs de staging sont cablees dans `gateway.py` (parametres ROS
`webhook_wf1..wf4`, `webhook_wf2_twin`), et une erreur HTTP remonte maintenant
dans les logs au lieu d'etre avalee.

**Mais** un appel direct sur les 5 URLs renvoie :

    HTTP 404 {"error":"No webhook registered for this path"}

Le domaine repond, les chemins ne sont pas enregistres cote staging. A faire
verifier par Hafsa (webhooks expires / non deployes / autre environnement).
Tant que c'est 404, le gateway enverra correctement mais F-Automation ne
recevra rien.

Mapping retenu :

| Webhook | Evenement | URL |
|---|---|---|
| WF1 | SESSION_STARTED, ACQUISITION_ERROR, ACQUISITION_RESUMED | `webhook-froxusu...` |
| WF2 backend | CORRECTION_PLAN_PENDING | `webhook-lcnpchr...` |
| WF2 digital twin | HUMAN_DECISION | `webhook-d6pf70...` |
| WF3 | FINAL_MEASUREMENTS | `webhook-bomt6f.../wf` |
| WF4 | FINAL_CORRECTION_COMPLETED | `webhook-sg1dk7...` |

## 4. Ce qui manque, et qui le porte

| Manque | Impact | Qui |
|---|---|---|
| Mesure sur vraies images | `pipeline_node` est pret, mais il lui faut l'etalonnage M2 | collegue + materiel |
| Calcul de la correction en suivi | M3T tourne (0,63 s), la conversion pose -> consigne manque | collegue (M4) |
| Les 2 cameras + calibration | `camera_node` jamais teste sur image reelle | equipe (materiel) |
| Webhooks actifs | pas de remontee vers F-Automation | Hafsa |
| Decision pose ou positions servo | conditionne l'IK cote firmware | collegue |

## 5. Deux architectures possibles pour le modele

**Option A — le modele sort une pose** (mm, deg) :

    modele -> /ortho/pose_command (Pose6D) -> pont -> ESP32 (IK) -> servos

C'est ce qui est en place maintenant : l'IK du firmware est branchee.

**Option B — le modele sort des positions servo** (6 impulsions) :

    modele -> /hexapod/servo_raw ([canal, us]) -> pont -> ESP32 -> servos

Aucune IK necessaire dans le firmware ; mais le modele doit gerer la geometrie.
L'option A est deja codee et testee, c'est donc le chemin le plus court.

## 6. Verifications rapides

    # firmware (aucun ESP32 requis)
    tools/firmware_sim/run.sh        # par defaut : hexap/src

    # outil de test manuel des servos (aucun ESP32 requis)
    python3 tools/test_servo_jog.py

    # gateway : syntaxe
    python3 -m py_compile src/orthoalign_core/orthoalign_core/gateway.py
