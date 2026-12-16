# M4 — Consignes et raffinement M3T : rapport

**Statut : DESIGN. M3T non exécuté. Essais réels : EN ATTENTE.** Le code de consigne (Python) est
implémenté et testé en SYN. Le raffinement M3T et tout ce qui dépend des images RGB n'ont **pas** été
exécutés. Les commandes sont des propositions hors ligne (`physical_emission_allowed` = faux, imposé par
le schéma ; `motion_enabled=false`).

## Ce qui manque dans l'environnement
`vendor/m3t-kit`, les maillages OBJ (`assets/bones`, `assets/occluders`), `data/SYN/wide/rgb` et un
Jetson : aucun n'était fourni. Eigen, OpenCV 4.6, GLFW, GLEW et cmake ont été installés pour compiler.

## Livrables
`m3t/CMakeLists.txt`, `m3t/replay.cpp`, `control/{targets,split,admissibility}.py`,
`tools/benchmark_m4.py`, `tests/test_m4.py`, `schemas/{result,command}.schema.json` + 15 exemples
(5 valides, 10 invalides) dans `schemas/examples/`.

## Exécuté
- `python -m pytest tests/test_m4.py -v` : **53 passed, 7 skipped** (`pytest_m4.txt`). Les tests M2 n'ont pas été relancés, ce code étant inchangé.
- `cmake -S m3t -B build` puis build : `build/replay` compile. `replay --geometry` reproduit E, P_now, P_star, B_T_pince1/2 et le log SO(3) de Python à 1e-12 (testé).
- `replay --check-gl` sous Xvfb : contexte GL 4.5 et lecture de profondeur OK, **mais rendu logiciel llvmpipe**. Ce n'est pas une preuve pour le Jetson. Sans affichage, il renvoie le code 3.
- `replay --refine` renvoie le code 3 (kit absent). Le bloc M3T de `replay.cpp` est écrit de mémoire de l'API DLR, **jamais compilé** : signatures et unités à vérifier contre les en-têtes du kit.

## Résultats SYN (`benchmark_m4.json`, fixtures déclarées)
Par cas, identique pour les 3 classes :

| Cas | Décision |
|---|---|
| identité | DONE |
| erreur 2 mm / 1° | P11, chariot immobile |
| X ±14 mm | CARRIAGE_X d = ∓10 mm (borne CAD du chariot), reste à P11 |
| Z 30 mm | HOLD : réglage Z manuel + nouvelle capture |
| rotation 25°, X 80 mm | HOLD : hors course |
| montage 180° | P11 |
| roll indiscernible, IoU/visibilité faibles, résidu élevé, donnée périmée, classes incompatibles, écart de score faible, instabilité | HOLD (REJECTED, motif conservé) |
| données réelles manquantes (mode réel) | HOLD : limites réelles null |

Boucle fermée simulée (30 runs, bruit d'observation 0,3 mm/0,2°, exécution 0,2 mm/0,1°) : 10/10 DONE par
classe, erreur finale max 1,19 mm et 0,61°, donc sous 3 mm/5°. **Ce chiffre vient de la plante simulée,
pas d'une mesure.** Tolérance DONE : 2 mm/2° (proposée). Avec 1 mm/1°, la garde stoppait pour non-progrès
au plancher de bruit, ce qui est le comportement voulu.

Propagation (1° d'erreur de rotation de F1 autour de Y ou Z → 2,85 mm sur P_star, bras de levier de Gc
165 mm). Une erreur de 5° en estimation peut donc donner ~14 mm. Temps de la chaîne de consigne seule : ~38 ms.

Cohérence IK : ma cinématique inverse (limite palonnier 43°, géométrie de `mesh_frames.yaml`) donne des
enveloppes mono-axe à 10-20 % de celles du firmware (X +9,1/−7,3 mm contre +11,3/−8,2). Écart non
expliqué ; ce n'est pas une validation.

## Non exécuté (en attente)
Raffinement M3T (Body, RegionModel, Link/Optimizer, occlusion), 8 itérations vs mode adaptatif, mors de même couleur que l'os, arêtes coplanaires, gains/pertes RGB avant/après, couverture, p95, erreurs sur P11, temps cold/hot M3T, GL sur Jetson, perturbation F1 dans M3T (testée seulement en pur Python), Gc/M2/home/polarités/collisions réels, cible <3 mm et <5° sur captures réelles. Aucune validation mécanique n'est déduite du rendu.

## Hypothèses et fixtures à connaître
- Gc SIM : `Tx(0.1645 + 0.001·classe)`. Seule la transversale a une base géométrique (config) ; les deux autres classes sont des fixtures distinctes, pas des géométries d'os.
- M2 SIM = `Tx(0.002) Rx(r2)` ; surfaces de fracture SIM = grille plane ; home plateforme = base CAD ; chariot ∈ [−10, +66] mm (CAD) ; distance mini bielle-bielle 3 mm (diamètre inconnu).
- Collision P08/carters : aucune géométrie ; seul le test bielle-bielle et des boîtes d'exclusion paramétrables existent. Le réel (`collision_limits` null) bloque tout.
- Convention firmware X=−dx, Y=−dy, Z=dz, roll=−rx, pitch=−ry, yaw=+rz : hypothèse (axes firmware alignés sur B), à confirmer sur banc.
- Conditionnement ≤ 40 : unités de « F » non documentées ; interprété comme le jacobien normalisé (≈6 au home).
- Seuils de portes (IoU 0,6, visibilité 0,5, résidu 3 px, etc.) : proposés, non mesurés.
- `candidates.json` et `observations.json` n'ont pas de schéma fourni ici ; `replay` lit les champs de l'énoncé. Sans sortie M3T, un run réel est REJECTED (résidus indisponibles).
- Un test (`montage 180°`) avait une prémisse fausse de ma part ; il a été corrigé, pas le code.
