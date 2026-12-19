# Simulation : fracture aléatoire et réalignement

Le mode **Simulation** du twin propose maintenant une **fracture aléatoire** :
à chaque clic, les deux porteurs (chariot S7 et plateforme P11) sont déplacés
dans leur domaine, les fragments restent solidaires de leurs porteurs, puis les
algorithmes M4 de `orthoalign_p09` calculent et exécutent le réalignement.

## Utilisation

1. Rester en mode **Simulation**.
2. Ouvrir **Paramètres** (ou **Automatisation → Workflows**).
3. Cliquer **Nouvelle fracture** (ou **Fracture aléatoire**).
   - Une session de simulation démarre, avec un `plan_id` `PLAN-RAND-…`.
   - Le twin bascule sur la **maquette** et l'affiche dans l'état fracturé.
   - Le plan M4 est déjà calculé ; cliquer sur **PLAN DE RÉALIGNEMENT** dans
     le pied de page pour ouvrir le popup et voir les valeurs de la fracture
     et du plan.
4. Dans ce popup, cliquer **Valider** pour lancer l'animation d'alignement, ou
   **Rejeter** / **Annuler** pour ne pas exécuter.
5. Cliquer **Arrêter** pour terminer la session.

Chaque clic utilise une nouvelle graine aléatoire ; la graine est affichée
dans le plan (`fracture_seed`) et permet de rejouer exactement la même fracture.

## Ce qui est aléatoire

La graine pilote :

- la position initiale du **chariot S7** : 0 à 8 mm (dans la course de
  10,074 mm) ;
- la pose initiale de la **plateforme P11** : translations
  x ±2 mm, y ±4 mm, z ±3 mm et rotations roll/pitch/yaw ±4° autour du home ;
- le **gap initial** entre les fragments (environ 2,8 à 14 mm) et les
  défauts latéraux/angulaires correspondants.

L'état initial est refusé et retiré si la pose P11 ou la trajectoire de
correction n'est pas atteignable par l'IK/le split M4 ; un autre tirage est
alors essayé (jusqu'à 64). Le plan retourné est donc toujours réalisable.

La classe simulée est **transversale** (celle des maillages T01/T02 de la
maquette), avec le montage `roll=0`, la cible `Gc` transversale et un gap final
de **0,30 mm**.

## Algorithmes utilisés

Le générateur `orthoalign_p09/tools/sim_plan.py` utilise les mêmes fonctions que
le pipeline de Mounir :

- `control.targets.compute_targets` / `relative_error` : erreur relative F1/F2,
  `P_now`, `P_star`, deltas ;
- `control.split.plan_split` : répartition chariot X / plateforme P11 et marge
  d'admissibilité ;
- `control.admissibility.Stewart` / `check_pose` / `check_trajectory` : IK six
  axes, validation de la cible et de la trajectoire ;
- `config/golden.yaml`, `config/mounts.yaml`, `config/frames.yaml`,
  `config/carriage.yaml`, `assets/mesh_frames.yaml` : géométrie et cibles.

Le plan contient les transformations finales des groupes GLB (chariot,
plateforme, palonniers, bielles, T01/T02) et les transformations initiales
(`initial_transforms`) pour afficher la fracture avant validation. La même
graine redonne exactement le même plan.

## Vérification de la géométrie STEP

Les mesures du STEP `ORTHOALIGN_AI_P6_Hexapode_Fixe_XZ` ont été recoupées avec
les valeurs utilisées par la simulation :

- pivot du palonnier S7 : `(-122, 0, 45)` mm, rotule `(-122, 12, 45)` mm ;
- chariot P07 : `(-78,6295, 0, 50)` mm ;
- rayon de palonnier 12 mm, bielle P06 : projection XY 45 mm ;
- P09/P11 et T01/T02 : positions home `W` de `frames.yaml` / `mounts.yaml`.

Aucune de ces valeurs n'a été modifiée. Deux corrections de calcul ont été
apportées au passage :

- les angles de pose sont maintenant convertis en **Euler Rz·Ry·Rx** (et non
  lus comme les composantes du vecteur rotation) ;
- le mouvement proposé est `P_final - P_initial` (et non `P_final - home`) en
  mode aléatoire, avec les rotations réelles.

## Tests

```bash
cd orthoalign_p09
python3 -m pytest -q tests/test_sim_plan.py
```

Les tests vérifient le scénario historique, la reproductibilité de la graine,
plusieurs tirages aléatoires, le gap final de 0,30 mm, les transformations
initiales/finales et la présence des six deltas servos.

## Limites

- Simulation uniquement : aucune caméra, aucune mesure réelle, aucun servo
  physique.
- Une seule classe de fragment (transversale) et un seul montage.
- Le plan aléatoire reste une **fixture** (`source: SIM_FIXTURE`) ; il ne
  remplace pas une mesure M1–M4 réelle.
- Les workflows F-Automation reçoivent les événements comme avant ; si leurs
  webhooks sont absents (404), le twin continue de fonctionner localement.
