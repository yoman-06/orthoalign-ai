# Simulation : fracture réelle et réalignement

Le mode **Simulation** du digital twin ne tire plus de fracture aléatoire. La
fracture affichée est celle du banc réel : la caméra démarre dans les deux modes
(Simulation et Démo), les modèles SEG+POSE mesurent l'os, puis la maquette
applique cette pose réelle et anime le retour vers HOME.

## Chaîne

1. Le twin interroge `GET /p09/status` du serveur P09 (`server.py`). Cette route
   active la capture des deux caméras et l'aperçu SEG+POSE.
2. Les 28 repères (2 fragments × 7 points × 2 vues) donnent l'erreur visuelle.
   La matrice d'axes J, identifiée par `Identifier les axes`, et la référence
   `HOME` permettent d'estimer :

       q_os     = position mesurée de l'os (relative au HOME)
       q_plat   = commande plateforme lue sur l'ESP32
       offset   = q_os - q_plat
       cible os = HOME
       cible plateforme = -offset

   Sans calibration, `offset = 0` : l'os est supposé solidaire de la plateforme
   et le twin affiche la pose plateforme.
3. `GET /p09/alignment-plan` construit la géométrie 3D avec les données CAO
   (`orthoalign_p09/config/frames.yaml`, `mounts.yaml`, `assets/mesh_frames.yaml`,
   copiées dans `hybrid/cad/`). Le plan contient les transformations initiales
   (fracture réelle) et une trajectoire de réalignement.
4. Le twin applique les transformations initiales à la maquette et démarre
   automatiquement l'animation du réalignement 3D.
5. Le mouvement physique des six servos reste déclenché par le panneau
   **Banc P09** : `Analyser` calcule sans bouger, `ALIGN · mouvement réel`
   calcule et envoie les consignes, avec les cases d'habilitation et le
   heartbeat. `STOP` fige les sorties.

## Ce qui a été retiré

- Le tirage aléatoire de fracture dans `orthoalign_p09/tools/sim_plan.py`
  (`--random`/`--seed`) ;
- le bouton `Simuler fracture` du panneau P09 ;
- les paramètres `random_fracture`/`fracture_seed` du gateway et du serveur
  d'action P09 ;
- les entrées « Nouvelle fracture » / « Fracture aléatoire » du twin.

Le plan de repli `sim_plan.py` (home → gap 0,30 mm) reste disponible hors ligne
quand le banc P09 n'est pas connecté ; il ne contient aucune fracture aléatoire.

## Limites

- La position os/plateforme dépend de la calibration du banc (référence HOME,
  axes) ; sans elle, seul le suivi de la plateforme est affiché.
- La pose 3D n'est pas une validation physique du modèle SEG+POSE : les modèles
  POSE sont entraînés sur du synthétique.
- Le réalignement 3D est une animation ; la sécurité réelle reste dans le
  firmware P09_REAL, les limites d'enveloppe et les confirmations opérateur.
