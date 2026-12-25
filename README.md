# ORTHOALIGN AI

Bone-realignment demonstrator (GENAIOT, Physical AI) - ROS 2 Jazzy workspace.
Two cameras -> perception -> correction plan -> digital-twin check -> operator validation -> hexapod (ESP32).

## Layout
- `src/orthoalign_interfaces` : messages, services, action
- `src/orthoalign_core`       : nodes (camera, perception, alignment, panel, esp32 bridge), launch, params
- `esp32_firmware`            : OBSOLETE - le firmware vit dans le projet PlatformIO
                                 (`hexap/src`, cote Windows). Dossier a supprimer.
- `src/orthoalign_cpp`        : pont serie C++ (pose et impulsions brutes)
- `tools/`                    : test manuel des servos, simulateur de firmware
- `digital twin/`             : salle 3D + hexapode (Three.js)

## Build and run
    colcon build --symlink-install && source install/setup.bash
    ros2 launch orthoalign_core ortho.launch.py mode:=real     # or mode:=sim

With `mock: true` (default in params.yaml) the chain runs without hardware.
Deux modes de perception :

    ros2 launch orthoalign_core ortho.launch.py mode:=real perception:=stub      # valeurs fixes
    ros2 launch orthoalign_core ortho.launch.py mode:=real perception:=pipeline  # M3/M3T reel

Avec `perception:=pipeline`, la mesure se demande explicitement
(`ros2 service call /ortho/measure std_srvs/srv/Trigger`) car un cycle M3+M3T
prend ~85 s. Voir `docs/integration_pipeline.md`.
Etat detaille, ce qui est verifie et ce qui bloque : `docs/etat_du_projet.md`.

## Simulation : fracture réelle mesurée par SEG+POSE

Le mode Simulation n'utilise plus de fracture aléatoire. La caméra démarre dans
les deux modes ; les modèles SEG+POSE du banc P09 mesurent la pose plateforme et
l'écart os/plateforme, le twin cale les fragments sur cette position réelle puis
anime le réalignement vers HOME. La commande physique des servos reste portée
par les actions `ALIGN`/`Analyser` du panneau Banc P09. Voir
`docs/simulation_fracture.md`.

## Mesure réelle et pont vers le digital twin

Le pipeline de mesure/planification est dans `orthoalign_p09/` (M1–M4,
calibration, commandes S7). Le pont qui convertit un run réel en plan pour le
twin et en payload WF2 est `src/orthoalign_core/orthoalign_core/measurement_bridge.py` ;
il est exposé en lecture seule sur `GET /api/real/measurement` et documenté dans
`docs/real_measurement_bridge.md`.

Avant toute mesure réelle, lancer l'inventaire des données manquantes :

    python3 orthoalign_p09/tools/check_readiness.py

Lancer une mesure (nécessite les deux caméras calibrées et `calibration/capture.json`) :

    cd orthoalign_p09
    ./run_pipeline.sh --live --yolo
    # ou, pour tester sans caméra :
    ./run_pipeline.sh --example demo

`run_pipeline.sh` ajoute GLFW local (`~/.local/glfw`) et le NumPy 1.26 isolé
(`.pydeps`) requis par SciPy. La calibration et les mesures de banc restent
nécessaires pour que les valeurs soient réelles ; voir
`orthoalign_p09/GUIDE_OrthoAlign.md`.

## Démo avec mesures codées en dur (sans calcul image)

Le fichier `src/orthoalign_core/orthoalign_core/hardcoded_plan.py` contient la
cible envoyée à l'hexapode et les informations affichées par le digital twin :

- `TARGET_POSE_MM_DEG` : pose absolue finale (mm, degrés) ;
- `STEP_COUNT` / `STEP_INTERVAL_S` : nombre de pas et délai entre les pas ;
- `AI_*` : modèle, confiance et textes affichés dans l'interface.

Le mode est activé par `use_hardcoded_plan: true` dans
`src/orthoalign_core/config/params.yaml`. Les modifications du fichier sont
rechargées à chaud : elles s'appliquent à la session suivante et au prochain
rafraîchissement du twin.


## Banc P09 hybride : SEG + POSE + servos

L'ancien modèle de segmentation `best.pt` est remplacé par deux modèles ONNX
(`orthoalign_p09/weights/model.onnx` et `pose.onnx`) et un serveur de banc
autonome :

    python3 hybrid_bench/server.py

Il expose le flux caméra, le panneau P09 et les actions d'alignement
(`vision`, `arm`, `probe`, `home`, `auto`, `reference`, `cal`, `fracture`,
`estimate`, `align`, `approach`, `stop`). Le calcul d'alignement (asservissement
visuel sur 28 repères) et la liaison série sont dans `hybrid_bench/` ; le
firmware P09_REAL est dans `orthoalign_p09/firmware/P09_REAL/`. Voir
`hybrid_bench/README.md` et `docs/P09_REAL_LIRE_AVANT_ESSAI.md`.

Le digital twin (`traumatologie-digital-twin`) consomme le même serveur via le
panneau **Banc P09**. Le pipeline M3/M3T/M4 reste disponible pour la mesure 3D
hors ligne ; `run_yolo.py` utilise désormais le modèle SEG ONNX quand
`weights/model.onnx` est présent.

## Assembly-day checks
    ros2 service call /hexapod/home std_srvs/srv/Trigger
    ros2 topic pub --once /hexapod/servo_raw std_msgs/msg/Float64MultiArray "{data: [2, 1600]}"

`servo_raw` takes `[canal 0-5, impulsion en us]` (voir `hexapod_bridge_cpp`).

## Firmware : pose -> servos

`MOVE s w h r p y` (mm, degres) passe par l'IK (`Geometrie.h`, projet `hexap`)
et bouge les 6 servos. Une pose hors portee repond `ERR IK <motif>` sans rien bouger.

Verification sans ESP32 :

    tools/firmware_sim/run.sh        # compile le firmware sur PC et rejoue 7 scenarios

## Test manuel des servos

    python3 tools/servo_jog.py --port /dev/ttyUSB0     # direct serie
    python3 tools/servo_jog.py --ros                   # via le pont ROS

Voir `docs/manual_servo_test.md` (commandes, plages de securite, depannage).

