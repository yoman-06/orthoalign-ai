# OrthoAlign P09 · ROS 2 Humble sur Jetson Orin Nano

**Banc expérimental avec fragments imprimés.** Commencer par la relecture sans USB. Le firmware, les configurations et le mode autonome restent ceux de l’archive S7.

## 1. Comparaison avec le projet du collègue

[Instantané GitHub étudié · a1da57d](https://github.com/yoman-06/orthoalign-ai/tree/a1da57dad2eaaf3538bd5ad053380d6182fcb741). Le dépôt vise ROS 2 Jazzy. Nous reprenons la séparation perception, validation opérateur et liaison série. Les contrats Humble sont indépendants.

| Dépôt du collègue | Intégration P09 |
|---|---|
| orthoalign_core, ortho.launch.py, modes real et sim, caméras, perception, alignment, panel et bridge | Trois nœuds Humble. M2 reste seul propriétaire des C920. |
| /ortho/cam_top/image, /ortho/cam_side/image, masques, /ortho/error, /ortho/plan | Images par capture, poses métriques, superposition et décision M4 sous /orthoalign. |
| orthoalign_interfaces avec OrthoError, Pose6D, Plan6D, Decision, CheckPlan et action Align | orthoalign_s7_interfaces avec Esp32State et services CaptureAndPlan et Execute. Aucune conversion approximative pixel → mm. |
| /ortho/pose_command, /ortho/pose_state, /ortho/decision, /ortho/align, /sim/check_plan | Validation locale des fichiers de la mesure. Un topic ne commande jamais de servo. |
| Perception provisoire, pont simulé configurable, orthoalign_cpp et commandes EN/MOVE/SRV | start.py, M3T, M4 et protocole S7 sur USB 115200. Aucune commande brute de servo par ROS. |
| Monde ortho_world.sdf et visualisation Web. Aucun URDF/Xacro ni diffuseur TF identifié dans la branche examinée. | TF2 et RViz2. Pas de dépendance au panneau, au serveur Web ou au simulateur du dépôt. |

Ne pas lancer les deux piles sur les mêmes périphériques. Aucun changement de carte, de NVS ou de sketch. Aucun flash ni micro-ROS requis pour un ESP32 déjà équipé du firmware S7.

## 2. Installation sur Ubuntu 22.04 ARM64

Extraire le ZIP dans un **nouveau répertoire**. Pour un banc déjà configuré, ajouter uniquement ros2_ws/src et ce guide à la racine S7 correspondante. Conserver les mesures et poids locaux. Prérequis système : JetPack compatible Ubuntu 22.04, Python 3.10 système, dépôts ROS 2 Humble configurés, accès vidéo et dialout.

À la racine OrthoAlign contenant start.py :

```bash
export ORTHOALIGN_ROOT="$PWD"
sudo apt update
sudo apt install ros-humble-ros-base ros-humble-rviz2 ros-humble-tf2-ros-py \
  ros-humble-rosidl-default-generators ros-humble-launch-ros ros-humble-sensor-msgs \
  ros-humble-geometry-msgs ros-humble-std-srvs python3-colcon-common-extensions \
  build-essential cmake pkg-config python3-venv libeigen3-dev libopencv-dev \
  libglfw3-dev libglew-dev libgl1-mesa-dev v4l-utils
source /opt/ros/humble/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install 'numpy>=1.26,<2' 'scipy>=1.11,<1.16' 'Pillow>=10,<13' \
  'PyYAML>=6,<7' 'jsonschema>=4.23,<5' 'pytest>=8,<9' pyserial==3.5
python -c 'import cv2, rclpy, serial, numpy, scipy; print(cv2.__version__)'
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.10/site-packages:${PYTHONPATH:-}"
make build/raster.so
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
cd "$ORTHOALIGN_ROOT"
```

Pour un environnement Jetson YOLO déjà fonctionnel, le réutiliser sans réinstaller ses bibliothèques. Si cv2 manque, installer python3-opencv compatible JetPack. Conserver le couple PyTorch/CUDA/TensorRT de la Jetson. Ne pas copier un environnement ou des binaires x86 vers ARM.

**Dans chaque terminal**, depuis OrthoAlign après compilation :

```bash
export ORTHOALIGN_ROOT="$PWD" ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source .venv/bin/activate
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.10/site-packages:${PYTHONPATH:-}"
source ros2_ws/install/setup.bash
python -c 'import orthoalign_ros2.worker, orthoalign_s7_interfaces.srv, tf2_ros, cv2'
```

Utiliser uniquement des processus de confiance. Le domaine ROS et la portée locale ne constituent pas une authentification. Fermer le moniteur série et toute autre instance de start.py avant le lancement.

## 3. Relecture sans moteurs, sans modèle et sans C920

Terminal A, session graphique. Utiliser rviz:=false en SSH sans écran.

```bash
ros2 launch orthoalign_ros2 orthoalign_bringup.launch.py \
  port:=/dev/ttyUSB0 use_yolo:=false rviz:=true dry_run:=true
```

Terminal B, après le démarrage des trois nœuds :

```bash
python -m pytest -q ros2_ws/src/orthoalign_ros2/test/test_s7.py tests/test_usb_s7.py
python ros2_ws/src/orthoalign_ros2/test/smoke_ros.py
ros2 service call /orthoalign/capture_and_plan orthoalign_s7_interfaces/srv/CaptureAndPlan \
  "{s7_current_mm: 0.0, s7_verified: true}"
```

La sonde est réservée à ce lancement isolé. Elle vérifie sept topics, sept transformations et les refus d’exécution. La relecture copie reports/demo dans un nouveau dossier runs/replay_*. **HOLD est attendu** pour cette scène ambiguë. Les poses synthétiques sont illustratives. Ouvrir RViz avant la capture car les images sont ponctuelles. Fixer le repère sur base_p09.

## 4. Recalcul et caméras réelles

Arrêter le lancement précédent avec Ctrl+C. Pour recalculer M3 et M3T, compiler à la racine dans une session OpenGL fonctionnelle.

```bash
make native -j2
./build/replay --check-gl
ros2 launch orthoalign_ros2 orthoalign_bringup.launch.py input_mode:=demo use_yolo:=false dry_run:=true
```

Déclencher la même requête de capture. Les masques Blender sont fournis dans ce mode. Pour YOLO, installer le backend du projet sur la Jetson, déposer **un seul** modèle dans weights/ et contrôler son chargement. Les poids entraînés ne sont pas inclus. Le chargeur .engine ou .pt utilise Ultralytics. Le chemin ONNX autonome utilise le CPU.

```bash
python tools/run_yolo.py --inspect
python calibration/validate_rig.py status
```

Vérifier 768 × 768 et les classes 0 transversale, 1 oblique_30, 2 chevron. Terminer M2 selon GUIDE_OrthoAlign.md et la procédure de calibration du banc. Vérifier les identifiants USB, verrouillage, synchronisation sur banc immobile, intrinsèques, extrinsèques et mesures indépendantes dans P09. Arrêter puis relancer les nœuds après tout changement de calibration ou configuration.

| input_mode | dry_run | use_yolo | Source |
|---|---|---|---|
| auto | true | false | Rapport enregistré, aucun accès matériel |
| demo | true | false | Recalcul avec masques fournis |
| auto | true | true | Démo avec le modèle local |
| live | true | true | C920 réelles, sans port série |
| auto ou live | false | true | C920 et port exclusif, exécution sur confirmation |

```bash
ros2 launch orthoalign_ros2 orthoalign_bringup.launch.py input_mode:=live dry_run:=true use_yolo:=true rviz:=true
```

Répéter la capture avec la position S7 réellement observée. Le pont simulé annonce 0 mm par défaut. Le mode live à blanc conserve le refus d’émission de start.py. Examiner diagnostic.json et, si présente, proposal_offline.json. Aucune approbation synthétique n’est créée.

## 5. Contrats et repères

Tous les noms ci-dessous sont préfixés par **/orthoalign/**. Les deux packages se trouvent dans ros2_ws/src. Le package ament_python contient launch/, rviz/, test/ et les modules vision, worker, pipeline, tf, esp32_bridge, usb et common. Le package ament_cmake génère les messages et services.

| Interface | Type et usage |
|---|---|
| capture_and_plan | CaptureAndPlan, position absolue S7 en mm, s7_verified obligatoire, refresh_of réservé au pont. Réponse avec success, status, reason, run_id, run_path, action, admissible, poses_valid, t01, t02 et command_json. |
| top/image_raw, side/image_raw | sensor_msgs/Image, BGR8 avant rectification en réel |
| debug/overlay | sensor_msgs/Image, masques colorés et contours blancs des projections M3T disponibles, vues rectifiées côte à côte |
| t01/pose, t02/pose | geometry_msgs/PoseStamped en mètres et quaternion xyzw dans base_p09 |
| m4/command_json | std_msgs/String, commande du dossier ou HOLD explicite sur erreur |
| snapshot | std_msgs/String interne, mesure commune au diffuseur TF |
| esp32_state | Esp32State, connected, simulated, armed, busy, s7_us, s7_mm, carriage_max_mm et detail |
| esp32/execute, esp32/home | Execute, confirm et run_id obligatoires |
| esp32/stop | std_srvs/srv/Trigger, indépendant du plan |

La réponse success indique que le calcul a abouti. Seuls les contrôles du pont peuvent autoriser une émission. Les images et les poses portent l’heure ROS du résultat. Les horodatages d’acquisition M2 restent dans pair.json. Ce système effectue une capture par requête.

- base_p09 → cam_top et cam_side par B_T_C du rig réel ou de la paire synthétique.
- base_p09 → carriage_x → T01_bone. Origine du chariot prise au point F1 mesuré, axes parallèles à B. Actualisation X par différence S7, Y et Z constants.
- base_p09 → P11_platform → T02_bone. P = D × inverse(M₂), avec D = B_T_F2 et M₂ = P_T_F2.
- base_p09 → golden_target_Gc. Cible de F2 égale à A × Gc, avec A = B_T_F1. La cible de P11 vaut A × Gc × inverse(M₂).
- TF dynamiques à 10 Hz sur la dernière mesure. Durée réelle par défaut de 15 s. Après une action, P11 et T02 attendent une nouvelle mesure. La position S7 dérivée du PWM reste une estimation sans encodeur.

## 6. Passage au banc motorisé

1. Vérifier sur banc sans charge le fonctionnement de l’AU câblé, les dégagements P08, les butées, le sens des axes, l’IK et la course aller-retour S7. Voir README_S7.md. S0–S5 sur CH0–5. S7 sur CH6 uniquement, 1500 µs à 0 mm, 950 µs en avance maximale +X. Z bloqué. La valeur fournie de 10,074385 mm reste théorique.
2. Vérifier rig.yaml REAL et VALIDATED, P_home_measured, M₂ et Gc réels, tables S7, course_verified, S7_channel_verified, ordre des canaux et enveloppe de collision. Garder motion_enabled à false tant que la qualification physique reste incomplète. Les configurations fournies bloquent les mouvements par défaut.
3. Vérifier l’armement local selon la procédure S7. Le pont n’arme jamais. Une reconnexion USB peut réinitialiser certaines cartes. Si armed reste faux, interrompre l’essai. Aucun autre programme ne doit partager le port.
4. Lancer le pont et contrôler ETAT dans un second terminal. Préparer l’arrêt matériel accessible.

```bash
ros2 launch orthoalign_ros2 orthoalign_bringup.launch.py port:=/dev/ttyUSB0 use_yolo:=true rviz:=true dry_run:=false
```

```bash
ros2 topic echo /orthoalign/esp32_state --once
ros2 service call /orthoalign/esp32/stop std_srvs/srv/Trigger "{}"
```

La deuxième commande teste STOP et désarme. Reprendre la procédure locale avant la suite. STOP peut interrompre une attente d’ACK, sans garantie de temps réel. En cas de perte USB ou de danger, utiliser l’AU physique.

5. Mesurer S7 et saisir sa position vérifiée. Examiner les images, la cible, le trajet et la décision M4. Remplacer les valeurs entre chevrons avant utilisation.

```bash
ros2 service call /orthoalign/capture_and_plan orthoalign_s7_interfaces/srv/CaptureAndPlan \
  "{s7_current_mm: <X_MM>, s7_verified: true}"
ros2 service call /orthoalign/esp32/execute orthoalign_s7_interfaces/srv/Execute \
  "{confirm: true, run_id: '<ID_LU>'}"
```

**Une seule action par validation.** Après OK, attendre la stabilisation, vérifier physiquement S7 et refaire une capture. Aucun renvoi automatique. Le M4 actuel produit CARRIAGE_X → S7_MM ou P11 → POSE. Le pont sait traduire ALIGN uniquement si une proposition M4 correspondante est autorisée et combined_checked validé. Il ne fusionne jamais deux décisions.

**HOME** consomme lui aussi une décision valide. Après qualification distincte du trajet de retour, le pont exige en plus le booléen real.commissioned_control_envelope.home_path_checked dans config/limits.yaml. Absent par défaut. Ne l’activer que pour un trajet effectivement vérifié. HOME remplace l’action de ce run.

```bash
ros2 service call /orthoalign/esp32/home orthoalign_s7_interfaces/srv/Execute \
  "{confirm: true, run_id: '<ID_LU>'}"
```

### Verrous du pont

- PING et ETAT toutes les 400 ms hors transaction. État récent de moins de 1,5 s exigé à la capture, puis interrogation directe avant mouvement. Écart S7 maximal de 1 µs.
- Port exclusif à 115200 baud, DTR et RTS désactivés avant ouverture. STOP sur groupe de rappel séparé et lecteur dédié. Les topics ne fournissent aucune ligne série.
- Réutilisation de permit, translate et safe_tree de tools/send_esp32.py. Contrôle de la paire, du résultat M3T, de la proposition, du dernier run, de boot_id et des empreintes locales. Refus de HOLD et TYPE_INVALID.
- Si moins de 600 ms restent sur les deux secondes, nouvelle capture et recalcul. Même action, même ligne série, même classe, calibration et position de départ exigées. Sinon RECONFIRM ou HOLD. Après plus de 60 s d’expiration, refaire explicitement la capture. Aucun expires_ns n’est prolongé.
- command.sent est créé exclusivement avant émission. Après erreur ou ACK manquant, inspecter le banc et créer une nouvelle mesure. Ne jamais supprimer le marqueur pour rejouer une commande.
- Le mode autonome reste disponible après fermeture des nœuds. Les fichiers runs/.ros_* assurent la coordination locale des seuls nœuds ROS.

## 7. Portée des essais

Compilation des deux packages sous Humble x86-64 et Python 3.10. Tests logiciels avec pseudo-terminal, renouvellement simulé et relecture DDS des trois nœuds sans interface graphique. La validation ARM64, le rendu graphique de RViz2, l’inférence TensorRT, le recalage sur vraies caméras et les mouvements physiques restent à effectuer sur la Jetson et le banc.
