# ORTHOALIGN AI

Banc expérimental de réalignement de fragments tibiaux imprimés en 3D (coupe
transversale, maquette inerte, aucun usage clinique). Le contrôleur matériel
unique tourne sur la Jetson ; le Digital Twin React/Three.js original tourne sur
le PC de visualisation (Sunshine/Moonlight), sans DGX.

## Architecture intégrée

- **Jetson** : `orthoalign_live` possède **seul** les deux caméras et l'ESP32
  CH340 (OA6-P09, S7 sur CH6). Il gère les 3 préréglages issus des 30 poses, la calibration S7, l'IK, les
  sécurités, l'inférence SEG GPU/CPU, les mesures OpenCV et la télémétrie.
- **Digital Twin** : l'application React originale (salle, GLB, maquette,
  workflows, panneaux) reste l'interface principale. Elle reçoit les consignes
  intermédiaires pendant les mouvements et applique les transformations 3D.
- **ROS 2** : le pont `orthoalign_live.ros_bridge` publie en lecture seule les
  topics `/ortho/...` (voir [ARCHITECTURE_ROS2.md](docs/ARCHITECTURE_ROS2.md)).
  Le navigateur utilise de préférence `/ortho/twin/state` via rosbridge, avec
  repli WebSocket puis SSE.
- **Mode synthétique** : `START_JETSON.sh --synthetic` fournit un banc logiciel
  explicitement identifié (aucun port série, aucune caméra, aucun mouvement).

```mermaid
flowchart LR
  CAM[2 caméras USB] --> LIVE[Jetson<br/>orthoalign_live]
  ESP[ESP32 OA6-P09] <--> LIVE
  LIVE -->|ROS 2 DDS| ROSB[Pont ROS 2 lecture seule]
  LIVE -->|WebSocket/SSE 10 Hz| TWIN[Digital Twin original]
  ROSB -->|rosbridge| TWIN
  LIVE -->|HTTP commandes validées| TWIN
  TWIN --> BROWSER[Navigateur WebGL 2<br/>PC / Sunshine-Moonlight]
```

## Sessions et automatisation

Voir [le guide des workflows OA6](docs/WORKFLOWS_OA6.md) pour déployer la
modification locale, configurer les cinq destinations et relier ngrok au seul
port des callbacks. Le Twin affiche les réponses de session et d’acquisition
reçues. Le changement de vue conserve la session et la télémétrie.

## Démarrage rapide

Sur la Jetson, utiliser la version avec les trois préréglages. Le commit
`163d109` seul ne contient pas ces modifications. Vérifier la présence de
`config/fracture_presets.json` avant tout démarrage.

```bash
cd orthoalign-ai
git checkout integration/orthoalign-gpu-live
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
pip install -r requirements-live.txt
./CHECK_SYSTEM.sh --fast          # diagnostic, AUCUN mouvement
./START_JETSON.sh
```

Sur le PC de visualisation (sans DGX), dans le dépôt
`traumatologie-digitaltwin` :

```bash
git checkout feature/oa6-three-presets
# .env.local : ORTHO_JETSON_HOST=... (direct) ou ORTHO_JETSON_SSH=utilisateur@jetson (tunnel)
./START_DGX.sh
```

Le Digital Twin est servi sur `http://127.0.0.1:5173/` (port configurable) et
le navigateur Windows l'affiche via Sunshine/Moonlight. Dans l'interface,
choisir **Démarrer la session** et vérifier les deux caméras. Dans **Banc P09**,
après les vérifications du banc, confirmer et utiliser **Armer** puis
**Simuler une fracture**. Les deux vues permettent de piloter le banc physique.

### Lancer les deux machines en une commande (depuis le PC)

Le script `RUN_BANC_PC.sh` démarre le contrôleur OA6 et ROS 2 sur la Jetson par
SSH, attend l'API, puis lance le Digital Twin sur ce PC :

```bash
cd ~/OA/backend
export ORTHO_JETSON_SSH=myi@192.168.1.42   # ou dans le .env.local du Twin
./RUN_BANC_PC.sh
```

Le chemin distant par défaut est `~/OA/backend`. Le Twin utilisé par défaut est
celui du Bureau Windows de sa3d. Définir `ORTHO_TWIN_DIR` pour un autre chemin.
En mode réel, le script demande de
taper `OUI` après vérification du banc ; il n'arme ni ne commande aucun
mouvement. `--synthetic` démarre le backend sans matériel, `--dry-run` affiche
le plan sans connexion, `--keep-remote` laisse la Jetson active en sortie,
`--no-open` n'ouvre pas le navigateur. Ctrl-C arrête le Twin, son tunnel et,
si ce script l'a démarré, le contrôleur Jetson. Un backend déjà actif est
réutilisé et n'est pas arrêté.
Le détail est dans [GUIDE_DEMONSTRATION.md](docs/GUIDE_DEMONSTRATION.md).

## Ce que fait le cycle

1. **Armer** : ouvre la liaison OA6-P09, vérifie `OA6 READY` et la NVS sans
   l'écrire, met HOME, exécute les douze autotests X±, Y±, Z±, roulis±,
   tangage±, lacet± (chacun depuis HOME avec retour HOME), puis un COMBO
   continu de 240 pas de 20 ms qui termine à HOME. S7 est ensuite approché à
   120° pour la référence visuelle, puis reculé à 180° avec contrôle du
   dégagement. Aucun sélecteur d'amplitude : le plan fourni est déjà dimensionné.
2. **Simuler une fracture** tire F1, F2 ou F3 sans répétition avant
   épuisement. Chaque tirage fige la fracture et son alignement pour le cycle.
3. **Rejeter** refait les mesures et vérifie un nouveau plan sans mouvement.
   **Annuler** clôt la session et verrouille STOP. **Valider** rejoue le trajet inverse via HOME, applique la consigne
   finale si elle diffère de HOME, vérifie le retrait avant rapprochement S7
   et affiche les résidus observés. Au cycle suivant, le plateau revient à
   HOME après retrait vérifié, avant la nouvelle fracture.
4. **STOP** : disponible en permanence, verrouille le contrôleur. Il fige les
   consignes ; il ne garantit pas la disparition du couple. Couper l'alimentation
   et utiliser l'arrêt d'urgence avant inspection.

## Ajuster les trois alignements

Sur la Jetson, modifier uniquement le champ `alignment` de la fracture concernée
dans [config/fracture_presets.json](config/fracture_presets.json). Le panneau
Banc P09 indique l’identifiant F1 (latérale), F2 (verticale) ou F3 (angulaire)
et les deux consignes. Les caméras fournissent les contrôles et le bilan.
Les consignes sont prédéfinies, sans calcul automatique de correction par IA.

- Ordre des six valeurs absolues par rapport à HOME : X, Y, Z en millimètres,
  puis roulis, tangage, lacet en degrés. Quatre décimales maximum. Les six
  zéros initiaux correspondent à HOME et restent à vérifier sur la maquette.
- Limites logicielles avant approche S7 : X de 0 à 0,4 mm, Y ±0,35 mm,
  Z ±0,30 mm, roulis ±0,45°, tangage et lacet ±0,15°. Les contrôles IK,
  PWM, caméra et firmware restent obligatoires. Ces limites ne garantissent
  pas le dégagement physique. Ne pas modifier la calibration pour les élargir.
- Conserver les identifiants 1, 2, 3 dans l’ordre et trois fractures distinctes
  issues de la banque existante. Le fichier est relu avant armement et à
  chaque demande de fracture. Une modification pendant un cycle ne change
  jamais la solution du cycle en cours. Si le fichier est invalide, corriger
  le fichier avant la prochaine demande.
- Contrôle logiciel sans accès au matériel depuis le backend :
  `python3 -m orthoalign_live.preflight --no-hardware-probe`.
  La simulation vérifie le routage des commandes. Les résidus simulés ne
  permettent pas de calibrer les os de la maquette.

## Règles de sécurité et de propriété unique

- **Un seul processus** peut ouvrir l'ESP32 et les deux caméras (verrou
  exclusif `orthoalign_live`). Les anciens serveurs et nœuds matériels sont
  isolés : `hybrid_bench/server.py` refuse de démarrer si le verrou est pris ;
  les nœuds ROS historiques (`camera_node`, `esp32_bridge_node`, `panel_node`,
  pont C++, pont P09) exigent explicitement `ORTHO_LEGACY_HARDWARE=1`.
- **Ne pas reflasher** une carte déjà en OA6-P09 avec les calibrations NVS
  validées. La source de référence est
  `orthoalign_p09/firmware/OA6_P09/` (cinq fichiers). La version OA5-S7B reste
  conservée pour retour arrière ; aucun flash automatique n'est effectué par
  les scripts. Ne pas effacer la NVS ni changer les conventions cinématiques.
- La table S7 physique 120–180° est dans `config/s7_calibration.json` avec les
  deux courbes (approche et retour) et l'hystérésis. Elle est chargée
  automatiquement ; le jeu n'est jamais supposé proportionnel à l'angle.
- Les images brutes 2560×1440 restent locales. Les flux réseau sont des
  vignettes 960×540. Le calcul est en pixels et degrés projetés ; aucune mesure
  métrique n'est inventée sans calibration géométrique.
- Les états `POS` du firmware sont des **consignes de trajectoire**, pas des
  mesures d'encodeurs. Les mesures d'image sont séparées et horodatées.

## Vision et GPU

- Modèle unique : `orthoalign_p09/weights/model.onnx` (SEG YOLO existant,
  même empreinte que `best.onnx` de l'archive). Aucun nouvel entraînement.
- Ordre des moteurs : TensorRT GPU (FP16 si compatible) → OpenCV DNN CUDA →
  ONNX Runtime CPU. Le moteur réellement actif est dans `vision.backend` et
  `vision.gpu_active`. Il n'est jamais affiché « GPU actif » pour un calcul CPU.
- Moteur TensorRT construit localement et mis en cache dans `engines/`
  (ignoré par Git, jamais partagé entre machines). Le redimensionnement CUDA
  peut être compilé localement avec `tools/build_cuda_resize.sh`.
- ROIs prioritaires : 1.0 normale pour TOP, 0.7 normale pour SIDE ; une ROI
  valide suffisante arrête les essais suivants. Le résultat affiche masques,
  axes, extrémités, keypoints, écart axial projeté, décalage transversal,
  angle relatif et confiance. Les critères sont propres à chaque étape :
  recul vérifié sur TOP/SIDE avec T01 en mouvement, T02 stable, deux
  acquisitions fraîches et médiane ; résidus finaux affichés sans blocage.
  Le pipeline live n'utilise aucune détection de vis.

## ROS 2

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select orthoalign_interfaces orthoalign_core orthoalign_cpp
ros2 topic list | grep '^/ortho'
ros2 topic echo --once /ortho/system/state std_msgs/msg/String
```

Le pont est lancé par `START_JETSON.sh`. Il ne possède ni caméra ni série et
n'accepte aucune commande. Les commandes opérateur restent centralisées et
validées par le contrôleur HTTP (génération, confirmation, état, busy, cœur de
sécurité). Voir [ARCHITECTURE_ROS2.md](docs/ARCHITECTURE_ROS2.md).

## Tests

```bash
# Backend, sans matériel (venv local ou système)
source .venv/bin/activate
python3 -m pytest -q tests
# Digital Twin
cd ../traumatologie-digitaltwin && python3 -m pytest -q tests && npm run build
# Diagnostic
./CHECK_SYSTEM.sh --fast
# Banc synthétique complet (aucun mouvement physique)
./START_JETSON.sh --synthetic
# puis, dans le dépôt twin, avec Playwright/Chromium installés :
npm run test:e2e:synthetic
```

Le rapport complet, les résultats réellement obtenus et ce qui reste à vérifier
sur la maquette sont dans [RAPPORT_TESTS.md](docs/RAPPORT_TESTS.md).
Derniers résultats logiciels : backend **53 tests**, Twin **8 tests**, oracle
C++ OA6 **126/126**, E2E synthétique deux cycles via ROS 2.

Pour le PC sans DGX, voir [GUIDE_INSTALLATION_PC.md](docs/GUIDE_INSTALLATION_PC.md)
et la configuration Sunshine/Moonlight.

## Documentation

- [ARCHITECTURE_ROS2.md](docs/ARCHITECTURE_ROS2.md) — schéma, topics, QoS, unités.
- [GUIDE_INSTALLATION_JETSON.md](docs/GUIDE_INSTALLATION_JETSON.md)
- [GUIDE_INSTALLATION_PC.md](docs/GUIDE_INSTALLATION_PC.md)
- [GUIDE_LANCEMENT.md](docs/GUIDE_LANCEMENT.md)
- [GUIDE_DEMONSTRATION.md](docs/GUIDE_DEMONSTRATION.md)
- [GUIDE_DEPANNAGE.md](docs/GUIDE_DEPANNAGE.md)
- [RAPPORT_TESTS.md](docs/RAPPORT_TESTS.md)
- `.env.example` et `config/banc.env.example` (valeurs locales, aucun secret).

## Legacy conservé mais isolé

Les briques de recherche antérieures restent dans le dépôt (hybrid_bench
P09_REAL, pipeline M3/M3T/M4, gateway et webhooks optionnels, ancien pont ROS).
Elles ne sont pas lancées par `START_JETSON.sh`. Pour un essai legacy explicite,
définir `ORTHO_LEGACY_HARDWARE=1` et un seul ancien chemin à la fois. Le
serveur historique `hybrid_bench/server.py` demande le même verrou matériel
exclusif. Les webhooks ne sont plus versionnés : fournir
`ORTHO_WEBHOOK_WF1..WF4`.
