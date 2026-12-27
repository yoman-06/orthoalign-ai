# ARCHITECTURE ROS 2 — intégration OA6-P09

## Vue d'ensemble

```mermaid
flowchart TB
  subgraph JETSON["NVIDIA Jetson Orin Nano (propriétaire matériel UNIQUE)"]
    C[CameraPair<br/>TOP + SIDE, 2560×1440 MJPG 15 fps]
    E[OA6-P09<br/>CH0..CH5 hexapode, CH6 S7]
    V[SEG<br/>TensorRT / OpenCV CUDA / ORT CPU]
    LC[LiveController<br/>30 poses, S7, IK, STOP, heartbeat]
    API[HTTP API :5000]
    WSB[WebSocket 8765<br/>/ws télémétrie · /heartbeat]
    RB[orthoalign_live.ros_bridge<br/>lecture seule]
    C --> LC
    E <--> LC
    LC --> V
    V --> LC
    LC --> API
    LC --> WSB
    LC -->|HTTP /api/telemetry 10 Hz| RB
  end

  subgraph ROS["ROS 2 Jazzy · DDS · ROS_DOMAIN_ID commun"]
    T[/ortho/twin/state/]
    P[/ortho/platform/pose_commanded/]
    S[/ortho/system/state/]
    I[/ortho/cam_*/image/compressed/]
    T -.->|rosbridge 9090| RX[Digital Twin React]
    P -.-> RX
    S -.-> RX
    I -.-> RX
  end
  RB --> T
  RB --> P
  RB --> S
  RB --> I
  API <-->|status, actions confirmées| TW[Digital Twin original]
  WSB -->|télémétrie directe + heartbeat| TW
  TW --> BROWSER[Navigateur WebGL 2 sur PC<br/>Sunshine/Moonlight. Le serveur seul ne déporte pas WebGL.]
```

## Propriété unique du matériel

Un seul processus, `python3 -m orthoalign_live.server`, ouvre :

- les deux caméras physiques (détection par chemin USB, un seul nœud par caméra) ;
- le port série CH340, en mode exclusif, à 115200 bauds ;
- l'instance unique du modèle SEG dans le pipeline de contrôle.

Il détient le verrou `/tmp/orthoalign-<uid>-hardware.lock` et les verrous
`cameras` et `serial`. L'ancien serveur `hybrid_bench/server.py` utilise le même
verrou `hardware`. Les anciens nœuds matériels ROS et le pont C++ refusent de
démarrer sans `ORTHO_LEGACY_HARDWARE=1`. `START_JETSON.sh` ne lance aucun de ces
chemins legacy.

Le cycle OA6-P09 est : Armer (12 autotests + COMBO 240 pas), Fracture,
Valider, STOP. Aucune sélection d'amplitude n'est acceptée par l'API.

Le pont ROS 2 est strictement en **lecture seule** : il lit `/api/telemetry` et
publie. Il n'ouvre ni caméra ni série et n'abonne aucun topic de commande. Une
commande venant du Digital Twin passe par l'API HTTP du contrôleur, avec
contrôle d'état, de génération (anti-double-clic), de confirmation opérateur et
de verrou d'action. Le STOP est toujours accepté. Un heartbeat WebSocket
indépendant du rendu maintient le contrôleur tant que l'onglet du Digital Twin
est réellement ouvert ; sa fermeture déclenche le STOP de sécurité.

## Lancement du pont

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source orthoalign_p09/ros2_ws/install/setup.bash
export ROS_LOG_DIR="$PWD/logs/ros"     # dossier accessible en écriture
python3 -m orthoalign_live.ros_bridge --api http://127.0.0.1:5000
```

`START_JETSON.sh` lance automatiquement ce pont si `rclpy` est disponible, puis
`rosbridge_server` sur 9090 si le paquet est installé. Le navigateur reçoit le
JSON de `/ortho/twin/state` via rosbridge (voie principale) avec repli
WebSocket 8765 puis SSE. Le rendu WebGL reste dans le navigateur, jamais sur la
Jetson.

## Topics publiés

| Nom | Type | Unités | Fréquence cible | Publisher | Abonnés attendus |
|---|---|---|---|---|---|
| `/ortho/twin/state` | `std_msgs/msg/String` (JSON `orthoalign.live.telemetry.v1`) | selon champs : mm/deg pour q, px/deg pour la vision | 10 Hz | `orthoalign_live.ros_bridge` | Digital Twin via rosbridge, diagnostics |
| `/ortho/system/state` | `std_msgs/msg/String` (JSON `orthoalign.system_state.v1`) | — | 10 Hz | même pont | supervision, UI |
| `/ortho/platform/pose_commanded` | `orthoalign_interfaces/msg/Pose6D` | **mètres et radians (SI)** | 10 Hz quand q existe | même pont | visualisation, enregistreurs |
| `/ortho/platform/commanded` | `std_msgs/msg/String` JSON | mm et degrés | 10 Hz quand q existe | même pont | UI, journaux |
| `/ortho/servos/commanded` | `std_msgs/msg/String` JSON | ticks PCA9685, µs | 10 Hz | même pont | supervision PWM |
| `/ortho/rail/commanded` | `std_msgs/msg/String` JSON | degrés, mm de jeu (table) | 10 Hz | même pont | supervision S7 |
| `/ortho/bench/commanded` | `std_msgs/msg/String` JSON | mm/deg | 10 Hz | même pont | journal de campagne |
| `/ortho/vision/errors` | `std_msgs/msg/String` JSON | px, px, deg | 10 Hz (dernière analyse) | même pont | UI/résultats |
| `/ortho/vision/keypoints` | `std_msgs/msg/String` JSON | pixels image 960×540 | 10 Hz (dernière analyse) | même pont | UI/visualisation |
| `/ortho/cam_top/image/compressed` | `sensor_msgs/msg/CompressedImage` | JPEG 960×540 | 2 Hz par défaut | même pont | UI/vision distante |
| `/ortho/cam_side/image/compressed` | `sensor_msgs/msg/CompressedImage` | JPEG 960×540 | 2 Hz par défaut | même pont | idem |
| `/ortho/vision/top/annotated/compressed` | `sensor_msgs/msg/CompressedImage` | JPEG 960×540 | 2 Hz par défaut | même pont | UI/vision distante |
| `/ortho/vision/side/annotated/compressed` | `sensor_msgs/msg/CompressedImage` | JPEG 960×540 | 2 Hz par défaut | même pont | idem |
| `/orthoalign/esp32_commanded` | `orthoalign_s7_interfaces/msg/Esp32State` | µs pour `s7_us`, mm non mesurés = NaN | 10 Hz | même pont | supervision banc |

`/orthoalign/esp32_commanded` est publié si le workspace
`orthoalign_p09/ros2_ws` est construit et sourcé. `connected` reflète la liaison
série ouverte, `armed`/`busy` la trame de commande OA6-P09 ; `s7_mm` et
`carriage_max_mm` valent **NaN** car aucune position n'est mesurée par encodeur.
`s7_us` est la consigne PWM S7. Le détail est dans le JSON
`/ortho/rail/commanded`.

### Champs principaux de `/ortho/twin/state`

- `schema`, `sequence`, `stamp_ns`, `stamp_iso`, `session_id`, `source`
  (`OA6-P09` ou `SYNTHETIC_TEST`), `synthetic`, `synthetic_notice`.
- `phase`, `armed`, `busy`, `stop`, `note`, `action`, `generation`, `percent`.
- `q` : consigne 6D `[X,Y,Z,roll,pitch,yaw]` en **mm et degrés** ; toujours une
  consigne issue du firmware, `pose_source` le rappelle.
- `rail`, `rail_direction`, `rail_ticks`, `gap_mm` (table S7 calibrée).
- `features` : mesures par vue, en pixels/deg, `valid`, `confidence`,
  `message`, `tips`, `keypoints`, `axes`.
- `vision` : moteur, device, précision, `gpu_active`, temps d'inférence.
- `link`, `cameras`, `campaign`, `trajectory`.
- `commanded_transform` : matrices 4×4 relatives au home, repère W, pour tous
  les groupes GLB (dont T01, T02, P11, chariot, palonniers et bielles).
  `source_kind` est `consigne_cinematique_non_encodeur`.
- `calibration` : table S7 chargée, y compris les deux directions.

Le JSON est strict (`allow_nan=False`) : une valeur non mesurée est `null`, pas
un nombre inventé.

## QoS

| Type de flux | Politique |
|---|---|
| Télémétrie JSON et messages typés | `RELIABLE`, `KEEP_LAST`, profondeur 2, `VOLATILE` |
| Images compressées | `BEST_EFFORT`, `KEEP_LAST`, profondeur 1, `VOLATILE` |

Les files sont volontairement courtes (1 à 2 messages) pour ne pas accumuler
des images ou des états anciens. Les images sont des vignettes ; les brutes
2560×1440 ne quittent pas la Jetson.

## Commande et sécurité

- Aucun abonnement de commande moteur dans le pont ROS 2.
- Le Digital Twin appelle `/api/action/{arm,simulate,return,resume,measure,swap,stop}`.
- L'action vérifie l'étape courante, la confirmation `ok`, la génération `g`
  (anti-double-clic), le modèle, les caméras et le heartbeat. Le contrôleur
  possède un verrou d'action unique ; une commande concurrente est refusée.
- Le guard (`guard_loop`) interroge `id` toutes les 0,45 s quand le banc est
  armé et inactif. Le firmware OA6-P09 garde son watchdog de trame (800 ms) et
  ses limites d'enveloppe, de PWM et d'arrêt d'urgence.
- Le canal `/heartbeat` sur le WebSocket 8765 horodate le heartbeat toutes les
  0,5 s tant que l'interface est ouverte. Le rendu WebGL peut bloquer le thread
  principal sans provoquer de fausse déconnexion. Si l'onglet se ferme, le canal
  tombe et le contrôleur verrouille STOP.

## Topics legacy

Les topics historiques (`/ortho/state`, `/ortho/pose_state`,
`/ortho/pose_command`, `/hexapod/*`, `/ortho/align`, `/ortho/button`, etc.)
restent dans les packages `orthoalign_core` et `orthoalign_cpp` mais ne sont pas
publiés par le contrôleur intégré. Ils appartiennent au chemin legacy explicite
`ORTHO_LEGACY_HARDWARE=1` et ne doivent pas tourner en parallèle du banc OA6-P09.
