# GUIDE D'INSTALLATION — JETSON ORIN NANO

Cible : Ubuntu 24.04 ARM64, Python 3.12, ROS 2 Jazzy, JetPack/TensorRT fourni
par NVIDIA, OpenCV 4.11. Le contrôleur live n'installe rien dans la NVS et ne
reflashe pas l'ESP32.

## 1. Récupérer le dépôt

```bash
cd ~
git clone https://github.com/yoman-06/orthoalign-ai.git
cd orthoalign-ai
git fetch origin
git checkout integration/orthoalign-gpu-live
```

Le dépôt contient déjà le modèle SEG existant
(`orthoalign_p09/weights/model.onnx`, même empreinte que `best.onnx` de
l'archive) et les 30 poses (`config/poses30.json`). Ne pas dupliquer le modèle.

## 2. Dépendances système et Python

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip v4l2-utils \
  ros-jazzy-ros-base ros-jazzy-rosbridge-suite
sudo usermod -aG dialout,video "$USER"
```

Se déconnecter/reconnecter après l'ajout aux groupes. Vérifier :

```bash
id
python3 -m pip --version
source /opt/ros/jazzy/setup.bash
ros2 --version
python3 -c 'import rclpy, cv2, serial, flask, tornado; print("imports OK")'
```

Installer les dépendances Python du contrôleur (TensorRT reste fourni par
JetPack, il n'est pas dans `pip`) :

```bash
python3 -m pip install -r requirements-live.txt
python3 -c 'import tensorrt as trt; print(trt.__version__)' || \
  echo "TensorRT Python absent : le contrôleur utilisera OpenCV DNN/CPU, explicitement."
command -v trtexec || ls -l /usr/src/tensorrt/bin/trtexec
```

Ne pas installer un TensorRT pip générique par-dessus JetPack. En cas de doute,
lire `GPU_FR.md` de l'archive : le fait que `trtexec` existe ne garantit pas
l'import Python de `tensorrt`.

## 3. Caméras

Les deux caméras doivent être des périphériques USB physiques distincts,
MJPG, 2560×1440, 15 images/s. Le gestionnaire teste chaque nœud `/dev/videoN`
et regroupe les nœuds par chemin USB : deux indices d'une même caméra ne
deviennent jamais TOP et SIDE.

```bash
ls -l /dev/v4l/by-path/ /dev/serial/by-id/
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
```

Si la détection automatique est ambiguë, fixer dans `.env` :

```dotenv
ORTHO_TOP=/dev/v4l/by-path/pci-...-video-index0
ORTHO_SIDE=/dev/v4l/by-path/pci-...-video-index0
```

Préférer les chemins `/dev/v4l/by-path/` stables. Inverser TOP/SIDE est possible
depuis l'interface avant armement (bouton **Inverser TOP/SIDE**, phase OFF).

## 4. ESP32 OA6-P09

La cible V2 est **OA6-P09**, CH0–CH5 hexapode, **CH6 = S7**, CH340, 115200
bauds, PCA9685 0x40. La NVS contient les six calibrations. Une carte encore en
OA5-S7B doit être mise à jour de façon supervisée avant le banc (aucun flash
automatique depuis les scripts) ; l'ancienne version reste conservée.

- **Ne pas effacer la NVS.**
- **Ne pas reflasher** une carte déjà en OA6-P09 avec NVS validée.
- Ne pas utiliser OA5 avec la banque 12 tests ni envoyer `combo` à OA5.
- Ne pas remplacer le firmware par P09_REAL (ancien banc sans rail).

Dossier Arduino cible (cinq fichiers) :
`orthoalign_p09/firmware/OA6_P09/` — `OA6_P09.ino`, `Banc.h`,
`Geometrie.h`, `Path.h`, `Combo.h`. La carte documentée pour cette série est
**ESP32 Dev Module**, Arduino-ESP32 **2.0.17**, bibliothèques Adafruit PWM
Servo Driver Library et BusIO (voir la compilation préparée). Sélectionner
toujours la carte réellement branchée, conserver son profil de partitions et
désactiver l'effacement complet. Vérifier l'identité :

```bash
ls -l /dev/serial/by-id/
# port CH340 unique, ou ORTHO_ESP dans .env
```

Au démarrage du contrôleur, aucune trame moteur n'est envoyée. L'identification
`OA6 READY` et le contrôle NVS sont faits seulement lors du clic **Armer**.

## 5. Configuration `.env`

```bash
cp .env.example .env
chmod 600 .env
```

Pour un fonctionnement deux machines sur réseau de laboratoire de confiance :

```dotenv
ORTHO_API_HOST=0.0.0.0
ORTHO_API_PORT=5000
ORTHO_WS_HOST=0.0.0.0
ORTHO_WS_PORT=8765
ORTHO_CORS_ORIGINS=*
ORTHO_TOP=
ORTHO_SIDE=
ORTHO_ESP=
```

Sinon garder `127.0.0.1` et utiliser le tunnel SSH (solution de secours).
Limiter l'accès réseau au réseau du banc. Aucun mot de passe n'est stocké.

## 6. Compiler les interfaces ROS 2

```bash
source /opt/ros/jazzy/setup.bash
cd ~/orthoalign-ai
colcon build --symlink-install --packages-select orthoalign_interfaces orthoalign_core orthoalign_cpp
source install/setup.bash
cd orthoalign_p09/ros2_ws
colcon build --symlink-install --packages-select orthoalign_s7_interfaces orthoalign_ros2
cd ../..
```

`orthoalign_live` n'est pas un package colcon : c'est le contrôleur Python
autonome lancé par `START_JETSON.sh`. Le pont ROS 2 est un nœud `rclpy` du même
processus Python. `orthoalign_s7_interfaces` permet le topic
`/orthoalign/esp32_commanded`.

## 7. Préparer le moteur et vérifier

```bash
# Sans serveur actif
python3 -m orthoalign_live.check_gpu --json
bash tools/build_cuda_resize.sh      # optionnel, redimensionnement CUDA local
./CHECK_SYSTEM.sh --fast             # aucun mouvement, port série non ouvert
```

Le premier chargement peut construire un moteur TensorRT (plusieurs minutes) et
le mettre en cache dans `engines/`. Le cache est local, ignoré par Git, et ne
doit pas être copié depuis une autre machine.

Le champ `vision.backend` indique le moteur réel : `TensorRT GPU · ...`,
`OpenCV DNN CUDA`, ou `ONNX Runtime CPU`. Si seul le CPU est disponible,
`vision.gpu_active` reste `false`. `./START_JETSON.sh` affiche le résultat de
préparation et le journal `logs/live/gpu-check.log`.

## 8. Vérification avant la première séance

- Zone dégagée, plateau soutenu, S7 physiquement à 180°, course 120–180° libre,
  arrêt d'urgence vérifié.
- Aucun ancien programme OrthoAlign ne tourne (`camera_node`,
  `esp32_bridge_node`, `hybrid_bench/server.py`, ancien serveur du twin…).
- Les caméras sont libres : `fuser -v /dev/video0 /dev/video1`.
- Le port série est libre : `fuser -v /dev/serial/by-id/...`.
- `ORTHO_LEGACY_HARDWARE` n'est pas défini.
- Le digital twin est lancé sur le PC (Sunshine/Moonlight), pas sur la Jetson
  avec un rendu WebGL lourd.

## 9. Lancement

```bash
./START_JETSON.sh
```

Le script vérifie le matériel, prépare le moteur, démarre le contrôleur, le
pont ROS 2, le WebSocket, et `rosbridge` si installé, puis affiche les adresses.
Il ne déclenche **aucun mouvement**. Fermer le terminal ou Ctrl-C arrête le
contrôleur après un STOP logiciel.

Voir [GUIDE_LANCEMENT.md](GUIDE_LANCEMENT.md) et
[GUIDE_DEMONSTRATION.md](GUIDE_DEMONSTRATION.md).
