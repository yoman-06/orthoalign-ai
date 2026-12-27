# RAPPORT DE TESTS — OA6-P09 / V2, PC SANS DGX

Essais du **25 décembre 2026** sur le PC Windows + WSL2 Ubuntu 24.04
(x86_64), sans Jetson connectée, sans caméra USB, sans ESP32, sans DGX et sans
TensorRT. **Aucun mouvement physique n'a été commandé, aucun flash n'a été
effectué, aucun test matériel n'est déclaré réussi.**

Environnement :

- Python 3.12.3 ; `.venv` local avec `numpy 1.26.4`, OpenCV `4.11.0`,
  ONNX Runtime `1.23.2`, Flask 3.0.2, Tornado 6.4, pyserial 3.5, rclpy Jazzy ;
- Node 22.24.0, npm 10.9.9, Vite 7.3.8, TypeScript 5.9.3 ;
- ROS 2 Jazzy ; SunshineService Windows **Running** ; accès navigateur Windows
  à `http://127.0.0.1:5173/` vérifié en HTTP 200 ;
- Arduino CLI 1.6.1 installé localement, cœur `esp32:esp32@2.0.17`, FQBN
  documenté `esp32:esp32:esp32` (ESP32 Dev Module), Adafruit PWM Servo Driver
  Library 3.0.3 et BusIO 1.17.4.

## Résultats

| Suite | Résultat |
|---|---|
| Backend, 53 tests (venv V2) | **53 passed**, 39,74 s |
| Backend, tests C++ OA6 intégrés | **test6 : 126/126 contrôles OK**, cycle et watchdog OK |
| Digital Twin, 8 tests | **8 passed** |
| TypeScript / build Vite | **succès** |
| E2E navigateur, source **WebSocket** | **2 cycles complets**, `E2E SYNTHÉTIQUE OK` |
| E2E navigateur, source **ROS 2** | **2 cycles complets**, `E2E SYNTHÉTIQUE OK` |
| Pont ROS 2 en direct 5 s | **51 états / 5 s (~10,2 Hz)**, 10 images / 5 s |
| Télémétrie synthétique | **10,0 Hz**, âge p95 3,4 ms, RTT HTTP 4,7 ms |
| Compilation Arduino OA6-P09 | **succès**, 319 581 octets (24 %) flash, 22 644 (6 %) RAM |
| Diagnostic `CHECK_SYSTEM.sh --fast` | bloqueurs **attendus** caméras 0 / ESP32 absent |
| Tests p09 historiques (venv) | **191 passed, 16 skipped, 2 échecs d'environnement** |

## Ce qui a réellement été vérifié

### Contrat OA6 V2

- Plan `config/poses30.json` : **30 poses + 12 autotests**, empreinte canonique
  `00169df9b729b1a447552339650877db6d073662c8b32dd00f6ec078945d39f6`.
- 12 autotests X±, Y±, Z±, roulis±, tangage±, lacet±, chacun avec retour HOME ;
  COMBO 240 pas de 20 ms, formule de `Combo.h`, HOME final ; T01 retiré.
- `OA6 READY` avant armement, `OA6 ACTIVE` en garde ; refus d'un ancien OA5.
- Compatibilité OA6 : `limit`, `arm`, `move`, `rail`, `combo`, `ping`, `stop`,
  trames POS/DONE 14 champs. Le lien série réel n'a pas été ouvert.
- API : **pct rejeté** (`Client obsolète`) ; aucune transmission de pct par le
  panneau ; aucun sélecteur d'amplitude, aucun scénario manuel.
- Normalement, les boutons sont exactement **Armer** (OFF), **Fracture**
  (READY/NEAR), **Valider** (OUT), **STOP** toujours. Les actions de reprise
  restent explicites uniquement dans les phases d'erreur (`Reprendre la mesure`,
  `Revoir sans mouvement`, `Mesurer puis reculer S7`, `Vérifier puis approcher S7`).
- Le test E2E vérifie le nombre de boutons normaux (2 : action + STOP), le
  libellé `Trajet inverse des consignes`, les résidus non bloquants, l'absence
  de `Scénario suivant`/`Démo` dans le panneau, l'absence d'amplitude et de
  liste déroulante, et que STOP reste actif pendant l'armement.
- Refus STOP : le serveur accepte STOP alors que `busy` est tenu ; l'onglet
  fermé ouvre le heartbeat et le contrôleur se verrouille.

### Critères de vision et sécurité

- Le `TOLERANCE_PX` global a été supprimé. Chaque étape a son critère :
  - proximité : deux acquisitions fraîches, jeu inférieur au retrait, T02 stable ;
  - recul : médiane de 3 acquisitions, jeu > 3 px, T01 mobile > 3 px, T02
    stable ≤ 3 px, axes T01/T02 stables ;
  - bilan : résidus médians affichés, jamais bloquants.
- Rejet d'une valeur aberrante par médiane et par axe ; une vue figée lève une
  erreur et verrouille STOP ; une mesure manquante reste `null`/indisponible.
- Tests ajoutés : recul réel bruité accepté, faux recul (T02 mobile) refusé,
  erreur d'axe de masque refusée, outlier rejeté, résidu final imparfait
  (latéral 7 px, angle 4°) accepté, détection absente refusée, vue figée
  verrouillée, perte heartbeat en banc armé, STOP pendant opération.
- Aucune détection de vis dans le chemin live ; aucune silhouette n'est
  recopiée. Les mesures restent px/deg. Le repli **OpenCV pur** en l'absence
  totale de masque SEG n'est pas activé ; le chemin testé est SEG+OpenCV, avec
  essais ROI/CLAHE, morphologie, composantes connexes et ajustement robuste.
- Le champ `method` distingue `SEG+OpenCV`, `SEG+OpenCV partiel` et
  `mesure invalide`.

### API, télémétrie, ROS 2 et Twin

- API, images, actions, génération, confirmation, verrous, heartbeat, canal
  WebSocket dédié et SSE testés.
- Pont ROS 2 en lecture seule : 51 états/5 s, images compressées, types
  `Pose6D`/`Esp32State`, conversions mm/deg → m/rad. Aucune commande moteur
  n'est souscrite.
- Twin original : E2E deux cycles en WebSocket puis en ROS 2, source affichée,
  `data-live-*`, 78 matrices, T01 à 180°/−0,0060 m puis 120°/+0,0100 m,
  deux vues, trajet inverse, résidus, STOP. Les captures de préparation sont
  explicitement synthétiques.
- `VITE_USE_ROSBRIDGE=0` n'a été utilisé que par variables d'environnement de
  test ; aucun fichier persistant ne contient 0. Le build final et la démo
  utilisent ROS 2 (`VITE_USE_ROSBRIDGE=1`).
- SunshineService était en cours ; l'interface est servie par WSL et a été
  ouverte/testée dans Chromium headless (SwiftShader). Le rendu GPU WebGL réel
  dans une session Sunshine/Moonlight n'a pas été mesuré.

### Arduino

- Dossier final : `orthoalign_p09/firmware/OA6_P09/` — cinq fichiers.
- Compilation réelle avec Arduino CLI 1.6.1, cœur 2.0.17, FQBN
  `esp32:esp32:esp32`, bibliothèques Adafruit 3.0.3 / 1.17.4.
- Résultat : 319 581 octets (24 %) de flash programme, 22 644 octets (6 %) de
  RAM statique. **Compilation uniquement** : la carte réelle doit être confirmée
  (ce FQBN est celui du modèle ESP32 Dev Module documenté dans le dépôt), et
  le téléversement est laissé à l'opérateur du 26 décembre.
- Les tests hôtes C++ (stubs) ne remplacent pas la compilation Arduino ni un
  essai de carte. La NVS n'a été ni lue en écriture ni effacée.

## Script deux machines

`RUN_BANC_PC.sh` : syntaxe Bash vérifiée, bloc de démarrage distant extrait et
exécuté localement en mode synthétique — `REMOTE_LAUNCHED`, `REMOTE_READY`, puis
seconde exécution `REMOTE_ALREADY synthetic=true`. L'API locale a répondu
`OA6-P09`, phase `OFF`. Le transport SSH réel PC→Jetson, le tunnel du Twin et
la confirmation interactive n'ont pas été exécutés depuis cette session.

## Tests non exécutés / limites

- **Matériel** : caméras 2K MJPG, ESP32 CH340, OA6 réellement flashé, NVS,
  S7, hexapode, autotests physiques, COMBO physique, arrêt matériel, watchdog.
- **Jetson/TensorRT/CUDA** : aucun binding TensorRT, aucun GPU de calcul ;
  le repli CPU explicite et le chemin SEG+OpenCV sur images de démonstration
  sont testés. Les temps GPU/Jetson, FPS caméra réels et empreinte mémoire
  Jetson restent inconnus.
- **Flash Arduino** : non effectué ; carte cible à confirmer. Ne pas confondre
  compilation et test matériel.
- **OpenCV pur** : fallback sans SEG non activé.
- **Réseau** : latence Jetson→PC, DDS inter-machines, tunnel SSH réel à valider
  demain. Le PC a testé le chemin local (même machine) en WebSocket et ROS 2.
- **Moonlight** : service Sunshine vérifié et URL Windows testée ; stream
  Moonlight réellement ouvert non testé ici.
- **Tests p09 historiques** : 191 réussis, 16 ignorés, 2 échecs d'environnement :
  `test_usb_s7` demande un pseudo-terminal (`/dev/pty` indisponible dans cette
  session) et `test_native_rgb_with_known_start` invoque le binaire historique
  `orthoalign_p09/build/refine` (code 127, dépendance native absente). Ces deux
  échecs ne sont pas dans le chemin OA6 live.

## Commandes de reproduction

```bash
cd /home/sa3d/ORTHOALIGN-AI
source .venv/bin/activate
python3 -m pytest -q tests
# hôtes C++
D=$(mktemp -d)
for n in cycle test6; do
  g++ -std=c++17 -O2 -Iorthoalign_p09/firmware/OA6_P09 \
    -Itests/firmware_oa5/stubs tests/firmware_oa6/$n.cpp -o "$D/$n"
done
"$D/cycle"; WATCH=1 "$D/cycle"

# Arduino (outil local dans .tools/arduino)
export HOME="$PWD/.tools/arduino/home"
export ARDUINO_CONFIG_FILE="$PWD/.tools/arduino/arduino-cli.yaml"
.tools/arduino/bin/arduino-cli compile --fqbn esp32:esp32:esp32 \
  orthoalign_p09/firmware/OA6_P09

# Twin
cd digitaltwin/traumatologie-digital-twin-main
npm run build
python3 -m pytest -q tests

# Démonstration synthétique PC
cd /home/sa3d/ORTHOALIGN-AI
source .venv/bin/activate
bash START_JETSON.sh --synthetic --no-ros
# autre terminal, Twin sur le PC :
cd digitaltwin/traumatologie-digital-twin-main
ORTHO_TWIN_HOST=127.0.0.1 ORTHO_TRANSPORT=direct ORTHO_JETSON_HOST=127.0.0.1 \
  VITE_USE_ROSBRIDGE=0 bash START_DGX.sh --no-open
# puis test navigateur (Chromium installé) :
npm run test:e2e:synthetic
```

Pour tester la voie ROS 2 sur le PC : lancer le backend sans `--no-ros`, puis le
Twin sans `VITE_USE_ROSBRIDGE=0` (rosbridge sur 9090). C'est la voie validée par
le second E2E (`source ros2`). Pour le banc réel, les caméras et le CH340 sont
sur la Jetson ; ne pas lancer ce backend synthétique avec le matériel.

## Interprétation

Les tests logiciels de l'OA6 V2 valident le contrat, les 12+30 entrées, les
critères de sécurité, la médiane, les protections, la télémétrie, le Twin et
la compilation Arduino. Ils ne valident ni la précision du banc, ni la NVS, ni
le câblage, ni le flash, ni le rendu GPU réel. **Aucune validation synthétique
ne vaut essai physique.**
