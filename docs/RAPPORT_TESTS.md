# RAPPORT DE TESTS — INTÉGRATION ORTHOALIGN AI

Date des essais : 25 décembre 2026. Résultats sans matériel réel (WSL x86_64,
Python 3.12.3, ROS 2 Jazzy, Node 22, OpenCV 5.31/ONNX Runtime CPU, pas de
TensorRT, aucune caméra USB, aucun ESP32). **Aucun mouvement physique n'a été
exécuté et aucun test matériel n'est déclaré réussi.**

## Résumé

| Suite | Commande | Résultat |
|---|---|---|
| Backend, 45 tests | `python3 -m pytest -q tests` | **45 passed** |
| Digital Twin, 8 tests | `python3 -m pytest -q tests` | **8 passed** |
| TypeScript | `npx tsc -b` | **succès** |
| Build React/Vite | `npm run build` | **succès** (avertissement de taille de bundle) |
| ROS 2 (backend) | `colcon build --symlink-install --packages-select orthoalign_interfaces orthoalign_core orthoalign_cpp` | **3 packages OK** |
| ROS 2 (legacy S7) | `colcon build` dans `orthoalign_p09/ros2_ws` | **2 packages OK** |
| Syntaxe Python | `python3 -m compileall` | **succès** |
| Syntaxe Bash | `bash -n` sur les scripts | **succès** |
| Pont ROS 2 en direct | abonné `rclpy` 5 s | **51 messages / 5 s (~10,2 Hz)**, 10 images / 5 s par topic |
| E2E navigateur ROS 2 | `npm run test:e2e:synthetic` | **2 cycles complets**, télémétrie ROS 2, aucune erreur de page |
| Scripts | START/CHECK/STOP et START_DGX | **exécutés** (mode synthétique) |
| Performance télémétrie | `python3 -m orthoalign_live.performance --mode live` | **9,99 Hz SSE**, RTT HTTP 6,9 ms, âge médian 3,0 ms |

## Ce qui a été réellement vérifié

### Tests unitaires et d'intégration backend

- Calibration S7 : 13 points physiques, interpolation non linéaire, deux
  courbes d'hystérésis, jeu minimal 3 mm, refus hors plage.
- 30 poses uniques, 6 poses d'autotest, ordre persistant, aucun doublon avant
  épuisement, historique borné.
- Cinématique OA5-S7B : 30 poses × 3 amplitudes × aller/retour valides ; les
  6 poses d'autotest aux 3 amplitudes validées contre le firmware C++ compilé
  (108/108 cas identiques) ; refus des poses hors enveloppe.
- Transformations 3D : 78 groupes rendus (T01, T02, P11, chariot, palonniers,
  bielles), matrices finies ; extrémités des bielles et palonniers S7 restent
  attachées ; aucun contact S7 ; translation chariot conforme à la table.
- Contrôleur complet en mode synthétique : Armer → READY, Simuler → OUT,
  Valider → NEAR, second cycle sans réarmement, comptes et trajectoires.
- Gardes : heartbeat, caméras, modèle, verrou d'action, STOP verrouillé.
- Mesures instables : deux mesures concordantes exigées ; une image vide ne
  produit pas de mesure.
- API Flask : status, telemetry, images, actions, génération, refus de
  confirmation, arrêt accessible.
- WebSocket : télémétrie, lecture seule, reconnexion, canal heartbeat.
- Pont ROS 2 : conversions mm/deg → m/rad, ticks → µs, JSON strict sans NaN.
- Propriétaire unique : verrou `hardware` testé contre l'ancien serveur ;
  ancien nœud caméra refusé sans `ORTHO_LEGACY_HARDWARE=1`.
- Protocole OA5 simulé : `limit`, `arm`, trames `ACK`/`POS`/`DONE`, erreurs
  `ERR`, refus d'enveloppe avant écriture série, STOP sans heartbeat.
- Vision sur images de démonstration : SEG + OpenCV valide les deux vues ;
  confiance et mesures px/deg réelles (top : 6,0 px, 0,22° ; side : 21,0 px,
  2,49°) ; une inférence par vue dans ce cas.
- GLB : présence des groupes T01/T02/P11/chariot/palonniers/bielles dans le
  modèle optimisé original.

### Tests navigateur (Playwright, Chromium headless)

Le test `npm run test:e2e:synthetic` : refuse un serveur réel, ouvre l'interface
originale, attend la télémétrie, ouvre **Banc P09**, coche la confirmation,
clique **Armer**, **Simuler une fracture**, **Valider le retour IK**, vérifie le
retour, puis exécute un second cycle sans réarmer.

Résultat : **E2E SYNTHÉTIQUE OK**, source `ros2`, deux cycles, 78 matrices
appliquées par le ThreeViewport, T01 à −0,0060 m à 180° puis +0,0100 m à 120°,
deux images caméra, section retour et mesures présentes. Aucun bouton
« Scénario suivant » ni libellé « Démo » dans la campagne. La capture est dans
le dépôt twin : `docs/screenshots/live-campaign-synthetic.png`.

Le serveur en mode synthétique (sans inférence, sans caméra) est explicitement
affiché dans l'interface, les topics et les journaux.

### Mesures de performance (machine de test)

- `orthoalign_live.performance --mode offline` : deux images 960×540, CPU ONNX.
  Analyse complète 598,1 ms / 568,9 ms ; appels d'inférence 568,0 ms / 554,2 ms ;
  OpenCV/Python hors appels 30,1 ms / 14,7 ms. Ce ne sont pas des temps Jetson
  GPU.
- `--mode live` (mode synthétique) : SSE 9,99 Hz, période médiane 100,1 ms,
  maximum 104,9 ms, RTT `/api/status` 6,9 ms, âge médian 3,0 ms, p95 5,3 ms,
  RSS du serveur 117,4 Mo. Ces chiffres ne mesurent ni le GPU, ni les caméras,
  ni la latence réseau DGX.
- Pont ROS 2 : 51 états / 5 s (~10,2 Hz) et 10 images / 5 s par topic images.
- Outils disponibles : `python3 -m orthoalign_live.check_gpu` (moteur réel,
  préchargement, temps), `python3 -m orthoalign_live.performance` (analyse
  hors ligne et direct), logs `logs/live/`, `api/status` (FPS caméra mesurés,
  temps d'inférence, RSS).

## Couverture des 20 tests demandés

| # | Test demandé | Statut | Preuve / limite |
|---|---|---|---|
| 1 | Syntaxe Python | Réussi | `compileall`, 45 tests |
| 2 | Imports | Réussi | tests, preflight, démarrage |
| 3 | Build TypeScript | Réussi | `tsc -b` |
| 4 | Build React/Vite | Réussi | `npm run build` |
| 5 | Build ROS 2 | Réussi | colcon, 5 packages |
| 6 | 30 scénarios | Réussi | 30 uniques, ordre sans répétition |
| 7 | Trajectoires aller/retour | Réussi | tests poses et contrôleur |
| 8 | Limites cinématiques | Réussi | oracle C++ OA5, 108/108 |
| 9 | Protocole ESP32 simulé | Réussi | `OA5Link` + stubs firmware |
| 10 | Publications ROS 2 | Réussi (synthétique) | 51 états/5 s, images, types |
| 11 | mm/m et deg/rad | Réussi | `test_ros_bridge` |
| 12 | Transformations GLB | Réussi (logiciel) | noms, bielles, matrices, E2E |
| 13 | Commandes dashboard | Réussi (synthétique) | Flask + Playwright |
| 14 | Déconnexions | Réussi (logiciel) | heartbeat, garde, reconnexion |
| 15 | STOP | Réussi | API, contrôleur, scripts |
| 16 | Reconnexion WebSocket | Réussi | test dédié |
| 17 | Absence de conflit processus | Réussi | verrous, refus legacy, arrêt groupe |
| 18 | Images absentes / instables | Réussi | image vide, séquence instable |
| 19 | Télémétrie dans ThreeViewport | Réussi (navigateur) | E2E, datasets, capture |
| 20 | Fonctionnement sans DGX | Partiel | interface testée en local avec mode synthétique ; pas de second PC réel testé |

## Tests non exécutés ou impossibles ici

- **Matériel réel** : caméras 2K MJPG, ESP32 CH340, firmware OA5-S7B flashé,
  NVS, S7 réel, autotest, hexapode, arrêt d'urgence câblé. Non exécutés : aucun
  matériel n'est présent dans l'environnement de test.
- **TensorRT/CUDA/Jetson** : aucun binding TensorRT, `trtexec` ni GPU exploitable.
  Le repli CPU explicite a été vérifié ; le chemin GPU est implémenté et
  testable sur la Jetson, mais **non mesuré ici**.
- **Caméras brutes 2K** : aucun flux matériel ; le mode synthétique et les
  images de démonstration ne remplacent pas l'essai caméra.
- **Latence réseau DGX→Jetson, rendu WebGL GPU, FPS réels, mémoire Jetson** :
  non mesurés ici.
- **Dépannage ROS inter-machines** : le pont a été testé en local ; le réseau
  DDS du laboratoire reste à valider.
- **Suite historique `orthoalign_p09/tests`** : non validée dans cet
  environnement (NumPy système 2.x incompatible avec SciPy 1.x pour la collecte).
  Le chemin live utilise sa propre suite de 45 tests et le pipeline de vision
  validé sur les images de démonstration. Ne pas considérer les anciens tests
  p09 comme exécutés.
- **Playwright** : le test E2E a été exécuté avec Chromium headless en rendu
  logiciel (SwiftShader) ; ce n'est pas une mesure GPU.

## Commandes de reproduction

```bash
# Backend
cd ~/orthoalign-ai
source /opt/ros/jazzy/setup.bash
python3 -m pytest -q tests
python3 -m compileall -q orthoalign_live src/orthoalign_core/orthoalign_core
colcon build --symlink-install --packages-select orthoalign_interfaces orthoalign_core orthoalign_cpp

# Digital Twin
cd ../traumatologie-digitaltwin/traumatologie-digital-twin-main
npm ci
npm run build
python3 -m pytest -q tests

# Banc synthétique + E2E (aucun matériel)
cd ~/orthoalign-ai && ./START_JETSON.sh --synthetic
cd ../traumatologie-digitaltwin/traumatologie-digital-twin-main
npx playwright install chromium
./START_DGX.sh
npm run test:e2e:synthetic
```

## Interprétation honnête

Les tests logiciels démontrent la logique d'état, les gardes, la chaîne
vision sur images de démonstration, la publication ROS 2, la télémétrie temps
réel, le rendu ThreeViewport et le cycle complet dans un navigateur. Ils ne
démontrent ni la précision physique du banc, ni la calibration réelle des
servos, ni les performances TensorRT de la Jetson. La table S7 fournie est
utilisée telle quelle ; le firmware de référence n'a pas été modifié.
