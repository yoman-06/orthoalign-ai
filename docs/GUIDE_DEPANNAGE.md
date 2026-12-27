# GUIDE DE DÉPANNAGE

Toujours commencer par `./CHECK_SYSTEM.sh --fast` sur la Jetson. Il n'ouvre pas
le port série et ne commande aucun mouvement. Ne jamais lancer plusieurs
contrôleurs ou anciens scripts matériels pour « tester ».

## Le panneau Banc P09 n'affiche pas la campagne

Le panneau campagne n'apparaît que si le serveur répond `server:
orthoalign_live`. Vérifier :

```bash
curl -fsS http://127.0.0.1:5000/api/status | grep -o '"server"[^,]*'
```

Si le serveur n'est pas joignable, l'interface affiche l'ancien panneau
P09_REAL hors ligne. Vérifier `VITE_P09_SERVER`, le tunnel SSH et l'onglet
**Banc P09**. Si un ancien serveur hybride répond, il ne faut pas l'utiliser
avec le nouveau cycle OA6-P09.

## Le bouton Armer est grisé

Vérifier les pilules et le message du panneau :

- **SEG** rouge : modèle en cours de chargement ou indisponible
  (`logs/live/gpu-check.log`, `logs/live/server.log`).
- **Caméras** rouge : les deux caméras ne sont pas prêtes ou ne sont pas en
  2560×1440 MJPG 15 fps.
- **Liaison** hors ligne : télémétrie et/ou heartbeat absents.
- Case de confirmation non cochée.
- Phase `STOP` : le contrôleur est verrouillé, redémarrer le service après
  inspection.
- `API` non joignable ou génération périmée : actualiser la page et vérifier
  l'heure/les journaux.

## Aucune caméra / une seule caméra

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-path/
fuser -v /dev/video* 2>&1
```

Deux indices `/dev/video` d'une même caméra ne sont pas deux caméras : le
contrôleur les regroupe par chemin USB. Si plus de deux caméras USB sont
présentes, fixer `ORTHO_TOP` et `ORTHO_SIDE` (chemins by-path) dans `.env`.
Vérifier les droits (groupe `video`, session reconnectée) et qu'aucun ancien
serveur/nœud ne tient les caméras.

Un mode non confirmé (pas de 2560×1440) empêche l'armement et est signalé.
Ne pas forcer `ORTHO_REQUIRE_2K=0` pour une démonstration réelle sans avoir
mesuré l'impact sur la vision.

## ESP32 non détecté ou ambigu

```bash
ls -l /dev/serial/by-id/
python3 -m serial.tools.list_ports -v
```

Le port CH340 doit être unique et accessible en lecture/écriture. Définir
`ORTHO_ESP` si nécessaire. Vérifier les groupes (`dialout`). Si le port est pris
par un moniteur série, un ancien `esp32_bridge_node`, `servo_jog.py` ou un
autre contrôleur, le fermer. Le seul propriétaire autorisé est le contrôleur
live.

Si l'armement renvoie `OA6 ACTIVE`, `OA6 FAULT` ou un défaut NVS : ne pas
effacer la NVS. Vérifier que la carte est bien OA6-P09 et déjà calibrée. Un
défaut après STOP peut nécessiter un cycle d'alimentation encadré.

## TensorRT / GPU

```bash
python3 -c 'import tensorrt as t; print(t.__version__)'
command -v trtexec
tail -40 engines/gpu-build.log logs/live/gpu-check.log
```

- `tensorrt` Python absent : le contrôleur le dit explicitement et utilise
  OpenCV DNN CUDA puis CPU. `gpu_active` reste `false`.
- `trtexec` absent : installation JetPack incomplète.
- Échec de construction : voir `engines/gpu-build.log` ; le moteur est local et
  ne doit pas être copié d'une autre machine.
- Après changement de JetPack/version TensorRT, renommer/supprimer `engines/`
  application fermée, puis relancer `python3 -m orthoalign_live.check_gpu`.
- OpenCV CUDA : compiler `tools/build_cuda_resize.sh` (SM 8.7). En l'absence de
  CUDA, le redimensionnement reste CPU.

Ne jamais conclure « GPU actif » sans lire `vision.gpu_active` et
`vision.device` dans `/api/status` ou l'interface.

## Le contrôleur s'arrête : « heartbeat / opérateur déconnecté »

Le contrôleur exige un heartbeat du Digital Twin (poll HTTP et canal WebSocket
`/heartbeat`). Vérifier :

```bash
curl -fsS http://127.0.0.1:5000/api/health
ss -ltn | grep 8765
```

Le port 8765 doit être accessible depuis le navigateur (direct ou tunnel SSH).
Ne pas fermer l'onglet pendant un mouvement. Un redémarrage du contrôleur est
nécessaire après un STOP verrouillé. Un blocage du thread principal du rendu ne
doit pas couper le heartbeat grâce au canal dédié ; si le port 8765 n'est pas
joignable, la télémétrie de secours et le heartbeat dépendent du poll HTTP.

## Télémétrie absente dans le Digital Twin

- Vérifier le badge et `data-source` dans le DOM (ROS 2/WebSocket/SSE).
- Vérifier les paires de ports : API 5000, WS 8765, rosbridge 9090.
- En mode SSH, les trois ports doivent être mappés
  (`ssh -N -L 5000:... -L 8765:... -L 9090:...`).
- `rosbridge_server` non installé : l'interface bascule sur le WebSocket direct
  puis SSE ; ce n'est pas une erreur bloquante.
- Le WebSocket `/heartbeat` est distinct de `/ws` ; ne pas bloquer 8765 par
  pare-feu.
- Les horloges des machines peuvent différer ; la péremption est calculée avec
  l'heure de réception locale. Un décalage d'horloge extrême fausse l'âge affiché
  dans la télémétrie, pas la synchronisation 3D.

## ROS 2 : topics absents

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic list | grep '^/ortho'
tail -40 logs/live/ros_bridge.log
```

- `rclpy` absent : pont non lancé, l'interface reste utilisable par WebSocket.
- Erreur d'écriture dans `~/.ros/log` : `START_JETSON.sh` redirige maintenant
  `ROS_LOG_DIR` vers `logs/ros`. Vérifier que ce dossier est accessible.
- `orthoalign_interfaces`/`orthoalign_s7_interfaces` non compilés : les topics
  `String` fonctionnent ; `Pose6D` et `Esp32State` sont absents. Recompiler les
  deux workspaces et relancer.
- Les messages FastRTPS `Failed to create Shared Memory Manager` ou
  `SHM Transport is not supported` peuvent apparaître dans un conteneur/WSL où
  `/dev/shm` est restreint ; les topics TCP/UDP fonctionnent. Si nécessaire,
  changer de RMW ou de domaine après concertation, sans lancer deux fois le
  même nœud.

## Le retour IK est refusé

- La pose plateau courante doit correspondre à la pose de fracture.
- Rail doit être à 180°.
- La trajectoire de retour doit avoir été validée (pas de `-q`).
- Le STOP actif interdit toute action.
- Lire `trajectory.errors` dans `/api/status` ; une erreur d'enveloppe, de PWM
  ou d'IK est une garde de sécurité, pas un bug à contourner.

## S7 ne bouge pas / vérification de recul

- La carte doit être OA6-P09 avec CH6 pour S7, pas un firmware P09_REAL.
- Le rail doit être alimenté ; vérifier la tension sous charge et le signal PWM.
- Ne pas augmenter la tension pour « faire bouger » le servo.
- Les commandes S7 sont limitées à 120–180° et le firmware exige le retrait de
  la plateforme pour approcher. Si la référence visuelle échoue, le cycle
  s'arrête en `BASE`/`CHECK`/`MASK` et ne refait pas un mouvement.
- Un STOP ou un défaut laisse le rail dans son dernier état : inspecter avant de
  réarmer.

## L'interface ne se construit pas / npm

```bash
node -v
npm -v
rm -f node_modules/.package-lock.json   # uniquement si npm ci a été interrompu
npm ci --cache /tmp/orthoalign-npm-cache
npm run build
```

Vérifier le lockfile et ne jamais committer `node_modules/`, `dist/` ni les
caches Playwright. Si le registre par défaut est indisponible, configurer un
registre accessible, pas un secret dans le dépôt.

## Le navigateur ne rend pas la 3D / WebGL sur le PC

Le serveur WSL n'effectue pas le rendu WebGL. Ouvrir le navigateur dans la
session Windows du PC (locale ou Sunshine/Moonlight) et vérifier l'accélération
GPU du navigateur (`chrome://gpu`). SunshineService doit être en cours
d'exécution. Le test navigateur Playwright s'exécute en mode logiciel et ne
mesure donc pas les performances GPU réelles.

## Console : erreurs `ERR_CONNECTION_REFUSED` vers 8000

Le gateway de workflows historique (`src/hooks/useSimulationPlan.ts`) interroge
le port 8000 s'il n'est pas lancé. Ces erreurs de console n'empêchent pas la
campagne live. Pour les faire disparaître, lancer le gateway avec les webhooks
configurés (`ORTHO_WEBHOOK_WF*`) ou ne pas ouvrir les workflows legacy. Ne pas
confondre ce gateway avec le contrôleur matériel.

## Arrêt d'urgence et perte de connexion

- Le bouton **STOP** verrouille le contrôleur ; il ne coupe pas la puissance.
- Le watchdog du firmware (800 ms de trame) et le guard logiciel complètent,
  mais ne remplacent pas l'arrêt d'urgence câblé.
- Ne jamais tester le STOP en laissant la maquette sans surveillance.
- Après tout incident : arrêt matériel, soutien mécanique, inspection, puis
  redémarrage. Ne pas effacer la NVS ni reflasher par réflexe.

## Client ancien, pct ou amplitude

Une page ou un client OA5 qui envoie encore `pct` reçoit
`Client obsolète, recharger le Twin OA6`. Le sélecteur d'amplitude a été
supprimé ; l'API refuse `pct`. Reconstruire/rafraîchir le Twin depuis le commit
OA6 (cache navigateur vidé si nécessaire), sans réintroduire de valeur par
défaut. Les boutons normaux sont Armer, Fracture, Valider et STOP ; les actions
contextuelles de reprise ne doivent pas être transformées en sélection de
scénario.

## Autotests, COMBO et plan

Le plan OA6 doit contenir exactement **30 poses et 12 autotests**, avec
l'empreinte canonique `00169df9…`. `CHECK_SYSTEM.sh --fast` signale un plan
différent. Un firmware OA5-S7B refuse ou ignore `combo` ; ne pas l'utiliser avec
le backend OA6. Le firmware OA6-P09 émet des `POS` pendant le COMBO et un `DONE`
final ; le Twin doit les recevoir pendant BUSY. Un échec de construction Arduino
se traite avant tout téléversement, jamais par un profil de carte inventé.

## PC, Sunshine et Moonlight

Le Twin est servi par WSL sur `http://127.0.0.1:5173/`. Le navigateur doit être
un navigateur Windows de la session Sunshine, ou un autre PC WebGL 2. Vérifier
le service Sunshine :

```bash
powershell.exe -NoProfile -Command "Get-Service SunshineService"
```

Si l'URL locale répond dans WSL mais pas dans Windows, vérifier la
redirection localhost WSL2 et le pare-feu. Si Moonlight ne voit pas le bureau,
vérifier la session Sunshine, pas le serveur Vite. Le serveur WSL ne rend jamais
la 3D. Ne pas enregistrer `VITE_USE_ROSBRIDGE=0` pour un test PC : laisser la
valeur par défaut 1 pour la voie ROS 2.
