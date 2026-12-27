# GUIDE DE LANCEMENT — DEUX MACHINES

## Ordre recommandé

1. Allumer la Jetson, vérifier la zone et l'arrêt d'urgence.
2. Lancer le contrôleur sur la Jetson.
3. Attendre `API` et `WS` prêts.
4. Lancer le Digital Twin sur le PC (Sunshine/Moonlight), sans DGX.
5. Ouvrir l'interface, vérifier les caméras et le moteur, puis **Armer**.

Aucun mouvement n'est exécuté avant l'action **Armer** confirmée.

## Jetson

```bash
cd ~/orthoalign-ai
source /opt/ros/jazzy/setup.bash
source install/setup.bash
./START_JETSON.sh
```

Le script :

- refuse root/sudo et un second lancement simultané ;
- détecte les deux caméras USB, le port CH340, ROS 2 et les permissions ;
- vérifie TensorRT et prépare le moteur SEG (sauf `ORTHO_SKIP_GPU_PREPARE=1`) ;
- démarre le contrôleur unique, le pont ROS 2, le WebSocket et `rosbridge` ;
- affiche les adresses et journalise dans `logs/live/`.

Adresses par défaut : API `http://127.0.0.1:5000`, WS `ws://127.0.0.1:8765`,
rosbridge `ws://127.0.0.1:9090`. Si `ORTHO_API_HOST=0.0.0.0`, le script affiche
l'adresse LAN à mettre dans `VITE_P09_SERVER` côté PC.

### Modes utiles

```bash
./START_JETSON.sh --synthetic        # télémétrie de test, AUCUN matériel
./START_JETSON.sh --no-ros           # sans pont ROS 2/rosbridge
./START_JETSON.sh --open             # ouvre ORTHO_TWIN_URL si session graphique
ORTHO_API_HOST=0.0.0.0 ./START_JETSON.sh
ORTHO_SKIP_GPU_PREPARE=1 ./START_JETSON.sh
```

Le mode `--synthetic` ne doit jamais être présenté comme un essai du banc : il
est étiqueté `SYNTHETIC_TEST` dans l'API, le WebSocket, les topics et l'UI.

## PC de visualisation (Sunshine/Moonlight)

```bash
cd traumatologie-digitaltwin/traumatologie-digital-twin-main
./START_DGX.sh
```

Exemple de `.env.local` en mode direct (principal) :

```dotenv
ORTHO_TRANSPORT=direct
ORTHO_JETSON_HOST=192.168.1.42
ORTHO_JETSON_SSH=myi@192.168.1.42
```

En mode tunnel de secours :

```dotenv
ORTHO_TRANSPORT=ssh
ORTHO_JETSON_SSH=myi@192.168.1.42
```

Le script vérifie la liaison, construit l'application, démarre Vite preview et
ouvre le navigateur Windows via `cmd.exe` (sauf `--no-open`) ; sans `cmd.exe`,
il utilise `xdg-open` si disponible. Ne pas lancer de second `START_DGX.sh` :
un verrou et un contrôle de PID l'empêchent.

Avec Sunshine/Moonlight : Sunshine tourne déjà sur ce PC Windows
(`SunshineService`), se connecter en Moonlight, ouvrir le navigateur dans la
session Windows sur `http://127.0.0.1:5173/`. Le serveur WSL ne rend pas WebGL ;
la 3D est calculée par le navigateur du PC. Voir
[GUIDE_INSTALLATION_PC.md](GUIDE_INSTALLATION_PC.md).

## PC : une seule commande pour les deux machines

Depuis le PC, avec SSH vers la Jetson et le Twin dans `~/OA/twin` :

```bash
cd ~/OA/backend
export ORTHO_JETSON_SSH=myi@192.168.1.42   # ou .env.local du Twin
./RUN_BANC_PC.sh
```

Le script SSH démarre `START_JETSON.sh --no-open` (contrôleur + pont ROS 2 +
rosbridge), attend `REMOTE_READY`, puis lance le Twin sur le PC en mode
`ORTHO_TRANSPORT=ssh` avec `VITE_USE_ROSBRIDGE=1`. Le navigateur Windows
s'ouvre dans la session Sunshine/Moonlight. Il ne coche jamais la confirmation
ni n'envoie `arm`, `fracture` ou `return`.

Options : `--synthetic` (backend sans matériel), `--dry-run`, `--no-open`,
`--keep-remote`, `--yes` (mode réel non interactif). Un backend déjà présent est
réutilisé et laissé actif. Ctrl-C arrête le Twin et son tunnel ; si le script a
démarré le backend, il le stoppe par `STOP_SYSTEM.sh` (sauf `--keep-remote`).

## Vérifications rapides

```bash
# Sur la Jetson
curl -fsS http://127.0.0.1:5000/api/health
curl -fsS http://127.0.0.1:5000/api/status | python3 -m json.tool | head
./CHECK_SYSTEM.sh --fast

# ROS 2 (Jetson ou PC avec le même ROS_DOMAIN_ID)
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic list | grep '^/ortho'
ros2 topic echo --once /ortho/system/state std_msgs/msg/String
```

L'interface affiche l'état de liaison (ROS 2, WebSocket ou SSE) et l'état de la
télémétrie. Une déconnexion fige la dernière maquette connue et affiche
clairement **DÉCONNEXION · DERNIÈRE POSE FIGÉE**. Le canal de heartbeat est
indépendant du rendu : si l'onglet se ferme, le contrôleur déclenche STOP.

## Arrêt

```bash
# Sur la Jetson
./STOP_SYSTEM.sh
# ou Ctrl-C dans le terminal de START_JETSON.sh
```

`STOP_SYSTEM.sh` envoie le STOP logiciel au contrôleur, puis arrête le contrôleur,
le pont ROS 2 et rosbridge avec leurs enfants. Il ne coupe pas l'alimentation.

Le bouton **STOP** de l'interface reste toujours actif. Il verrouille le
contrôleur : après un STOP, inspecter le banc, soutenir la mécanique, couper
l'alimentation des servos si nécessaire, puis redémarrer le service pour un
nouveau cycle. Un STOP logiciel ne garantit pas la suppression du couple.

Fermer le Digital Twin (onglet ou Ctrl-C du serveur) retire le heartbeat ; le
contrôleur se met en STOP par sécurité.

## Sans DGX

- Le Twin PC est le seul poste de visualisation ; le serveur WSL ne déporte pas
  le rendu WebGL, et la Jetson n'est pas utilisée pour le rendu 3D.
- Le mode `./START_JETSON.sh --synthetic` et le test E2E permettent de valider
  l'interface et la télémétrie sans maquette, sans DGX.
- Un tunnel SSH reste utilisable si le réseau du banc n'est pas accessible en
  direct. Ne pas enregistrer `VITE_USE_ROSBRIDGE=0` pour un test PC comme
  configuration persistante.
