# GUIDE D'INSTALLATION — DGX SPARK / POSTE DE VISUALISATION

Le Digital Twin original reste une application React/Three.js de ce dépôt. Le
serveur qui l'héberge n'effectue pas le rendu WebGL : le navigateur doit tourner
dans une session graphique accélérée du DGX, ou sur un PC muni d'un GPU WebGL 2.
Un simple `npm run preview` sur le DGX sans navigateur local ne déporte rien.

## 1. Prérequis

- Node.js 22 (20 minimum), npm 10+.
- Git, navigateur Chromium/Firefox récent avec WebGL 2.
- Clé SSH vers la Jetson pour la solution de secours.
- Optionnel : `rosbridge` déjà lancé par la Jetson (port 9090).

```bash
node -v
npm -v
```

## 2. Récupérer le Digital Twin

```bash
git clone https://github.com/yoman-06/traumatologie-digitaltwin.git
cd traumatologie-digitaltwin
git fetch origin
git checkout integration/orthoalign-gpu-live
```

Le dépôt place l'application dans `traumatologie-digital-twin-main/` (structure
d'origine conservée) :

```bash
cd traumatologie-digital-twin-main
npm ci
```

Ne pas supprimer `public/models/ORTHOALIGN_AI_ROOM.glb` ni
`public/models/ORTHOALIGN_AI_P6_Hexapode_Fixe_XZ_optimized.glb`. Le rendu et la
salle d'origine restent inchangés.

## 3. Choisir la liaison

Copier `.env.example` en `.env.local` (ignoré par Git) et renseigner **un** des
modes :

### Mode principal — réseau / ROS 2 + WebSocket

```dotenv
ORTHO_TRANSPORT=direct
ORTHO_JETSON_HOST=192.168.1.42
ORTHO_JETSON_API_PORT=5000
ORTHO_JETSON_WS_PORT=8765
ORTHO_JETSON_ROSBRIDGE_PORT=9090
ORTHO_JETSON_SSH=myi@192.168.1.42
```

Le script tente d'abord `http://192.168.1.42:5000` ; si l'API ne répond pas et
que `ORTHO_JETSON_SSH` est renseigné, il bascule sur un tunnel SSH. Pour que la
voie ROS 2 soit disponible, `START_JETSON.sh` lance `rosbridge` et le pont ROS 2.
Le navigateur essaie `/ortho/twin/state` via rosbridge, puis le WebSocket direct
8765, puis SSE.

Côté Jetson, mettre `ORTHO_API_HOST=0.0.0.0` et `ORTHO_WS_HOST=0.0.0.0` dans
`.env` pour une connexion LAN directe. Vérifier le pare-feu et n'ouvrir que le
réseau du laboratoire.

### Mode secours — tunnel SSH

```dotenv
ORTHO_TRANSPORT=ssh
ORTHO_JETSON_SSH=myi@192.168.1.42
ORTHO_JETSON_API_PORT=5000
ORTHO_JETSON_WS_PORT=8765
ORTHO_JETSON_ROSBRIDGE_PORT=9090
```

`START_DGX.sh` mappe 5000, 8765 et 9090 sur `127.0.0.1` via
`ssh -N -L ...`. Aucun port du contrôleur n'est exposé sur le réseau. Les
mêmes commandes fonctionnent depuis un PC de visualisation.

### Tunnel manuel

```bash
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \
  -L 127.0.0.1:5000:127.0.0.1:5000 \
  -L 127.0.0.1:8765:127.0.0.1:8765 \
  -L 127.0.0.1:9090:127.0.0.1:9090 utilisateur@jetson
```

Puis, dans un autre terminal :

```bash
cd traumatologie-digital-twin-main
ORTHO_TRANSPORT=auto ./START_DGX.sh
```

## 4. ROS 2 / DDS (optionnel côté DGX)

La télémétrie temps réel de l'interface passe par rosbridge. Pour lire ou
superviser les topics directement avec ROS 2 sur le DGX, installer ROS 2 Jazzy
et partager le même domaine et le même network :

```bash
export ROS_DOMAIN_ID=42                    # identique sur Jetson et DGX
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep '/ortho/'
ros2 topic echo --once /ortho/system/state std_msgs/msg/String
```

La configuration DDS inter-machines (multicast autorisé, même sous-réseau) reste
à valider sur le réseau de la salle. Le mode direct HTTP/WebSocket est prévu
comme repli. Le mode tunnel SSH est le repli le plus simple.

## 5. Lancer

```bash
./START_DGX.sh
```

Le script :

1. vérifie Node/npm et les dépendances ;
2. vérifie la liaison (API, repli tunnel éventuel) ;
3. construit `dist/` et lance Vite preview (`npm run preview`) ou le serveur dev ;
4. utilise `http://127.0.0.1:5173/` par défaut ;
5. ouvre le navigateur local si une session graphique est détectée.

Depuis un PC, ouvrir `http://IP_DGX:5173/` : le navigateur du PC effectue le
rendu WebGL. Pour utiliser le GPU du DGX, ouvrir le navigateur **dans la session
graphique du DGX** (bureau local, session distante accélérée, etc.), pas
seulement le serveur.

Le serveur Python `server.py` du dépôt twin n'ouvre plus de caméra ni de port
série : c'est une passerelle HTTP facultative vers le contrôleur Jetson.
Exemple :

```bash
ORTHO_JETSON_API=http://192.168.1.42:5000 ORTHO_TWIN_PROXY_PORT=5000 python3 server.py
```

Ne pas l'utiliser sur la Jetson si le contrôleur écoute déjà sur 5000.

## 6. Tests optionnels (synthetic uniquement)

Avec le contrôleur en mode `--synthetic`, Playwright/Chromium installés et
l'interface lancée :

```bash
npx playwright install chromium
npm run test:e2e:synthetic
```

Le test refuse de cliquer si `/api/health` n'annonce pas `synthetic=true`. Ne
jamais le lancer contre le banc physique : il clique sur Armer, Simuler une
fracture et Valider le retour IK.

## 7. Installer Playwright pour les tests uniquement

```bash
npm i -D playwright
npx playwright install chromium
```

Le paquet est déjà dans les devDependencies ; l'installation du navigateur est
séparée et n'est pas nécessaire au fonctionnement de l'interface.
