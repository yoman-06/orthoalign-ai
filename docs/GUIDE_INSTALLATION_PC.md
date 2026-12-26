# GUIDE D'INSTALLATION — PC DE VISUALISATION (sans DGX)

Le DGX est hors du parcours V2. Le **Digital Twin original** est servi sur ce PC
(Ubuntu/WSL2) et son rendu WebGL s'effectue dans le navigateur du PC ou dans une
session **Sunshine/Moonlight** déjà configurée sur ce poste. Le contrôleur
matériel reste sur la Jetson ; le PC n'ouvre ni caméra ni port série.

Le script historique s'appelle toujours `START_DGX.sh` ; il lance bien le PC.

## 1. Prérequis

- Windows + WSL2 Ubuntu 24.04, Node.js 22 (20 minimum), npm 10+.
- `C:\Program Files\Sunshine\sunshine.exe` installé et service
  `SunshineService` en cours d'exécution (vérifié sur ce poste).
- Un client Moonlight, ou une session graphique locale du PC.
- Accès réseau/SSH à la Jetson pour la démonstration réelle.
- Optionnel : ROS 2 Jazzy sur le PC pour les tests locaux.

```bash
node -v
npm -v
powershell.exe -NoProfile -Command "Get-Service SunshineService"
```

## 2. Digital Twin

```bash
cd ~/traumatologie-digitaltwin/traumatologie-digital-twin-main
# ou le dépôt déjà présent sur ce PC
git checkout integration/orthoalign-gpu-live
npm ci
```

Ne pas supprimer les GLB d'origine ni le dossier `hybrid/`. Le rendu reste
celui de l'application d'origine.

## 3. Liaison Jetson (demain)

Copier `.env.example` vers `.env.local` (ignoré) et choisir **un** mode :

```dotenv
ORTHO_TRANSPORT=direct
ORTHO_JETSON_HOST=192.168.1.42
ORTHO_JETSON_SSH=myi@192.168.1.42
ORTHO_JETSON_API_PORT=5000
ORTHO_JETSON_WS_PORT=8765
ORTHO_JETSON_ROSBRIDGE_PORT=9090
ORTHO_TWIN_PORT=5173
```

- `direct` essaie l'API et rosbridge en LAN, puis bascule sur SSH si
  `ORTHO_JETSON_SSH` est renseigné.
- `ssh` impose le tunnel local (5000, 8765, 9090), utile derrière un pare-feu.
- Le navigateur PC tente `/ortho/twin/state` via rosbridge, puis le WebSocket
  8765, puis SSE. Le serveur WSL ne rend jamais WebGL : le navigateur doit
  tourner sur le Windows hôte (Sunshine) ou sur un autre PC WebGL 2.

Côté Jetson, `START_JETSON.sh` doit tourner avec `ORTHO_API_HOST=127.0.0.1` en
mode SSH, ou `0.0.0.0` sur réseau de laboratoire de confiance.

## 4. Sunshine / Moonlight

Sunshine service est déjà en cours sur ce PC. La procédure habituelle reste :

1. ouvrir une session Windows sur ce PC (console ou session Sunshine) ;
2. lancer les deux terminaux WSL de la Jetson et le tunnel si nécessaire ;
3. lancer le Twin PC avec la commande ci-dessous, sans `--no-open` pour ouvrir
   le navigateur dans la session Windows ;
4. se connecter avec Moonlight, lancer le bureau, le navigateur affiche
   `http://127.0.0.1:5173/`.

L'application est construite et servie par WSL ; la 3D est calculée par le GPU
du navigateur Windows dans la session Sunshine. Ne pas sélectionner un écran
virtuel/WSL sans navigateur : le serveur seul ne déporte pas le rendu.

## 5. Lancer

```bash
cd ~/traumatologie-digitaltwin/traumatologie-digital-twin-main
./START_DGX.sh
```

`START_DGX.sh` vérifie Node/npm et la liaison, construit Vite, démarre
`vite preview`, puis ouvre le navigateur Windows via `cmd.exe` (sauf
`--no-open`). Il refuse un second lancement.

Pour le test local sans Jetson, lancer d'abord sur le PC :

```bash
cd ~/orthoalign-ai
source .venv/bin/activate     # si utilisé
./START_JETSON.sh --synthetic --no-ros
```

Puis, dans le Twin, sans rail ROS 2 :

```bash
ORTHO_TRANSPORT=direct ORTHO_JETSON_HOST=127.0.0.1 VITE_USE_ROSBRIDGE=0 \
  ./START_DGX.sh --no-open
```

Ne pas enregistrer `VITE_USE_ROSBRIDGE=0` dans un fichier persistant : c'est un
choix de test. Pour la démonstration réelle avec ROS 2, `START_DGX.sh` lance
avec la valeur par défaut 1 et rosbridge sur 9090.

## 6. Lancer les deux machines en une commande

Depuis le PC, une fois le Twin et le backend présents dans `~/OA` :

```bash
cd ~/OA/backend
export ORTHO_JETSON_SSH=myi@192.168.1.42   # ou dans .env.local du Twin
./RUN_BANC_PC.sh
```

Le script démarre la Jetson par SSH, attend l'API, puis lance `START_DGX.sh` en
transport SSH avec ROS 2. En mode réel, il demande `OUI` ; aucun armement n'est
automatique. `--synthetic` est le test PC/Jetson sans matériel. Ctrl-C arrête le
Twin, le tunnel et le backend si ce script l'a démarré ; `--keep-remote` le
laisse actif. Plusieurs saisies de mot de passe SSH peuvent être demandées si
aucune clé n'est configurée.

## 7. Passerelle facultative

`server.py` du dépôt Twin reste une passerelle HTTP en lecture seule vers le
contrôleur Jetson. Elle n'ouvre ni caméra ni série. Elle n'est pas requise pour
`START_DGX.sh` :

```bash
ORTHO_JETSON_API=http://192.168.1.42:5000 ORTHO_TWIN_PROXY_PORT=5000 python3 server.py
```

Ne pas lancer cette passerelle sur la Jetson si l'API y écoute déjà sur 5000.

## 8. Tests optionnels

Avec le contrôleur en mode **synthétique** et Playwright/Chromium installés :

```bash
npx playwright install chromium
npm run test:e2e:synthetic
```

Ce test refuse tout serveur qui ne déclare pas `synthetic=true` et clique sur
**Armer**, **Fracture**, **Valider**, **STOP**. Ne jamais le lancer sur le banc
physique. Le rendu Playwright est logiciel ici ; il ne mesure pas le GPU.

Voir aussi [GUIDE_LANCEMENT.md](GUIDE_LANCEMENT.md) et
[GUIDE_DEPANNAGE.md](GUIDE_DEPANNAGE.md).
