# Profils d’alignement OA6

Le Twin Windows et le backend Jetson utilisent la branche `integration/range6-profiles`. Le profil bleu utilise les réglages de `config/fracture_presets.json`. Le profil vert utilise la boucle visuelle Range6 du dossier `range6/`. La vue caméra et la vue 3D partagent le profil actif.

## Commandes et retour d’état

Le Twin initial appelait `/api/action/return` pour valider le plan OA6. Le contrôleur de l’archive attend `correct` après la phase OUT. Son serveur autonome vérifie l’origine, le port local dynamique et le jeton de sa propre page. Le tunnel Windows transfère déjà le port 5000 du contrôleur OA6. Le nouveau panneau `src/components/RangeCampaign.tsx` passe par ce tunnel et utilise la même paire de caméras que le profil bleu.

- Le bouton de profil appelle `POST /api/profile/range6` ou `/api/profile/preset`. La couleur reflète `alignment_profile` reçu de `/p09/status`. Sélectionner le profil avant de démarrer la session.
- `orthoalign_live/server.py` limite ces routes et `POST /api/range6/event` au tunnel local et aux origines Windows sur le port 5173. L’onglet propriétaire transmet `X-Session`. Le signal `beat` toutes les 250 ms fournit la phase et la génération. Une commande utilise la génération affichée et sa propre confirmation. Une génération périmée, un deuxième opérateur et un double clic sont refusés.
- `orthoalign_live/range6.py` démarre l’acquisition et le modèle sur « Démarrer la session ». « Analyser les vues » permet de vérifier les masques. Le premier chargement TensorRT peut prendre plusieurs minutes. Les mesures utilisent les images 960 × 540.
- `range6/app/demo.py` traite les actions. Le passage par BUSY est asynchrone. Un HTTP 200 seul ne confirme aucun mouvement. L’interface affiche l’erreur JSON ou l’état renvoyé.

| Action supervisée | Commande | Départ | Suite |
|---|---|---|---|
| Armer | arm | OFF | READY après identification, autotests et retrait S7 |
| Fracture | simulate | READY, FIN ou PARTIAL | OUT |
| Start · Aligner | correct | OUT ou RECOVER | FIN, PARTIAL, HALT ou RETRAIT selon le contrôle |
| Home | home | OUT, RECOVER, RETRAIT, HALT, FIN ou PARTIAL | READY après retour |
| STOP | /api/action/stop | Toutes phases | Avant armement et au repos, fin de session. Pendant la commande ou après armement, arrêt verrouillé |

L’opérateur vérifie chaque mouvement, notamment le retrait physique de S7 avant Fracture. Le chemin série vérifie `OA6 READY` puis `RANGE6 120` avant armement. Un FAULT interdit l’armement. Après un arrêt verrouillé, inspecter le banc avant de relancer le service. Le STOP logiciel peut laisser du couple. Utiliser l’arrêt matériel en cas de danger.

Le Twin reçoit les consignes par la télémétrie existante. Les workflows reçoivent la référence nominale HOME en WF2, la décision à Start et, en FIN, la consigne obtenue et les écarts en pixels. La position physique reste inconnue sans encodeurs. FIN demande deux contrôles des six paires de points à 2 px près. Les résultats locaux sont dans `range6/logs/<horodatage>/`.

## Installation et retour arrière

Vérifier les deux dépôts avec `git status -sb`. Les commandes de récupération depuis GitHub s’appliquent après publication de la branche. Pour une livraison par bundle, remplacer `git fetch origin` par `git fetch /chemin/vers/le.bundle refs/heads/integration/range6-profiles:refs/heads/integration/range6-profiles` puis exécuter `git switch integration/range6-profiles` depuis la branche de départ.

### WSL, contrôles hors banc

```bash
cd ~/ORTHOALIGN-AI
.venv/bin/python -m pytest -q tests
cd range6
sha256sum -c modele.sha256
g++ -std=c++17 -Itests/stubs tests/range.cpp -o /tmp/oa-range-check
/tmp/oa-range-check
```

### Jetson, service arrêté

```bash
cd ~/Desktop/orthoalign-ai
git fetch origin
git switch integration/range6-profiles
git rev-parse --short HEAD
g++ --version
bash START_JETSON.sh
```

Le compilateur C++17 construit la bibliothèque IK sur la Jetson au premier passage en Range6. Les sources du firmware sont conservées dans `range6/firmware/OA6_P09/`. Le déploiement logiciel n’effectue aucun flash. Conserver une seule instance du backend. Le port 8000 sert aux callbacks ngrok, les commandes restent sur le tunnel privé.

### Windows PowerShell, dans le dossier de l’application

```powershell
Set-Location "$env:USERPROFILE\Desktop\traumatologie-digital-twin-main\traumatologie-digital-twin-main"
git fetch origin
git switch integration/range6-profiles
git rev-parse --short HEAD
& '.\run dtwin.ps1'
```

Le lanceur Windows local demande l’adresse de la Jetson et utilise le compte mays. Ouvrir http://127.0.0.1:5173/. Pour revenir aux versions précédentes, arrêter les deux lanceurs, puis utiliser `git switch integration/orthoalign-gpu-live` sur la Jetson (base 184ea5e) et `git switch feature/oa6-three-presets` sur le PC (base b43e1db).

Les essais logiciels couvrent le routage et les transitions avec des doubles. Restent à vérifier sur le banc avec l’opérateur les échanges série, TOP et SIDE, le moteur Jetson, le tunnel, les retours de workflows, le reflet ROS 2 et les écarts physiques.
