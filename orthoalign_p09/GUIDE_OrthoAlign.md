> **Mise à jour CH6 • 14/12/2026** — Voir README_S7.md en priorité pour les commandes USB, la calibration du chariot X et le blocage de Z. Le guide ci-dessous décrit la version de départ.

# OrthoAlign AI — du bouton Start à la commande de P11

Guide de prise en main et d’intégration • 13 décembre 2026 • Banc expérimental sur fragments FDM uniquement

**Commence par la démo, sans brancher les moteurs.** Tu peux déjà suivre une paire d’images, examiner les hypothèses de pose, lancer le recalage M3T et comprendre pourquoi une commande est refusée. L’application exécute **une mesure par appui**. Elle ne transmet rien à l’ESP32. Le pilotage automatique en boucle fermée reste à construire et à valider.

**B darija** — Mlli katdghat 3la Start, kanakhdo jouj tsawer dyal nafs l-wa9t w l-banc wa9ef. YOLO kaywerik fin kayban kol fragment. M3 kayjarrab kifach y9der ykon dayr f 3D. M3T kay7assen dik l-position b jouj tsawer. M4 kay7seb fin khas P11 twsel. Ila b9a chakk, kaykhrrej HOLD. Daba hadchi kaytsajjel f les fichiers, l-moteurs ma kayt7erkoch.

## 1. Premier essai sur PC Linux

Décompresse le ZIP. Ouvre un terminal dans le dossier **OrthoAlign** qui contient `start.py`. Toutes les commandes et tous les chemins ci-dessous partent de ce dossier. Pour commencer, utilise Linux avec une session graphique OpenGL et Python 3.10 à 3.12. Sur Windows, le plus simple est de faire tourner la partie vision sur un PC Linux ou la Jetson. Les sketches Arduino restent utilisables depuis ton PC de développement.

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config python3-venv python3-tk libeigen3-dev libopencv-dev libglfw3-dev libglew-dev libgl1-mesa-dev v4l-utils
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
make native -j2
./build/replay --check-gl
python start.py --example mismatch
python start.py --example demo
python interface.py
```

Sur un PC avec 4 Go de RAM, remplace `-j2` par `-j1`. À chaque nouveau terminal, réactive l’environnement. Le premier recalage construit ses modèles dans `build/cache/`. Mesure séparément ce premier lancement et les suivants. Si le contexte OpenGL échoue, vérifie la session graphique et les pilotes. Pour un environnement sans écran, la variante CMake avec GLFW 3.4 et OSMesa est décrite en fin de guide.

| Choix dans l’interface | Ce qu’il faut | Résultat attendu |
|---|---|---|
| Démo • classes incompatibles | Installation Python | Refus `TYPE_INVALID` avant M3T |
| Démo • masques Blender | Compilation native et OpenGL | M3 puis M3T en diagnostic, décision `HOLD` sur le pilote testé |
| Démo • modèle YOLO installé | Un modèle et son moteur d’inférence | Même paire, avec les masques prédits |
| Deux C920 • mesure unique | Deux caméras réglées, calibration réelle, modèle, montages et références | Un cycle de mesure, ou le premier motif de blocage |

**Si tu veux comprendre sans installer quoi que ce soit**, ouvre les fichiers de `reports/demo/` dans l’ordre de la section 3. Compare avec `reports/mismatch/command.json`. Les rapports sont des exemples enregistrés. Les nouveaux essais apparaissent dans `runs/`.

## 2. Ce que contiennent les quatre livraisons réunies

| Module demandé à Claude | Mission | Emplacements utiles |
|---|---|---|
| M1 | Nettoyer l’ancien jeu à quatre classes, contrôler les repères et reprojeter la CAO | `tools/migrate_syn.py`, `tools/verify_syn.py`, `geometry/`, `assets/` |
| M2 | Verrouiller les deux C920, les calibrer et exprimer leurs rayons dans P09 | `calibration/`, `plan/`, `config/frames.yaml` |
| M3 | Retrouver une pose initiale même avec un grand écart | `tools/run_yolo.py`, `coarse/search.py`, `tools/make_wide.py`, `tools/benchmark_m3.py` |
| M4 | Affiner les poses, contrôler leur fiabilité, calculer la cible et étudier la répartition chariot/P11 | `control/`, `m3t/`, `vendor/m3t-kit/`, `tools/benchmark_m4.py` |

Les exemplaires communs de M1 et M2 ont été regroupés. Les notes historiques se trouvent dans `docs/sources/`. Pour la version intégrée, suis ce guide. Les schémas dans `schemas/` distinguent les paires simulées des paires calibrées réelles. Le lancement, l’interface, le raccordement au moteur C++ et les tests d’intégration complètent les modules d’origine. La version reçue de M4 laissait le raffinement natif à implémenter.

- `assets/bones/` contient les six modèles T01/T02. `assets/occluders/` contient les quatre mors. Respecte les origines et échelles de `assets/mesh_frames.yaml`. Ne recentre pas les OBJ à l’export.
- `data/demo/` contient deux paires pilotes, leurs masques et leurs références. `data/SYN/wide/rgb/` contient 24 autres paires Blender en 960 × 540, avec les poses de référence isolées dans `gt/`. Ces scènes servent à l’étude optique. Le mouvement des mors ne valide pas celui de toutes les pièces mécaniques.
- `firmware/` contient les sketches de calibration et d’essai retrouvés dans le projet et leur guide. Ils restent indépendants du lanceur.
- `build/` est généré localement. `build/replay` vérifie la géométrie et le contexte graphique. **Le véritable raffinement utilise `build/refine`**, compilé depuis `vendor/m3t-kit/replay.cpp` et les sources DLR incluses. `build/raster.so` accélère les projections. `build/ik_preview` évalue le calcul géométrique Arduino sur PC.

## 3. Que fait exactement Start ?

| Étape | Question | Fichier produit sous `runs/<identifiant>/` |
|---|---|---|
| 1. Acquisition | Les deux vues sont-elles stables, identifiées et corrigées de la distorsion ? | `pair.json` avec chemins des images, dimensions, temps, K et B_T_C |
| 2. YOLO26s-seg | Quelle classe et quels pixels visibles pour chaque fragment ? | `observations.json` et références aux masques |
| 3. M3 | Quelles positions et rotations expliquent les deux vues ? | `candidates.json` avec hypothèses, montages, scores et motifs |
| 4. M3T dans M4 | Le recalage RGB améliore-t-il la pose retenue ? | `refine_input.json`, `refine_output.json`, `refine.log` puis `diagnostic.json` si le calcul aboutit |
| 5. Décision | La mesure est-elle exploitable et la cible admissible ? | `result.json`, éventuellement `proposal_offline.json`, puis `command.json` |

Un refus interrompt les étapes suivantes. Si la paire elle-même ne peut pas être créée, lis le message du terminal. Un `HOLD` peut être une exécution logicielle réussie. Le champ `reason` explique la décision. Les démonstrations synthétiques peuvent poursuivre un recalage à titre pédagogique après un doute M3. Le refus reste actif. Une mesure réelle douteuse s’arrête.

### Lire le premier résultat

Dans le pilote oblique `test_0001`, M3 a proposé une pose avec un score de **0,897583**. M3T a donné **0,896976** environ. Deux branches concurrentes n’étaient séparées que d’environ **0,001**. La visibilité latérale estimée était proche de 45 % et 49 %. Le conditionnement dépassait aussi le seuil configuré. La décision enregistrée est donc **HOLD**, cible nulle. Un petit déplacement numérique calculé sous une hypothèse incertaine reste inutilisable. Dans `train_0013`, les classes différentes ont donné **TYPE_INVALID**.

## 4. Les fichiers à ajouter, dans l’ordre

### A. Tu peux tester ton modèle aujourd’hui

Les poids entraînés sont absents de l’archive. **Choisis une seule ligne** et conserve les autres exports hors de `weights/`. Si ton fichier s’appelle `best.onnx`, copie-le sous le nom `model.onnx`.

| Fichier à déposer | Environnement | Usage |
|---|---|---|
| `weights/model.onnx` | Sur PC, `python -m pip install onnxruntime` | Premier essai recommandé, export segmentation standard ou E2E à vérifier |
| `weights/best.pt` | Ultralytics et PyTorch compatibles avec YOLO26 | Référence pour contrôler le décodage |
| `weights/model.engine` | TensorRT FP16 construit sur la Jetson cible, Ultralytics et dépendances compatibles | Déploiement à comparer à la référence |

```bash
python tools/run_yolo.py --inspect
python start.py --example demo --yolo
python start.py --pair data/SYN/wide/rgb/rgb00/pair.json
```

Contrôle l’ordre **0 transversale, 1 oblique_30, 2 chevron**. Spiroïde a été supprimée. Le modèle a été préentraîné sur du synthétique colorisé puis ajusté sur un mélange réel et synthétique. Les résultats rapportés en validation réelle sont environ 0,977 en Mask mAP50 et 0,958 en Mask mAP50–95. Ces scores évaluent les masques. La précision en millimètres et degrés doit être mesurée séparément.

Vérifie l’entrée 768 × 768, les coefficients de masque et les prototypes, la présence de NMS intégrée et le retour des masques à la taille de chaque image après suppression du remplissage. Compare sur les mêmes vues les classes, le contour de fracture et les pixels d’extrémité entre PT, ONNX et TensorRT. Le décodeur ONNX prévu attend une entrée image flottante et des sorties segmentation compatibles. Un export différent exige un adaptateur. Sur Jetson, conserve les paquets JetPack/CUDA/TensorRT et l’OpenCV compatible en place. Utilise un environnement avec `--system-site-packages` et adapte les dépendances Python sans dupliquer OpenCV. Vérifie le contexte GL, la mémoire et la latence sur la cible.

### B. Données historiques facultatives

Pour refaire M1 uniquement, décompresse le **jeu brut à quatre classes** directement dans `data/SYN/source/`. À ce niveau il faut `dataset.yaml`, `manifest.jsonl`, `images/`, `labels/` et `masques/`, avec `train/`, `val/`, `test/` et les PNG suffixés `_T01` et `_T02`. Évite un sous-dossier supplémentaire. Garde à part le jeu déjà nettoyé à trois classes.

```bash
python tools/migrate_syn.py
python tools/verify_syn.py --split test
python tools/make_wide.py --max-cases 3
python tools/benchmark_m3.py --max-cases 1
```

Les deux premières commandes migrent les scènes, les deux vues et toutes leurs annotations ensemble vers `data/SYN/clean/`. Les deux dernières évaluent la recherche sur des silhouettes rapides. Pour M3T il faut du RGB. Le fichier `data/SYN/OrthoAlign_C920_5000.blend` sert à régénérer des vues avec Blender. Ni Blender ni FreeCAD ne sont requis pendant une mesure.

## 5. M2 — préparer les caméras avec ton collègue

### Fixation et acquisition

Le repère B est au centre du plan médian de P09. X va du chariot vers P09, Y de la caméra latérale vers le banc, Z vers le haut. La conception place O à (−299,718259, 0, 0) mm dans B. Top est à O + (0, 0, 350) mm, Side à O + (0, −350, 0) mm. Les axes optiques nominaux forment 90°. Vérifie que les deux vues couvrent le volume de 360 × 120 × 120 mm, même aux positions extrêmes. Les poses finales viennent de la calibration.

1. Fixe les caméras sur le bâti rigide. Éclaire de manière diffuse et contrôle la netteté des deux extrémités. Travaille en MJPG 1920 × 1080 à la même résolution pendant la calibration et l’utilisation.
2. Identifie chaque caméra avec un chemin stable. Si les deux ont le même identifiant, utilise les ports USB physiques par chemin. Évite de dépendre de l’ordre de démarrage.
3. Copie la configuration une seule fois, puis renseigne les réglages réellement disponibles. Les deux vues partagent la liste de contrôles du modèle fourni. Si elles exigent des réglages différents, sépare ces contrôles dans le pilote avant calibration.

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-path/
cp -n calibration/capture.example.json calibration/capture.json
```

Dans `calibration/capture.json`, complète `top_device`, `side_device`, les numéros de série quand ils sont distincts, la mise au point manuelle, le temps d’exposition, le gain et la balance des blancs. Fixe les seuils de fraîcheur, de saut d’horloge, de netteté et de mouvement d’après des séries à l’arrêt et en mouvement. Définis les variables shell TOP et SIDE avec les mêmes chemins que dans le JSON avant les commandes suivantes.

```bash
TOP=$(python -c 'import json; print(json.load(open("calibration/capture.json"))["top_device"])')
SIDE=$(python -c 'import json; print(json.load(open("calibration/capture.json"))["side_device"])')
v4l2-ctl -d "$TOP" --list-ctrls
v4l2-ctl -d "$SIDE" --list-ctrls
python calibration/capture_lock.py lock --config calibration/capture.json --out calibration/locks.json
python calibration/capture_lock.py measure-sync --config calibration/capture.json -n 100
```

Les C920 sont indépendantes. Mesure le décalage et l’âge des images, purge les anciennes trames et vérifie la stabilité avant chaque paire. Les 300 ms proposés après mouvement sont une hypothèse initiale. Le délai de stabilisation mécanique et le décalage entre caméras sont deux grandeurs différentes.

### Intrinsèques — transformer un pixel en direction

Imprime `calibration/mires_1_1.pdf` sans redimensionnement. Mesure le pas sur plusieurs cases. Pour chaque caméra immobile, déplace une mire plane devant l’objectif, varie la distance, l’inclinaison et la position jusque dans les coins. Enregistre au moins 25 PNG bruts par caméra pour le calcul et une série indépendante pour la vérification. Prépare toi-même ces captures avec les réglages verrouillés. Les dossiers vides sont inclus.

| Rôle | Série de calcul | Série de contrôle | Fichier généré |
|---|---|---|---|
| Top | `data/REAL/Top/fit/` | `data/REAL/Top/holdout/` | `calibration/top.yaml` |
| Side | `data/REAL/Side/fit/` | `data/REAL/Side/holdout/` | `calibration/side.yaml` |

Ces commandes supposent les damiers fournis de 7 × 5 et 6 × 4 **coins internes** et un pas effectivement mesuré à 10 mm. Adapte les paramètres si ta mire diffère.

```bash
python calibration/intrinsics.py --role Top --fit 'data/REAL/Top/fit/*.png' --holdout 'data/REAL/Top/holdout/*.png' --cols 7 --rows 5 --square-m 0.010 --camera-id "$TOP" --lock-readback calibration/locks.json
python calibration/intrinsics.py --role Side --fit 'data/REAL/Side/fit/*.png' --holdout 'data/REAL/Side/holdout/*.png' --cols 6 --rows 4 --square-m 0.010 --camera-id "$SIDE" --lock-readback calibration/locks.json
```

K donne la focale en pixels et le centre optique. D décrit la distorsion. Les images utilisées ensuite sont corrigées une seule fois. Les coordonnées OpenCV augmentent vers la droite et le bas. Au montage idéal, la droite suit +X et le bas suit −Y en Top, −Z en Side. Ne rajoute aucun changement de signe après application des matrices calibrées.

### Extrinsèques — placer les deux caméras dans P09

1. Utilise `calibration/jig.scad`, `jig.stl` et les deux mires avec leur point d’orientation. Le gabarit nominal occupe le volume du demi-carter côté −Y. Vérifie la fixation hors tension, sans forcer. Retire le gabarit avant tout mouvement et vérifie que le remontage ne déplace pas les caméras. Les points imprimés restent sur la mire temporaire. Les fragments restent sans marqueurs.
2. Dans `calibration/jig.yaml`, renseigne `real.B_T_J_as_built`, les deux matrices `real.J_T_faces_as_built.top` et `.side`, ainsi que `real.printed_pitch` en mètres. Documente équerrage, épaisseur, flexion et répétabilité. Le coin de référence est le coin extérieur du damier. Les cotes nominales décrivent le dessin.
3. Pose le gabarit sur P09 et enregistre deux images brutes du même montage dans `data/REAL/jig/top.png` et `data/REAL/jig/side.png`. Sauvegarde le rig précédent avant écrasement.

```bash
python calibration/validate_rig.py status
cp calibration/rig.yaml calibration/rig.before.yaml
python calibration/rig_to_base.py calibrate --top-image data/REAL/jig/top.png --side-image data/REAL/jig/side.png --out calibration/rig.yaml --overwrite
```

Le calcul résout la pose de chaque face dans sa caméra. La relation est **B_T_C = B_T_J × J_T_face × inverse(C_T_face)**. Le rig mesuré passe à `MEASURED_UNVALIDATED`. Son empreinte relie les captures à leurs paramètres.

### Validation indépendante

Utilise une même mire orientée, visible des deux caméras, sur une platine dont la pose dans B est connue indépendamment. Déplace-la dans tout le volume y compris hors centre. Dans `data/REAL/shots.json`, fournis un objet avec `calibration_id` identique au rig, `face` valant `top` ou `side` selon le motif utilisé, et `shots` comme liste. Chaque entrée contient un `name` unique, la matrice mesurée `B_T_board` de 4 lignes de 4 nombres et `images` avec les deux clés `Top` et `Side`. Exemple de chemins relatifs au fichier JSON pour une même pose : `validation/a_top.png` et `validation/a_side.png`. Les deux images concernent les mêmes coins physiques. Sauvegarde aussi trois calibrations après remontages indépendants.

```bash
python calibration/validate_rig.py staged --rig calibration/rig.yaml --shots data/REAL/shots.json
python calibration/validate_rig.py repeat calibration/rig1.yaml calibration/rig2.yaml calibration/rig3.yaml
```

Examine `data/REAL/shots.report.json`, les vues rejetées et la couverture. Objectifs provisoires du module : RMS de reprojection ≤ 0,5 px, erreur 3D au 95e percentile ≤ 1 mm, répétabilité induite ≤ 1 mm. Le programme ne promeut pas automatiquement le rig au statut `VALIDATED`. Prévois une revue documentée des rapports et de l’empreinte avant toute validation. Recalibre si l’optique, le focus, la résolution ou le support changent.

## 6. M3 et M3T expliqués sur un fragment oblique

Imagine que la pointe de T02 est cachée derrière la pince en vue latérale. YOLO fournit encore le contour visible. Une seule pointe permettrait au mieux de localiser un point en 3D. Plusieurs orientations de l’os passent par ce même point. Pour trouver les angles, on utilise la forme entière visible dans les deux vues.

1. **YOLO** délimite les deux objets. Le programme les associe aux rôles gauche et droit et vérifie les classes entre vues. Une paire incompatible bloque le calcul. Vérifie cette attribution si les images sont retournées ou les objets proches.
2. **M3 commence loin de la solution.** Chaque centre de masque définit un rayon qui part de la caméra. Le point le plus proche des deux rayons fournit une amorce. La perspective et les mors déplacent les centres apparents. Ce point reste approximatif.
3. **M3 essaie plusieurs poses.** Pour chaque hypothèse, le programme dessine les triangles des OBJ dans les deux caméras virtuelles calibrées. À chaque pixel, le tampon de profondeur conserve la surface la plus proche. Si un mors passe devant l’os, cette partie ne doit pas compter comme os visible. On compare les silhouettes calculées aux masques YOLO par recouvrement et par contour, notamment près de la fracture. On conserve plusieurs solutions concurrentes.
4. **La mécanique réduit la recherche.** T01 coulisse en X et Z, avec orientation de montage 0° ou 180°. T02 suit P11 dans les six axes. Le montage initial dans la pince et la rotation ensuite produite par P11 sont distincts. Les cas de vision à 100–150 mm et ±18° ou ±30° sont des essais de perception. La course admissible de la machine se mesure séparément.
5. **M3T affine localement.** Le lanceur prend la première hypothèse et initialise les statistiques de couleur à cette pose. Le C++ utilise quatre modalités de région, T01 et T02 vus chacun par Top et Side. Il compare les couleurs le long de petites lignes traversant les bords projetés. Les deux vues contribuent aux corrections de chaque corps au fil de huit itérations. T01 conserve ses deux translations libres. Les mors `Banc.040`, `Banc.041`, `Pince_mobile_A` et `Pince_mobile_B` servent à modéliser les occultations. Les masques YOLO ont servi à initialiser la pose et à la vérifier ensuite.
6. **M4 décide.** Il examine le score avant/après, les résidus, la visibilité, l’écart entre hypothèses et les directions mal contraintes. Si plusieurs orientations expliquent aussi bien les images, on conserve `HOLD`. M3T peut dériver quand l’os et le mors beige se confondent. Revoir le montage, l’éclairage et les occultations avant de modifier les seuils.

Une transversale presque cylindrique peut rendre le roll impossible à déduire. Un chevron peut présenter une symétrie à 180°. Une oblique perd de l’information si sa pointe disparaît. Un montage mécanique indexé et contrôlé peut lever certaines ambiguïtés. Le MPU6050 sur P11 est facultatif pour la vision. Il ne mesure ni la translation ni un glissement de l’os dans sa pince. Ne lui attribue pas un angle absolu qu’il ne mesure pas.

## 7. Des deux poses à la correction 6-DOF

Une pose décrit un point d’origine et trois axes attachés à la pièce. La notation `A_T_B` transforme les coordonnées d’un point exprimé dans B pour les lire dans A. Une matrice 4 × 4 contient une rotation 3 × 3 et une translation. On calcule en mètres et radians, puis on affiche les millimètres et degrés. L’ordre de rotation est Rz(yaw) × Ry(pitch) × Rx(roll).

| Symbole | Sens | Comment l’obtenir |
|---|---|---|
| A = B_T_F1 | Pose actuelle de T01 dans P09 | Vision M3 puis M3T |
| D = B_T_F2 | Pose actuelle de T02 dans P09 | Même paire d’images |
| Gc = F1_T_F2 désiré | Relation correcte entre les fragments de la classe c | Monter une paire de référence bien alignée, mesurer les deux poses indépendamment et calculer inv(A_ref) × D_ref |
| M₂ = P_T_F2 | Position de T02 dans la pince solidaire de P11 | Mesurer simultanément P11 et T02, calculer inv(B_T_P) × D et répéter après démontage |

**M₂ est ici une matrice de montage. Le module M2 s’occupe des caméras.** La relation Gc tient compte des origines des deux fichiers CAO. Même parfaitement alignés, les centres des fragments sont éloignés.

| Calcul de `control/targets.py` | Expression |
|---|---|
| Relation actuelle entre les fragments | `H = inv(A) × D` |
| Erreur exprimée dans le fragment mobile actuel | `E = inv(H) × Gc` |
| Pose désirée du fragment mobile dans B | `D_star = A × Gc` |
| Pose actuelle de P11 | `P_now = D × inv(M₂)` |
| Pose désirée de P11 | `P_star = D_star × inv(M₂)` |
| Translation du centre de P11 dans B | `Δt = t_star − t_now` |
| Rotation corrective dans B | `ΔR = R_star × transpose(R_now)` |

Extrais ensuite Roll, Pitch et Yaw de ΔR. Évite de soustraire trois angles d’Euler séparément. La translation du centre de P11 dépend aussi du bras de levier entre la pince et l’os. Si H = Gc, les trois écarts de translation et les trois écarts angulaires doivent être nuls.

**Exemple pédagogique.** Si le centre de P11 est à Z = 2 mm et sa cible à Z = 6 mm, la correction verticale vaut +4 mm. Si la seule différence d’orientation est une rotation positive de 6° autour de X, l’affichage donne (0, 0, +4 mm, +6°, 0°, 0°). L’ESP32 doit résoudre la géométrie des six biellettes pour réaliser cette pose. Aucun servo ne représente à lui seul l’axe Z.

**Attention aux anciennes constantes.** Le diagnostic synthétique utilise la référence historique de 177,218259 mm entre origines. Le montage simulé utilise Tx(+2 mm) × Rx(roll de montage), dont l’inverse sert aux mors mobiles. Le jeu axial nominal de 0,30 mm doit être mesuré sur la paire de référence. Si Gc contient déjà ce jeu, ne l’ajoute pas une seconde fois. Ces trois nombres décrivent trois choses différentes.

## 8. Les mesures mécaniques à renseigner

Garde une copie des fichiers d’origine. Les YAML sont écrits sous forme compatible JSON. Conserve les clés exactes. Toute transformation rigide est une matrice 4 × 4, dernière ligne [0, 0, 0, 1], rotation orthonormale de déterminant +1, translation en mètres. Une valeur inconnue reste `null`.

| Chemin | Donnée à fournir ou vérifier |
|---|---|
| `config/classes.yaml`, `assets/mesh_frames.yaml` | Vérifier les trois IDs, les six fragments et les quatre mors contre les pièces imprimées |
| `config/frames.yaml → real.P_home_measured` | Pose B_T_P mesurée au zéro reproductible. La CAO donne X = −152 mm au repos, P09 Ø180 × 8 mm et P11 Ø160 × 8 mm |
| `config/mounts.yaml → real.F1_mount_datum` | Documenter la référence de T01, son Y et ses angles fixes. M3 vérifie la présence du champ mais suppose encore Y = 0 et les orientations nominales. Adapter la géométrie si le banc s’en écarte |
| `config/mounts.yaml → real.M2_per_reproducible_mount_and_class` | Dictionnaire par nom de classe puis par clé texte `"0"` ou `"180"` contenant P_T_F2. Mesurer le glissement et la répétabilité. Harmoniser les décalages des mors M3 et M4 si les mesures diffèrent du modèle |
| `config/golden.yaml → real_Gc.<classe>` | `F1_T_F2_at_approved_reduction`, `measured_gap_m`, `uncertainty_m` pour chaque classe |
| `config/carriage.yaml → real` | Courses X et Z, référence de position, jeu, distance d’arrêt, `S7_channel_verified`, table mesurée `S7_us_to_x_table_both_directions` |
| `config/limits.yaml → real` | `physical_channel_order` par servo, `measured_home_us_polarities_and_stops`, `collision_limits`, `settling_threshold`, `commissioned_control_envelope` |
| `config/workspace.yaml` | Distinguer le volume étudié par la vision, les essais mono-axe et les trajectoires combinées réellement vérifiées |

Certains champs servent encore de garde de présence. Le chargement des limites conserve notamment une distance simplifiée de 3 mm entre biellettes et ne construit pas les volumes interdits de P08 à partir du YAML. **Remplir le fichier ne suffit donc pas.** Il faut raccorder les mesures au calcul et tester chaque refus. L’estimation de P11 à partir de T02 suppose une fixation rigide. Si le fragment glisse, le calcul seul ne peut pas distinguer ce glissement d’un mouvement de la couronne.

## 9. De la cible aux servos

### Répartition des mouvements

`control/split.py` examine la faisabilité de la cible P11 et de poses intermédiaires. Si T01 avance d’une distance d selon X, la cible devient `Tx(d) × P_star`. Un déplacement du chariot change donc la référence. Il faut reprendre les deux images puis recalculer A et D. Z côté gauche se règle à la manivelle. Le chariot X motorisé reste à mettre en service. Une séparation visible de 150 mm peut dépasser la course combinée disponible. Dans ce cas, repositionnement mécanique contrôlé et nouvelle mesure.

| Décision envisagée | Signification |
|---|---|
| `HOLD` | Arrêt de la progression, vérifier le motif, éventuellement régler Z hors mouvement |
| `CARRIAGE_X` | Proposition de rapprochement axial de T01, à condition que le chariot soit validé |
| `P11` | Proposition de pose de couronne dans B, après vérification de faisabilité |
| `DONE` | Erreur dans la tolérance du calcul. Pour la validation finale, confirmer sur plusieurs mesures stables et une référence indépendante |

Les propositions éventuelles sont dans `proposal_offline.json`. Le lanceur conserve `command.json` en HOLD et l’émission physique interdite. Un nouvel appui recrée le contrôleur. La mémoire de boucle entre deux corrections reste à implémenter.

### Lire le firmware du banc

| Fichier | Fonction |
|---|---|
| `firmware/Calibration_P09/Calibration_P09.ino` | Calibration individuelle et mémorisation des réglages |
| `firmware/Test_6DOF_P09/Banc.h` | Gestion matérielle, PCA9685, paramètres de servos, NVS et sécurités du sketch |
| `firmware/Test_6DOF_P09/Geometrie.h` | Cinématique inverse et paramètres géométriques |
| `firmware/Test_6DOF_P09/Test_6DOF_P09.ino` | Séquences d’essai prédéfinies sur les axes et en mouvement combiné |

**Ne confonds pas les deux Start.** La commande série `start` du sketch d’essai armé lance douze excursions axiales puis un essai combiné. Elle ne doit jamais être envoyée par le bouton de l’application. Le contact déjà observé près de P08 rend ces essais inadaptés tant que les dégagements ne sont pas vérifiés. Les amplitudes mono-axe et la fonction de mouvement combiné sont distinctes.

| Zone, vue de la photo du banc | Servos | Canaux PCA9685 prévus |
|---|---|---|
| Rouge | S0, S1 | 0, 1 |
| Jaune, près de P08 | **S2, S3** | **2, 3** |
| Bleue | S4, S5 | 4, 5 |
| Chariot X | S7 | 6 prévu, absent du sketch six axes |

Le calcul géométrique cherche pour chaque palonnier l’angle qui maintient la longueur de sa biellette à la pose demandée. La base firmware utilise notamment un bras de 12 mm, des biellettes de 121,027 mm entre centres et des rayons de 72 et 60 mm. Ces valeurs doivent être confrontées au montage. Après validation des six angles ensemble, la calibration individuelle associe angles et impulsions PWM. Vérifie neutre, sens, valeurs à 45°, 90° et 135°, butées et jeu. Rejette toute la pose si une jambe dépasse ses limites.

```bash
./build/ik_preview 0 0 0 0 0 0
./build/ik_preview 1 0 0 0 0 0
python tools/benchmark_m4.py --seeds 1
```

Ces calculs PC n’actionnent aucun moteur. Le premier a donné six écarts nuls. Pour +1 mm X saisi côté firmware, la prévisualisation a donné environ −4,71° sur chaque voie. Le modèle Python du simulateur donne des signes alternés pour +1 mm dans B. Les bases et les conventions des palonniers diffèrent. Ces deux entrées ne constituent pas encore une comparaison de la même pose physique. Pour lever le doute, prends une pose B_T_P commune, convertis-la par rapport au home mesuré, applique les signes et la permutation des jambes **une seule fois**, puis compare les six positions de rotules et les longueurs reconstruites. Répète dans les deux sens des six axes et sur des poses combinées. Tant que la correspondance reste incertaine, aucun envoi physique.

### Ce qui reste à développer pour fermer la boucle

1. Écrire un récepteur de poses ESP32 distinct du programme d’essai et un pont Jetson vers ESP32. Définir ensemble la version, les unités, le repère, la pose absolue ou relative, l’identifiant de séquence, la durée de validité et le contrôle d’intégrité. Refuser les doublons, données périmées et mouvements simultanés.
2. Valider le référencement, les fins de course, le comportement à la perte de communication, le watchdog et l’arrêt d’urgence matériel indépendant. Tester la réaction sûre à une coupure sans risque de chute de P11. Vérifier les collisions sur toute la trajectoire avec P08, servos, palonniers, bielles, fils, pinces et fragments. Commencer par une simulation puis des essais encadrés hors charge.
3. Garder un état persistant par session. Pour une proposition validée, limiter l’incrément et la vitesse, recalculer l’IK côté ESP32, attendre accusé de réception puis fin ou défaut. La fin des impulsions ne prouve pas que le mécanisme a atteint sa pose. Confirmer l’immobilité et reprendre une nouvelle paire.
4. Recalculer l’erreur, vérifier sa diminution et interrompre en cas de divergence, oscillation, glissement, perte d’objet, changement de classe, délai excessif ou nombre maximal de corrections atteint. Après rapprochement du chariot, refaire la mesure avant toute correction P11. La boucle peut réduire le jeu résiduel sans garantir sa disparition.

## 10. Programme de demain et critères de fin

| Ordre | Toi | Ton collègue | Preuve attendue |
|---|---|---|---|
| 1 | Lancer les deux démos et lire les motifs | Vérifier l’image des deux caméras et le montage | Deux rapports et deux vues nettes, moteurs hors commande |
| 2 | Ajouter le modèle et comparer démo annotée et YOLO | Comparer PT/ONNX et TensorRT sur les mêmes images | Masques aux bons pixels et trois classes correctes |
| 3 | Tester les paires Blender et relever les erreurs par classe | Mesurer le gabarit et calibrer K, D et B_T_C | Rapport 3D indépendant, montages ambigus identifiés |
| 4 | Mesurer les références Gc, M₂ et le home | Tester `python start.py --live` sur banc immobile | Poses et diagnostic traçables, ou refus expliqué |
| 5 | Réconcilier l’IK et traiter P08 | Vérifier canaux et sécurités avec toi | Comparatif de géométrie et limites mesurées |
| 6 | Développer le pont et la boucle après validation | Vérifier les défauts et la répétabilité | Essais contrôlés puis bilan indépendant |

**Un bon premier jalon est une mesure réelle justifiée sans mouvement.** Pour déclarer le banc terminé, compare les poses et l’écart au niveau de la fracture à une référence indépendante sur les trois classes, deux montages, plusieurs éclairages, grands écarts, angles combinés et cas occultés. Consigne erreur médiane, 95e percentile et maximum en mm et degrés, taux de refus, erreurs acceptées à tort, latence et répétabilité après remontage. Le projet vise moins de 3 mm et moins de 5°. Définis avant les essais le point mesuré, le critère angulaire et le taux d’acceptation requis. Un roll indéterminé doit rester signalé. Un seul succès ne valide pas le système.

### Contrôles logiciels et limites de cette livraison

```bash
python -m pytest -q tests -rs
python calibration/validate_rig.py sim
python calibration/validate_rig.py cases
```

Le contrôle local avec les composants natifs a donné **161 tests réussis et 13 ignorés**. Certains tests sont explicitement en attente de matériel ou d’une campagne de mesures. Le pilote RGB a été exécuté avec un contexte OpenGL logiciel et les masques fournis. Les 24 paires Blender ont été générées. Elles restent à évaluer avec tes poids. L’interface graphique, les deux C920 réelles, le calcul sur Jetson, la validation sur platine physique, la compilation Arduino et les mouvements du banc restent à vérifier sur le matériel concerné.

Option de compilation sans écran dans un répertoire de compilation neuf, avec GLFW 3.4, les bibliothèques de développement OSMesa et les autres dépendances natives installées :

```bash
cmake -S m3t -B build -DCMAKE_BUILD_TYPE=Release -DOA_OSMESA=ON
cmake --build build -j2
```

### Demande à donner à Gemini avec ce document

> Explique-moi OrthoAlign en darija marocaine, bchwia bchwia. Commence par la démo oblique et raconte ce qui se passe quand je clique sur Start. Pour chaque étape, indique le fichier d’entrée, le calcul, le fichier de sortie et comment reconnaître un échec. Fais-moi comprendre la différence entre M3, M3T, M4 et M₂, puis montre avec un exemple simple pourquoi la pose du fragment et celle du centre de P11 diffèrent. Distingue ce que je peux lancer demain sans moteurs, les valeurs à mesurer avec mon collègue et ce qui doit encore être programmé. Ne suppose aucune calibration, course ou précision acquise.
