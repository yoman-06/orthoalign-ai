# GUIDE DE DÉMONSTRATION — SOUTENANCE

Ce guide décrit le cycle opérateur réel. Aucune étape ne doit être sautée : la
confirmation du banc est obligatoire avant l'armement et avant chaque mouvement.

## Avant d'ouvrir l'interface

Sur la Jetson :

```bash
./CHECK_SYSTEM.sh --fast
./START_JETSON.sh
```

Vérifier dans le terminal :

- deux caméras physiques détectées, mode 2560×1440 demandé ;
- port ESP32 CH340 détecté ;
- moteur SEG indiqué (TensorRT GPU, OpenCV DNN CUDA ou ONNX Runtime CPU) ;
- API et télémétrie WS affichées ; rosbridge lancé si installé.

Zone dégagée, plateau soutenu, S7 physiquement en retrait à 180°, course
120–180° libre, arrêt d'urgence à portée. Si le port série est déjà ouvert par
un autre programme, ne pas continuer : un seul contrôleur est autorisé.

Sur le PC de visualisation (sans DGX, Sunshine/Moonlight) :

```bash
./START_DGX.sh
```

L'interface s'ouvre (ou l'URL est affichée). Ne pas ouvrir de second onglet
d'essai sur un autre banc.

## Étape 1 — Vérifier l'écran

1. Le Digital Twin original s'affiche (salle, maquette, navigation).
2. Le badge en haut indique la télémétrie :
   - `MAQUETTE SYNCHRONISÉE · CONSIGNES · ROS 2` (ou WebSocket/SSE) ;
   - ou `TÉLÉMÉTRIE SYNTHÉTIQUE · AUCUN MATÉRIEL` en mode test.
3. Si le badge indique `DÉCONNEXION · DERNIÈRE POSE FIGÉE`, ne pas armer :
   vérifier que `START_JETSON.sh` tourne et que le heartbeat/télémétrie passe.
4. Cliquer sur l'onglet **Banc P09** en haut (ou la tuile Banc P09 à droite).
   Le panneau **Banc P09 · campagne** remplace alors l'ancien panneau P09_REAL.

Le panneau montre :

- l'état (`OFF`, `READY`, `NEAR`, etc.) et le message technique ;
- les pilules `SEG`, `Caméras`, `Armé`, `Réf. proche`, `Départ vérifié`,
  `Retour prêt/validé`, `ESP`, `Liaison` ;
- les deux vues caméra TOP/SIDE (boutons Analyse/Direct) ;
- les consignes plateau et S7, clairement séparées des mesures ;
- le moteur d'inférence réellement actif ;
- les sections **Trajet de retour** et **Mesures image · YOLO SEG + OpenCV**.

## Étape 2 — Armer

La case de confirmation rappelle : banc dégagé, arrêt matériel vérifié, plateau
soutenu, S7 initialement à 180°, course 120–180° vérifiée.

1. Cocher cette case. Aucun sélecteur d'amplitude n'est présent : le plan
   fourni (30 poses + 12 autotests) est déjà dimensionné.
2. Cliquer sur **Armer**.

Le bouton n'est actif que si les caméras sont en 2K, le modèle SEG est prêt, le
confirmation est cochée et la télémétrie est en ligne. Un contrôleur en STOP
verrouillé refuse l'armement.

Séquence visible dans le Digital Twin et dans le journal :

1. ouverture du port OA6-P09 et contrôle `OA6 READY` / NVS ;
2. retour HOME ;
3. douze autotests : X+, X−, Y+, Y−, Z+, Z−, roulis+, roulis−, tangage+,
   tangage−, lacet+, lacet−, chacun depuis HOME avec retour HOME ;
4. COMBO continu de 240 pas de 20 ms, qui termine à HOME ;
5. approche S7 vers 120°, acquisition de la référence visuelle proche ;
6. recul S7 vers 180° et vérification du dégagement.

T01 reste retiré pendant les autotests du plateau. Le premier cycle complet
dure environ une minute hors inférences et rail. La progression et STOP restent
visibles pendant tout le mouvement.

Le bouton devient **Fracture** en phase `READY`. Les consignes
intermédiaires sont publiées à environ 10 Hz et la maquette suit les matrices
de consigne du firmware.

## Étape 3 — Fracture

Cliquer sur **Fracture**.

- Le contrôleur vérifie l'état et le dégagement S7.
- S'il est à 120°, il contrôle la référence proche puis recule automatiquement
  à 180° avant de poursuivre.
- Il choisit automatiquement une pose parmi les 30 poses vérifiées de
  `config/poses30.json`, sans répétition avant épuisement des 30.
- Aucune sélection manuelle de scénario, aucun bouton « Scénario suivant ».
- L'hexapode exécute translation axiale X puis pose absolue ; la maquette 3D est
  mise à jour pendant le mouvement, pas après.
- Une fois la mécanique stabilisée, les deux vues sont capturées, analysées
  par SEG et OpenCV. Les masques/axes/extrémités sont visibles sur les vignettes
  et les mesures projetées (px, px, degré) dans **Mesures image**.
- La section **Trajet de retour** est préparée avec « Trajet inverse des
  consignes » ; l'IK est validée et le bouton principal devient **Valider**.
  La section résidus affiche ensuite les écarts observés sans bloquer.

En l'absence de détection complète, le message invite à reprendre la mesure :
**Reprendre la mesure** ne réexécute pas le mouvement précédent.

## Étape 4 — Valider

Lire les résultats et vérifier visuellement le plateau, puis cliquer sur
**Valider**.

Le trajet inverse est composé des poses absolues dans l'ordre inverse
(`pose q → axe X → HOME`), jamais `-q`. L'IK est recalculée à bord par le
firmware ; les positions intermédiaires sont publiées et la maquette suit.
Le contrôleur vérifie le retour, rapproche S7 à 120°, affiche les résidus
observés (même imparfaits ou « Mesure finale indisponible ») sans les rendre
bloquants, et verrouille la référence proche. Le bouton redevient **Fracture**
et la pilule `Retour validé` s'affiche. Il n'est **pas nécessaire de réarmer**
ni de redémarrer l'application pour enchaîner un autre cycle. Le trajet inverse
est une suite de consignes, pas un asservissement visuel.

## Étape 5 — STOP

Le bouton **STOP** est toujours visible. Il n'est jamais désactivé par un
mouvement en cours. Il envoie STOP au firmware et verrouille le contrôleur.

- Le STOP logiciel fige les consignes ; le couple peut subsister.
- Pour un danger, couper l'alimentation des servos et utiliser l'arrêt
  d'urgence matériel.
- Après un STOP, inspecter le banc, soutenir la mécanique, puis redémarrer le
  service (`STOP_SYSTEM.sh` ou Ctrl-C, puis `START_JETSON.sh`) pour un nouveau
  cycle.

Fermer l'onglet ou perdre le heartbeat déclenche le même verrouillage de
sécurité. En cas de perte de la télémétrie, la dernière maquette connue reste
figée et l'état de déconnexion est affiché.

## Ce qu'il ne faut pas confondre

- **Consignes** : `q`, rail, PWM, positions intermédiaires = trajectoire
  calculée à partir des 30 poses et du firmware. Pas de mesure d'encodeur.
- **Mesures** : résultats SEG+OpenCV de chaque vue, en pixels et degrés. Elles
  servent à vérifier les étapes et ne calculent pas la consigne 6D.
- **Table S7** : le jeu affiché en mm est une calibration physique interpolée
  (avec hystérésis), pas une distance mesurée en direct.
- **Mode synthétique** : l'interface affiche un bandeau permanent. Il ne prouve
  rien sur le matériel réel.

## Mode test sans maquette

```bash
./START_JETSON.sh --synthetic
```

Puis, sur le PC (Sunshine/Moonlight), lancer le Digital Twin et ouvrir la même
campagne. Tout est étiqueté `SYNTHÉTIQUE`. Le test E2E automatisé
`npm run test:e2e:synthetic` refuse de s'exécuter si `/api/health` n'annonce pas
`synthetic=true`. Ne jamais lancer ce test ni ce mode sur le banc physique comme
preuve d'essai.
