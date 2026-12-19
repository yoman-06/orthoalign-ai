# OrthoAlign · M2 Nextronic · Jetson

Ce correctif se copie dans la racine OrthoAlign de la version S7 / ROS 2 Humble. Sauvegarder le script et les anciennes mesures. Aucun changement du firmware, de start.py ou de ROS. Le profil standard reste disponible. Effectuer les essais sur banc immobile, moteurs coupés. Fermer ROS, guvcview et tout autre lecteur des webcams.

## Préparer

Depuis OrthoAlign, avec le ZIP dans le répertoire personnel et le venv du projet installé.

```bash
source .venv/bin/activate
sudo apt install v4l-utils
cp -n calibration/capture_lock.py calibration/capture_lock.py.before_nextronic
unzip -o ~/OrthoAlign_M2_Nextronic.zip
python -c 'import cv2; print(cv2.__version__)'
v4l2-ctl --list-devices
ls -l /dev/v4l/by-path/
lsusb -t
for d in /dev/video0 /dev/video2; do
  v4l2-ctl -d "$d" --list-ctrls
  v4l2-ctl -d "$d" --list-formats-ext
done
python calibration/capture_lock.py bind --top /dev/video0 --side /dev/video2
```

Vérifier les rôles visuellement avant toute calibration. bind écrit capture.json avec les chemins stables by-path. Il refuse un fichier existant. Le cas échéant, le déplacer dans une sauvegarde datée avant de relancer bind. Si les deux caméras ont le même numéro de série, conserver leurs ports et étiqueter les câbles.

## Comparer deux éclairages

Poser une feuille mate unie bien éclairée dans chaque vue. Ne plus déplacer les supports. Première acquisition avec l'éclairage actuel. Deuxième acquisition après extinction des plafonniers, rubans et autres sources modulées, sous lumière naturelle indirecte suffisante. Laisser la caméra se stabiliser avant chaque série.

```bash
python calibration/capture_lock.py probe --out runs/lumiere_A -n 150
python calibration/capture_lock.py probe --out runs/lumiere_B -n 150
```

Chaque dossier doit être nouveau. Le rapport est écrit même en cas d'écart de cadence si les images sont lisibles. Un refus peut aussi indiquer une caméra occupée, un format rejeté ou un contrôle indisponible. Ne pas poursuivre après un refus.

| Indicateur | Lecture |
|---|---|
| cameras → Top ou Side → mode | Format et cadence rapportés par OpenCV/V4L2 sur le flux ouvert |
| fps_host | Débit de lecture des deux flux simultanés, décodage et diagnostic inclus |
| dt_ms | Décalage entre retours des grab sur la Jetson. Aucune preuve de synchro matérielle |
| band_rms | Variation temporelle des moyennes par ligne après retrait de la moyenne image et du profil fixe. Plus bas est préférable sur scène fixe de luminosité comparable |
| luma_mean, luma_std | Niveau lumineux et variation globale, vérifier visuellement ombres et saturation |
| Top_bandes.png, Side_bandes.png | Temps vers la droite, lignes verticalement. Des traces obliques répétées signalent des bandes qui défilent |
| Trois PNG par caméra | Contrôler aussi les bandes fixes, les couleurs, le cadrage et les détails à pleine taille |

Le diagnostic ne certifie pas une fréquence électrique ni la qualité optique. Une scène très sombre ou saturée peut masquer le défaut. sharpness_320_median est un indicateur réduit, jamais la valeur de sharpness_min en pleine résolution.

Si 15 est demandé mais 30 est annoncé, changer uniquement fps à 30 dans calibration/capture.json et refaire le test double flux sur un dossier neuf. Si le 720p30 échoue, essayer temporairement 640×480 MJPG 30 pour diagnostiquer la charge. Privilégier des contrôleurs USB indépendants pour retrouver une résolution supérieure. Un hub alimenté sur le même bus ne rajoute pas de bande passante. Ne pas changer le mode après calibration.

## Figer les paramètres réellement accessibles

Réglages de départ : brightness, contrast, saturation et hue à 128. white_balance_automatic à 1 conserve le mode automatique. Si les couleurs varient, comparer 0 et 1 à lumière définitive. Vérifier le rendu après réouverture du flux. Aucune température manuelle n'est disponible. Le script applique les cinq valeurs aux deux caméras. Une commande absente ou une relecture différente provoque un refus. L'exposition, le gain et le focus restent inconnus.

```bash
python calibration/capture_lock.py lock --config calibration/capture.json --out calibration/locks.json
python calibration/capture_lock.py measure-sync --config calibration/capture.json -n 100
```

Vérifier les deux modes et les cinq valeurs relues. La mention locked_ok ne concerne que ces commandes. Ne jamais réutiliser un ancien locks.json si la dernière commande a échoué. Refaire ces essais après toute reconnexion.

## Mires et rig

Vérifier d'abord la netteté de la mire au centre et aux bords, à plusieurs profondeurs, puis après réouverture de chaque flux. Si une variation de mise au point modifie le cadrage ou la précision, suspendre la calibration et choisir une caméra à optique stable. Utiliser un éclairage permanent diffus, à faible modulation vérifiée. Retirer le fil s'il traverse des coins.

Mesurer le pas imprimé. Pour chaque image déplacer la mire, l'immobiliser puis lancer une seule commande. Répéter avec des poses variées pour 25 images fit et 5 indépendantes holdout par caméra. Ne pas réutiliser les anciennes photos C920.

```bash
python calibration/capture_lock.py shot --role Top --out data/REAL/Top/fit
python calibration/capture_lock.py shot --role Top --out data/REAL/Top/holdout
python calibration/capture_lock.py shot --role Side --out data/REAL/Side/fit
python calibration/capture_lock.py shot --role Side --out data/REAL/Side/holdout
```

Sauvegarder et déplacer les anciens top.yaml, side.yaml et rig.yaml mesurés avant de produire les nouveaux fichiers. Remplacer la valeur de PAS par la mesure en mètres.

```bash
PAS=0.010
TOP=$(python -c 'import json; print(json.load(open("calibration/capture.json"))["top_device"])')
SIDE=$(python -c 'import json; print(json.load(open("calibration/capture.json"))["side_device"])')
python calibration/intrinsics.py --role Top --fit 'data/REAL/Top/fit/*.png' --holdout 'data/REAL/Top/holdout/*.png' --cols 7 --rows 5 --square-m "$PAS" --camera-id "$TOP" --lock-readback calibration/locks.json
python calibration/intrinsics.py --role Side --fit 'data/REAL/Side/fit/*.png' --holdout 'data/REAL/Side/holdout/*.png' --cols 6 --rows 4 --square-m "$PAS" --camera-id "$SIDE" --lock-readback calibration/locks.json
```

Vérifier les deux séries indépendantes. Mesurer l'équerre dans P09 et renseigner jig.yaml selon la procédure M2. Immobiliser l'équerre. Ne pas effacer les points de détrompage. La commande jig refuse d'écraser les anciennes photos.

```bash
python calibration/capture_lock.py shot --role jig --out data/REAL/jig
python calibration/rig_to_base.py calibrate --top-image data/REAL/jig/top.png --side-image data/REAL/jig/side.png --out calibration/rig.yaml --overwrite
python calibration/validate_rig.py status
```

Retirer l'équerre après la calibration. Contrôler l'absence d'ambiguïté, le RMS cible ≤ 0,5 px et l'erreur indépendante cible ≤ 1 mm sur le volume avec les mesures réelles du banc.

```bash
python calibration/validate_rig.py staged --rig calibration/rig.yaml --shots data/REAL/shots.json
```

Les cinq seuils max_dt_ns, max_age_ns, max_jump_ns, sharpness_min, motion_max_px restent volontairement null avant caractérisation. Les trois premiers sont en nanosecondes. Mesurer sur les deux flux avec le banc immobile et avec des exemples à rejeter. Utiliser les fonctions sharpness et motion_px du module sur les images originales. Ne pas copier des seuils C920. Le mode live restera bloqué tant que ces champs seront absents. Les commandes shot et probe enregistrent des images de calibration, sans autorisation de mouvement.

## Compatibilité vérifiée

Utiliser de préférence OpenCV 4.11 pour reproduire les essais logiciels. Le projet demande OpenCV ≥ 4.10 et < 4.13. Avec OpenCV 5.1, deux tests d'extrinsèques synthétiques ont signalé une ambiguïté. Ne pas désactiver ce contrôle. Vérifier la version du venv de la Jetson avant de remplacer une bibliothèque JetPack. Pour reproduire les essais depuis OrthoAlign :

```bash
python -m pytest -q tests/test_m2.py tests/test_nextronic.py
```
