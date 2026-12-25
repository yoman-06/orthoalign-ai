# OrthoAlign P09 · Station Jetson de mise au point

> **Contexte digital twin.** Ce document provient du pack `OrthoAlign_REAL_P09`.
> Dans ce dépôt, le tableau de bord du banc est le panneau **Banc P09** du twin
> (`http://localhost:8080`) et le serveur associé est `server.py`. Les scripts
> `START.sh`/`INSTALL.sh` mentionnés ci-dessous appartiennent au pack d'origine ;
> ici, utiliser `pip install -r requirements.txt` puis `python server.py`.
> Le firmware à téléverser est `firmware/P09_REAL/P09_REAL.ino`.


Prototype sur maquette inerte uniquement. Ne jamais utiliser sur une personne. Le logiciel ne détecte ni les efforts ni le contact. Un arrêt dans le navigateur ne remplace pas un dispositif de coupure matériel indépendant.

## 1. Banc hors tension

- S7 absent et T01 immobilisé. P31 et P32 démontés. Vérifier P08, les six bielles, le serrage et le dégagement de tous les câbles. Ne pas utiliser ce profil avec carters remontés.
- Garder P11 soutenu au voisinage du HOME avant chaque armement. Distance entre faces internes P09 et P11 au HOME selon le classeur, 150,46 mm avec tolérance ±0,50 mm aux trois points. Les hauteurs des rotules au HOME sont de 30,0 mm ±0,30 mm.
- Vérifier les connexions de la carte existante avec le schéma du banc. PCA9685 à 0x40, SDA 21, SCL 22, OE 23 actif bas avec rappel matériel haut au démarrage, arrêt sur GPIO 27 avec entrée haute en défaut. Pas de pontage de l’arrêt. Alimentation des servos indépendante de l’USB, masse commune.
- Le firmware reprend Banc.h et Geometrie.h de P09 V4 et les limites PWM du sketch Test_6DOF. Il vérifie les valeurs NVS oa-p09 par comparaison aux six lignes du classeur dans config. Il n’écrit pas la calibration. Les canaux 0 à 5 seuls sont pilotés. Ne pas effacer la flash. Garder une sauvegarde de votre sketch et de la NVS.
- Avant toute alimentation, vérifier la stabilité du support en cas de perte de maintien. Dégager la zone, garder la coupure matérielle accessible. Faire le premier autotest sans fragments. Ne jamais repositionner les pièces pendant un mouvement ou avec les servos armés.

## 2. Firmware et installation

Dans Arduino IDE avec le support ESP32 installé, ouvrir firmware/P09_REAL/P09_REAL.ino avec ses trois .h dans le même dossier. Choisir la carte réelle et son port. Désactiver l’effacement intégral, compiler puis téléverser. Fermer le moniteur série. Une ouverture série peut redémarrer la carte.

Extraire le dossier OrthoAlign_REAL dans Downloads ou Téléchargements. Copier OrthoAlign_Hybrid_3classes.zip de Kaggle directement dans ce dossier ou dans models/. Le nom doit être exact. Alternative sans ZIP, copier les fichiers dans models/seg/best.onnx et models/pose/best.onnx. Supprimer l'ancien ZIP pour que les modèles extraits à la main restent prioritaires. Les fichiers .pt ne sont pas utilisés.

Arrêter les autres programmes utilisant les deux caméras ou le port du robot, y compris les ponts ROS et le moniteur série. Ne pas arrêter la totalité de ROS 2. Ouvrir un terminal directement dans le dossier extrait, sans sudo.

    bash DIAGNOSTIC.sh
    bash INSTALL.sh
    bash START.sh

Le diagnostic seul peut signaler l'absence de dépendances avant installation. Python 3.10 ou supérieur recommandé, venv avec accès à OpenCV système. L’installation utilise Internet pour les paquets manquants. Le calcul ONNX utilise le CPU, sans PyTorch ni TensorRT. Aucune cadence temps réel garantie. Si une roue ARM64 manque, conserver le message et les versions JetPack et Python avant de modifier les bibliothèques système.

Si les périphériques sont ambigus, éditer config/banc.env. Exemple à adapter selon le diagnostic, ne pas confondre ESP32 du panneau et ESP32 de l’hexapode.

    TOP=/dev/video0
    SIDE=/dev/video2
    ESP=/dev/ttyUSB0
    ROS_OBSERVER=0

Utiliser si possible les liens stables /dev/v4l/by-path. L’utilisateur doit avoir les droits sur les groupes vidéo et série (souvent video et dialout). Les captures sont demandées en MJPG 1280×720, 30 images/s, puis ramenées à 960×540 avant letterbox 768. Contrôler le sens TOP/SIDE à l’écran. Le serveur se limite à 127.0.0.1. Si le navigateur ne s’ouvre pas, copier l’adresse imprimée.

## 3. Premier essai mécanique

1. Sans fragments, vérifier le fonctionnement de l’arrêt matériel avec P11 soutenu et hors des trajectoires. Un défaut nécessite inspection puis redémarrage. Vérifier la compatibilité du câblage avant armement.
2. Cocher la vérification du banc puis Armer à HOME. Cette commande applique directement les six valeurs HOME. En cas de mouvement inattendu utiliser la coupure matérielle. Vérifier la géométrie du classeur.
3. Tester X +1 mm. Vérifier au pied à coulisse que T02 s’éloignerait de T01. Si le signe est inversé, arrêter. Retour HOME puis confirmer l’observation. Lancer Hexapode Start. Il ouvre en X, teste Z, Y, Roll, Pitch, Yaw séparément et revient à HOME. Il ne vérifie pas la position mécanique des servos.
4. Quitter, mettre le montage en sécurité hors énergie et installer les deux fragments compatibles. Au HOME aligner leurs axes et régler 5 mm de translation suivant X par rapport à la position emboîtée. Sur une oblique, comparer les bords homologues au même niveau. Sur un chevron, comparer une pointe au creux correspondant. La distance la plus courte entre les faces ne vaut pas nécessairement 5 mm. Vérifier manuellement le passage sur toute trajectoire avant essais motorisés. Hypothèses du filtre géométrique, bras pivot–coupe ≤100 mm et rayon de coupe ≤11 mm, montage nominal. Le filtre est une approximation. En cas de doute, ne pas lancer les mouvements.

## 4. Essai optique et correction

- Avec les pièces installées, choisir la classe, puis utiliser SEG + POSE avant armement. Vérifier les deux vues annotées, les deux rôles et les points. L’analyse est une photo, Flux direct réaffiche la vidéo. Les images doivent rester nettes et les caméras fixes. Aucun mouvement n’est exigé pour ce test.
- Refaire armement, test du sens X+ et retour HOME. Vérifier physiquement les 5 mm. L’autotest complet n’est pas obligatoire avec les pièces montées.
- Enregistrer HOME mémorise quatre paires. Identifier les axes déclenche de vrais mouvements autour de X = +3,5 mm. Le contrôleur estime la réponse des repères relatifs à X, Y, Z, pitch et yaw et contrôle une pose indépendante puis le retour HOME. Une calibration par montage et par session. Recommencer après changement de caméra, résolution, mise au point, classe ou fragment. Les fichiers logs/cal_*.npz sont des traces, jamais rechargés automatiquement.
- La commande « Simuler fracture » aléatoire a été retirée du twin. La fracture réelle est celle mesurée par SEG+POSE : la pose plateforme et l'écart os/plateforme sont affichés dans le panneau Banc P09, puis le twin anime le retour vers HOME. Les limites mono-axe du classeur ne sont pas cumulables. La calibration (référence HOME puis axes) reste obligatoire pour obtenir l'écart os/plateforme.
- Analyser calcule le prochain incrément sans le transmettre. ALIGN reprend de nouvelles images et applique jusqu’à 12 pas réévalués. Aucune inversion du scénario mémorisé. La dernière consigne sert à convertir le pas en pose absolue et à vérifier l’enveloppe. Le retour manuel HOME est une fonction distincte. Il effectue un mouvement réel sans utiliser les images pour guider sa trajectoire.
- Aligné visuellement signifie que deux contrôles consécutifs donnent RMS < 2,5 px et erreur maximale < 6 px, relativement au HOME de référence. Les seuils sont expérimentaux. Ni l’erreur en mm ni la position des servos ne sont mesurées. La stabilité des points ne prouve pas la qualité du modèle sur le réel.
- Approche −1 mm est facultative, distincte de la correction. Réservée à une pose recentrée et à un jeu axial mesuré d’au moins 4 mm avant chaque pas. Limite de consigne X = −2 mm par rapport au HOME, aucun contact recherché. Vérifier physiquement après chaque pas. Si la vérification visuelle après le mouvement échoue, l’appareil reste à sa dernière consigne. Ne pas insister.
- Le logiciel peut arrêter la séquence en HOLD loin du HOME. Inspecter avant tout retour. Si le dégagement est incertain, utiliser la coupure matérielle et soutenir la plateforme. STOP logiciel fige les sorties, il ne supprime pas le couple. Rupture des messages série en mouvement, gel de la trajectoire après 800 ms. AU et défaut I2C désactivent les sorties, perte de maintien possible. Après STOP, remettre le banc en sécurité et redémarrer carte et application. Garder l’onglet actif pendant les mouvements.

## 5. Équipe et essais

Ce pack est autonome. Ne jamais lancer un second pont série en même temps. Avec l’environnement ROS 2 sourcé et rclpy accessible, ROS_OBSERVER=1 active la publication seule de /ortho/bench/commanded (std_msgs/String JSON) à 10 Hz. Les champs sont les six consignes en mm et degrés. Le temps est celui de publication. Le drapeau measured reste faux. Cette sortie ne pilote pas le Digital Twin existant et ne déclenche aucun workflow. Ne pas la traiter comme une pose mesurée.

    ros2 topic echo /ortho/bench/commanded

Tests hors ligne facultatifs avec g++ et Python installés, depuis le dossier du projet.

    bash TESTS.sh

Ces tests se servent de substituts Arduino et de projections idéales. Les messages ERR GAP et ERR WATCHDOG sont les rejets attendus. Aucun poids entraîné, Jetson, bus I2C ou mouvement physique n’est validé par ces essais. Consulter logs/events.log en cas de HOLD.
