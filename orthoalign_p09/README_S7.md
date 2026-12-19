# OrthoAlign P09 • ESP32 et pont Jetson S7

Banc expérimental sur fragments imprimés. La compilation et les essais logiciels ne qualifient ni les butées, ni les collisions, ni la précision sur le banc.

## Installation

- Décompresser le projet complet dans un nouveau dossier. Conserver les calibrations de terrain séparément. Pour une mise à jour, comparer les YAML avant de recopier les données mesurées.
- Dans Arduino IDE, ouvrir `firmware/Test_6DOF_P09/Test_6DOF_P09.ino` avec les deux en-têtes du même dossier. Compilation vérifiée pour ESP32 Dev Module, Arduino-ESP32 2.0.17.
- Conserver la table de partitions et la carte actuelles. Désactiver l’effacement intégral de la flash. Relever les valeurs avec `liste` avant et après téléversement.
- Le sketch lit `oa-p09/mesures` avec Preferences en lecture seule. Dossier, MAGIC, six Mesure, période et checksum identiques. Aucune commande S7 n'appelle sauver(). Le sketch séparé de calibration ne change pas.
- Installation du pont dans le venv Jetson avec `python -m pip install pyserial==3.5`. Les fichiers .yaml fournis sont des documents JSON valides en YAML. Pour une autre mise en forme YAML, installer aussi PyYAML.
- Conserver les dépendances vision du projet pour start.py. L'interface graphique reste en lecture seule. Ce guide remplace les mentions antérieures de Z manuel et de S7 absent.
- Caméras Nextronic (profil `nextronic`, commandes `bind`, `probe`, `shot`) : voir [NEXTRONIC.md](NEXTRONIC.md). Le profil C920 standard reste disponible.

## Géométrie de la transmission du STEP

Fichier examiné : ORTHOALIGN_AI_P6_Hexapode_Fixe_XZ (2).step. Coordonnées XY du monde CAO en mm.

| Centre | X | Y |
|---|---:|---:|
| Axe MG90S_translation | −122 | 0 |
| P07_palonnier | −122 | 12 |
| P07_chariot | −78,6295 environ | 0 |

Palonnier de rayon r = 12 mm, bielle P06 d'entraxe L ≈ 45 mm, axes du coulisseau et du servo alignés en Y. Le STEP ne contient pas de dentures permettant de calculer un rayon primitif. Si la mécanique montée comporte réellement un pignon, utiliser sa géométrie et la rotation mesurée avec x = r_primitif × Δθ en radians.

Pour le STEP, angle α depuis la position CAO vers +X, en radians :

    f(α) = 12 sin(α) + sqrt(45² − 12² cos²(α))
    C = f(α950) − f(α1500)

La position à 1500 µs et le gain angulaire de S7 ne sont pas encodés dans le STEP. Avec α1500 = 0 et un gain supposé de 0,09°/µs, α950 = 49,5°, C ≈ 10,074385 mm. La limite géométrique jusqu'au point mort depuis cette pose vaut 57 − √1881 ≈ 13,63 mm. Aucune de ces valeurs ne constitue une course mesurée.

Conversion linéaire de commande demandée, avec C > 0 :

    x_mm = C × (1500 − clamp(u,950,1500)) / 550
    u_µs = clamp(1500 − round(550 × x_mm / C), 950, 1500)

Le mouvement réel est non linéaire. Relever plusieurs positions dans les deux sens. Le script attend une table de contrôle mais la conversion embarquée reste linéaire. Les mesures intermédiaires servent à évaluer son erreur. Comparer à la précision requise avant de l'utiliser.

## Moniteur série • cinq contrôles avant la Jetson

1. Soutenir P11, décharger les pinces, dégager P08 et vérifier l'AU matériel. Débuter sorties déconnectées si la position est inconnue. Régler 115200, fin de ligne LF. Envoyer PING puis liste. Attendre PONG et les six calibrations à l'identique.
2. Vérifier que le banc est près du home et S7 au recul. Envoyer armer puis ETAT. Attendre STATE 1 0 1500 et la course. Sur déclenchement AU, supprimer la cause, puis acquit et armement explicite.
3. En dégagement contrôlé, tester S7_US 1490 puis STOP pendant une rampe. Vérifier la coupure OE. Réarmer uniquement après contrôle des positions, puis HOME.
4. Tester S7_MM 0.2, POSE 0 0 0 0 0 0 puis ALIGN 0 0 0 0 0 0 0 séparément. Attendre chaque OK. Vérifier que ALIGN -1 0 0 0 0 0 0 donne ERR LIMIT sans déplacement.
5. Après vérification des dégagements, relever progressivement la course réelle entre 1500 et 950 µs dans les deux sens. Rentrer avec HOME puis STOP. Mettre à jour les deux constantes, recompiler et revérifier ETAT.

## Protocole

Tout mouvement exige armer et une calibration NVS valide. Une seule commande à la fois. CR et LF acceptés. Les commandes manuelles historiques sont conservées. Ne pas utiliser la séquence manuelle start pour une mesure de vision. Ses amplitudes et le risque de contact P08 restent ceux du sketch d'origine.

| Commande | Effet et réponse |
|---|---|
| PING | PONG |
| ETAT | STATE armé occupé dernière_consigne_us course_mm |
| STOP | OE haut, abandon de la commande, OK STOP |
| HOME | Retour S7 puis P11 à zéro, OK HOME |
| S7_US u | Entier borné à 950…1500, OK S7_US avec valeur bornée |
| S7_MM x | Position absolue 0…C, OK S7_MM avec consigne en mm |
| POSE x y z rx ry rz | Pose cible rapportée au home firmware, mm et degrés, OK POSE |
| ALIGN x7 x y z rx ry rz | Prévalidation puis S7, pause et P11, OK ALIGN |

- Au démarrage, CH6 est préchargé à 1500 µs et OE reste coupé. Un servo sans retour de position ne permet pas de garantir une rampe depuis une position inconnue. Si la consigne initiale est réellement connue, `armer 1200` par exemple part de cette valeur puis revient progressivement à 1500. Ne pas deviner cette valeur. Le premier armement positionne aussi P11 au home comme dans l'ancien programme.
- S7 varie de 5 µs toutes les 20 ms. P11 suit 160 points à 20 ms. Une attente de 350 ms termine chaque mouvement. OK confirme la fin des consignes, sans mesure mécanique.
- À période nominale de 20 ms, CH6 utilise 195…307 ticks, soit environ 952,15…1499,02 µs. Les valeurs sont arrondies vers l’intérieur. Vérifier la période réelle au scope. La mesure au réglet doit utiliser ce firmware.
- ERR FORMAT, ERR BUSY, ERR DISARMED, ERR LIMIT, ERR IK, ERR I2C, ERR AU ou ERR PAUSE indiquent une commande non terminée. Ne jamais réessayer automatiquement. STOP logiciel dépend du port, de la boucle et des écritures en cours. Il ne remplace pas l'AU câblé.
- La prévalidation échantillonne l'IK, les angles, le PWM et les sauts entre points. Elle ne détecte pas tous les contacts mécaniques. Le retrait du câble seul n'interrompt pas automatiquement une trajectoire embarquée.

## Commandes Jetson

Depuis la racine du projet, test sans ouvrir de port :

    python tools/send_esp32.py --command examples/s7_dry.json --s7-current-mm 0 --dry-run

Résultat attendu : S7_MM 1. Un delta positif est ajouté à la position S7 de départ. La position initiale ne vaut jamais zéro par défaut. Le mode réel utilise la valeur fournie lors de la capture, recoupée avec ETAT. Le dernier PWM est une consigne, pas un capteur de déplacement.

    python tools/send_esp32.py --command runs/IDENTIFIANT/command.json --port /dev/ttyUSB0 --dry-run
    python tools/send_esp32.py --command runs/IDENTIFIANT/command.json --port /dev/ttyUSB0 --execute

Remplacer IDENTIFIANT. Par défaut, simulation. Un HOLD, TYPE_INVALID, un rejet M4 ou une cible absente restent refusés même en simulation. Le mode réel exige une réponse y. Un délai dépassé après tentative d'envoi déclenche une tentative STOP et aucune retransmission. Vérifier physiquement le banc en cas de perte de liaison.

## Activation après qualification du banc

- `config/carriage.yaml` et première constante de l’INO : même CARRIAGE_MAX_MM réel. Dans real, fixer x_min_m à 0, x_max_m à C/1000, consigner les couples [µs, mm] dans S7_us_to_x_table_both_directions avec clés advance et return. Confirmer S7_channel_verified et course_verified seulement après contrôle. Z est fixe côté actionnement. La vision peut estimer la hauteur fixe de T01. Le planificateur n'autorise aucun ajustement Z du chariot. Le Z de P11 reste actif.
- `config/limits.yaml` : conserver motion_enabled à false jusqu'à qualification. Vérifier les calibrations NVS, polarités, home et physical_channel_order (S0 à S5 sur 0 à 5, S7 sur 6). Mesurer dans real.collision_limits les boîtes keepout_boxes_B au format liste de [[xmin,ymin,zmin],[xmax,ymax,zmax]] dans B en mètres, incluant les marges de P08, et rod_rod_min_m. Les boîtes contrôlent les segments des biellettes. Qualifier aussi les volumes balayés des palonniers, servos et pinces.
- Définir real.commissioned_control_envelope avec les six clés x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg. Chacune contient [minimum, maximum] mesurés dans la convention firmware. Les indicateurs p08_checked, firmware_axes_checked et path_checked doivent correspondre à des tests réels réussis avant mise en service. combined_checked concerne une éventuelle commande combinée qualifiée. Le planificateur normal sépare les mouvements.
- Vérifier le rig VALIDATED, les références Gc et M₂, les signes de la pose et le home réel. Par défaut start.py et les relectures conservent HOLD. Seul le mode explicite sur une capture réelle peut préparer une commande 1.1 si toutes les validations sont satisfaites. L'ancien schéma 1.0 reste inchangé.
- Fermer le Moniteur Série. L’ESP32 doit rester armé. Certains adaptateurs USB réinitialisent la carte à l’ouverture malgré DTR/RTS désactivés. Dans ce cas, le pont refuse le mouvement. Il ne réarme jamais la carte automatiquement.
- Pour une capture avec position initiale réellement vérifiée à 0 mm, lancer la commande suivante. Remplacer 0 par la position actuelle aux captures suivantes.

    python start.py --live --yolo --prepare-esp32 0 --confirm-port /dev/ttyUSB0

Le pont ouvre la demande de confirmation dès la décision. La validité M4 de 2 s est conservée et revérifiée avant l’écriture. En cas d'expiration, refaire une capture. Sans --confirm-port, le fichier est seulement préparé. Les fichiers command.json, result.json et proposal_offline.json doivent correspondre. L’émission d’une même décision est limitée à une tentative par fichier command.sent. Ne pas modifier les refus ni réutiliser une ancienne capture.

P11 utilise target.firmware_pose déjà convertie par M4 en coordonnées firmware, mètres et radians. Le pont change les unités une seule fois, sans inverser les signes. CARRIAGE_X utilise target.delta_X_B_m. Après un mouvement du chariot, lancer une nouvelle mesure avant de corriger P11. ALIGN est disponible au Moniteur Série pour les essais supervisés. Le pont sait encoder un ALIGN explicitement qualifié, mais ne fusionne jamais deux décisions M4.
