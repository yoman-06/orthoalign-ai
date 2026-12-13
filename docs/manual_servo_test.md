# Test manuel des servos (sans le modele)

Objectif : faire bouger **chaque servo independamment**, en largeur d'impulsion
(microsecondes), sans IK, sans pose et sans le modele 3D. C'est la maniere de
verifier le cablage, le sens de rotation, les butees et l'amplitude de chaque
axe en attendant que le modele soit pret.

Le pilotage se fait avec `tools/servo_jog.py`.

---

## 1. Mettre a jour le firmware (obligatoire)

Le firmware a gagne quatre choses dont l'outil a besoin :

| Commande | Role |
|---|---|
| `CAL` | renvoie les butees, le home et le sens des 6 servos |
| `WHERE` | renvoie l'impulsion courante des 6 servos |
| `HOME <n>` | home d'un seul servo (re-arme la carte) |
| `STOP` | **fige** la carte : plus aucun mouvement jusqu'a un `HOME` |

Il borne aussi chaque servo a sa plage de calibration : une impulsion hors
`[us45, us135]` est ramenee dans la plage, cote firmware.

Depuis VS Code cote Windows (PlatformIO), ESP32 branche sur son port COM :
clique sur le bouton **Upload** (la fleche `->` dans la barre d'etat
PlatformIO). Ne pas passer par `pio run` en ligne de commande : ca ne marche
pas sur ce poste.

Verifie avant de cliquer que `upload_port` dans `platformio.ini` correspond au
COM affiche par `usbipd list`.

Ensuite, redonne le port a WSL : `usbipd attach --wsl --busid <n>`.

---

## 2. Test rapide

Un seul programme peut ouvrir `/dev/ttyUSB0` a la fois : **arrete le pont ROS**
(`hexapod_bridge_cpp`) avant de lancer l'outil.

```bash
cd ~/ORTHOALIGN-AI
python3 tools/servo_jog.py --port /dev/ttyUSB0
```

Au demarrage, l'outil lit la calibration sur l'ESP32 et affiche :

```
  calibration lue sur l'ESP32 (6 servos)

  servo plage (us)        home  position    ecart
  ------ ---------------- ----- --------- --------
  S0     1021 .. 2124      1757      1757       +0  <-
  S1     1100 .. 2192      1464      1464       +0
  ...
```

Puis on travaille servo par servo :

```
servo_jog> sel 0        # je prends S0
servo_jog> +25          # +25 us
servo_jog> -25          # retour
servo_jog> 1800         # position absolue
servo_jog> home 0       # S0 revient a son home
servo_jog> q            # quitter
```

Aucune commande n'est envoyee toute seule : le servo ne bouge que quand tu
valides une ligne. C'est ce qui rend le test sur, servo par servo.

---

## 3. Commandes

| Commande | Effet |
|---|---|
| `list` | tableau des 6 servos |
| `sel <n>` | selectionne le servo `n` (0 a 5) |
| `<us>` | position absolue du servo selectionne (`1600`) |
| `+ [us]` / `- [us]` | avance / recule (defaut 25 us) |
| `goto <n> <us>` | position absolue d'un servo precis |
| `home [n]` | home de tous les servos, ou du servo `n` |
| `sweep [n] [full]` | balayage lent du servo `n` |
| `identify` | fait bouger chaque servo l'un apres l'autre |
| `where` | relit les impulsions courantes |
| `stop` | fige la carte |
| `q` | quitter |

Les memes operations existent en une seule ligne, sans mode interactif :

```bash
python3 tools/servo_jog.py --port /dev/ttyUSB0 status
python3 tools/servo_jog.py --port /dev/ttyUSB0 goto 2 1600
python3 tools/servo_jog.py --port /dev/ttyUSB0 nudge 4 -30
python3 tools/servo_jog.py --port /dev/ttyUSB0 sweep 2
python3 tools/servo_jog.py --port /dev/ttyUSB0 identify
```

Sans materiel, pour voir ce que l'outil enverrait :

```bash
python3 tools/servo_jog.py --dry-run
```

---

## 4. Ce qu'il faut noter pendant le test

Pour chaque servo, fais `identify` puis `sweep`, et remplis :

| Servo | Axe qui bouge | Sens (+ -> ?) | Course sans point dur | Butees atteintes ? | Observation |
|---|---|---|---|---|---|
| S0 | | | | | |
| S1 | | | | | |
| S2 | | | | | |
| S3 | | | | | |
| S4 | | | | | |
| S5 | | | | | |

C'est ce tableau qui dira si la calibration est utilisable telle quelle, ou
s'il faut resserrer les butees avant de brancher le modele.

---

## 5. Securites

- **Plage** : chaque servo est borne a `[us45, us135]` de sa calibration, a la
  fois dans l'outil et dans le firmware. Une valeur aberrante est ramenee dans
  la plage, avec un message.
- **Balayage** : par defaut `sweep` reste a 80 % du plus petit debattement
  autour du home, pour ne pas taper les butees. `sweep n full` balaie toute la
  plage de calibration — a n'utiliser que si le mecanisme est degage.
- **STOP** : avant, `STOP` renvoyait tous les servos au home. Maintenant il
  **fige** la carte : les servos gardent leur derniere impulsion et refusent
  tout `MOVE`/`SRV` jusqu'a un `HOME` explicite. C'est le comportement attendu
  par `alignment_node` (`STOP` = arreter, `RESET` = `HOME`), et c'est plus sur
  qu'un retour au home en pleine course.
- **`MOVE`** : l'IK est maintenant branchee. Une pose (mm, deg) est convertie
  en impulsions pour les 6 servos. Pose hors portee -> `ERR IK <motif>` et
  **aucun** servo ne bouge (le calcul est fait entierement avant d'appliquer).
- **Un seul programme par port** : arrete le pont ROS avant d'utiliser
  `--port`, sinon l'outil tombe sur un port deja ouvert.

---

## 6. Passer par ROS 2

Si tu veux tester la meme chose a travers le pont (le chemin qu'empruntera le
modele), lance `hexapod_bridge_cpp` puis :

```bash
python3 tools/servo_jog.py --ros
```

L'outil publie alors sur `/hexapod/servo_raw` (`[canal, us]`) et appelle
`/esp32/home`. Il ne peut pas lire `WHERE` dans ce mode : il suit l'etat
localement, a partir de la calibration par defaut.

Le chemin brut existe deja en une commande :

```bash
ros2 topic pub --once /hexapod/servo_raw std_msgs/msg/Float64MultiArray "{data: [2, 1600]}"
```

---

## 7. Depannage

| Symptome | Cause | Solution |
|---|---|---|
| `impossible d'ouvrir /dev/ttyUSB0` | port absent (WSL) | `usbipd attach --wsl --busid <n>` |
| idem, mais le port existe | permissions | `sudo usermod -a -G dialout $USER` puis reconnexion WSL |
| `Address already in use` / pas de reponse | pont ROS deja ouvert | `pkill -f hexapod_bridge` puis relancer |
| `! pas de reponse a CAL` | ancien firmware | reflasher (section 1) |
| `ERR HALTED` | carte en STOP | `home` |
| `ERR BAD_SRV` | canal hors 0..5 | verifier le numero de servo |
