# OA6-P09 — firmware V2 (hors dossier de sketch)

Dossier Arduino final, **cinq fichiers uniquement** :
`orthoalign_p09/firmware/OA6_P09/`

- `OA6_P09.ino` — protocole OA6, séquence de cycle, COMBO, S7 CH6 ;
- `Banc.h`, `Geometrie.h`, `Path.h` — repris de la référence OA5-S7B sans
  modification de la NVS, des calibrations ni de la cinématique ;
- `Combo.h` — profil continu 240 pas / 20 ms.

Ne pas ajouter de fichier dans ce dossier : l'IDE Arduino ne doit voir que le
sketch et ses quatre en-têtes. Ce document est volontairement placé à côté.

## Carte et compilation

Le profil documenté par le dépôt (`orthoalign_p09/README_S7.md`) est
**ESP32 Dev Module**, Arduino-ESP32 **2.0.17**. La carte réellement branchée
doit être confirmée avant tout téléversement ; ne pas deviner un profil de
partitions ni un FQBN sur un autre matériel.

Compilation réalisée sans matériel, dans cet environnement, avec :

- Arduino CLI 1.6.1 ;
- cœur `esp32:esp32@2.0.17` ;
- FQBN `esp32:esp32:esp32` (ESP32 Dev Module) ;
- Adafruit PWM Servo Driver Library **3.0.3** (branche GitHub) et Adafruit
  BusIO **1.17.4**.

Commande de contrôle (adapter si Arduino CLI est installé ailleurs ou si le
profil de carte diffère) :

```bash
arduino-cli core install esp32:esp32@2.0.17
arduino-cli compile --fqbn esp32:esp32:esp32 orthoalign_p09/firmware/OA6_P09
```

Résultat observé : **319 581 octets (24 %)** de la flash programme,
**22 644 octets (6 %)** de RAM statique. C'est une compilation, pas un essai
matériel.

Sur ce PC, l'outil et le cœur ont été installés localement dans
`.tools/arduino/` (non versionné). Le détail de la commande est donné dans le
rapport de tests.

## Téléversement — opération supervisée du 26 décembre

1. Ouvrir `OA6_P09/OA6_P09.ino` dans l'IDE Arduino Windows avec
   `Banc.h`, `Geometrie.h`, `Path.h` et `Combo.h` dans le même dossier.
2. Sélectionner la carte réellement branchée et son port COM. Conserver le
   profil de partitions et l'environnement ESP32 validés ; désactiver
   l'effacement complet.
3. Vérifier la compilation, puis téléverser **une seule fois** si la carte est
   encore en OA5-S7B. Ne jamais téléverser à distance sans responsable du banc.
4. **Ne pas effacer la NVS**, ne pas lancer Calibration_P09 ni Test_6DOF_P09.
5. Moniteur 115200, fin de ligne New Line : envoyer seulement `id`. Attendre
   `OA6 READY`. Si `OA5`, la mise à jour n'a pas pris ; si `NVS`, `AU`, `FAULT`
   ou `I2C`, inspecter sans contourner. Fermer le moniteur avant de rendre
   l'USB à la Jetson.
6. La source OA5-S7B reste dans `orthoalign_p09/firmware/OA5_S7B/` pour un
   retour arrière cohérent (firmware + backend + Twin).

Aucun flash, aucune action sur les servos, aucune commande `arm`/`combo` n'a
été exécutée pendant cette préparation.
