# OA5-S7B — firmware de référence du contrôleur intégré

Source reprise **sans modification** du firmware de référence fourni dans
`OrthoAlign_GPU.zip` (dossier `firmware/P09_REAL`, protocole `OA5`). Elle est
conservée ici pour la traçabilité ; elle n'est ni flashée ni modifiée par les
scripts d'intégration.

- PCA9685 : adresse I2C `0x40`, PWM 50 Hz, SDA GPIO21, SCL GPIO22.
- CH0 à CH5 : six servomoteurs de l'hexapode.
- **CH6 : servomoteur S7 du rail de T01** (ne pas confondre avec CH7).
- OE GPIO23, arrêt d'urgence GPIO27, liaison série 115200 bauds.
- Les six calibrations de l'hexapode sont dans la NVS. **Ne pas effacer la NVS.**
- La plage S7 utilisée est 120°–180° ; `limit 120` est vérifié avant l'armement.
- Le firmware recalcule l'IK à chaque pas, vérifie l'enveloppe, les butées et
  le watchdog. La remontée `POS` est une position de trajectoire interne, pas
  une mesure d'encodeur.

Si la carte est déjà en `OA5-S7B` avec les bonnes calibrations, **ne pas la
reflasher**. Le contrôleur vérifie `id` → `OA5 READY` avant l'armement. Voir
`firmware/LIRE_MOI_OA5.txt` pour la procédure manuelle de vérification.

Le dossier voisin `P09_REAL` correspond à l'ancien banc SEG+POSE sans rail S7.
Il reste disponible pour le mode legacy, mais ne doit pas être lancé en même
temps que le contrôleur intégré.
