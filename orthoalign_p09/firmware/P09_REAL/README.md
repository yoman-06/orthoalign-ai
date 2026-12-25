# Firmware P09_REAL

Firmware ESP32 du banc OrthoAlign P09 (hérité du pack `OrthoAlign_REAL_P09`).
Il expose le protocole série utilisé par `hybrid/station.py` :

    -> id | arm | move x y z r p w | ping | stop
    <- P09 READY / P09 NVS / P09 FAULT / P09 ACTIVE | ACK | POS ... | DONE ... | ERR ...

Il conserve les six calibrations NVS `oa-p09` et les restrictions de jeu du banc
(P11 proche du HOME, P31/P32 démontés, S7 absent). Ne pas effacer la flash :
la calibration NVS ne doit pas être recréée par le firmware.

Voir `docs/P09_REAL_LIRE_AVANT_ESSAI.md` avant toute alimentation. Le banc reste
un prototype sur maquette inerte, en aucun cas un dispositif médical.
