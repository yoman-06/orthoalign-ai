# M2 — Acquisition et calibration des deux C920 : rapport

**Statut du module : DESIGN. Essais réels : EN ATTENTE.** Aucune mesure n'a été faite sur le banc.
Tous les chiffres ci-dessous viennent de données **SYN** (images rendues, horloge simulée, seed 0) et
valident le code, pas la précision du banc. `calibration/rig.yaml` est un stub `DESIGN` (K, D, B_T_C = null).

## Livrables
| Fichier | Rôle |
|---|---|
| `calibration/capture_lock.py` | V4L2/OpenCV : chemin USB stable + série, verrouillage avec **relecture**, purge, stabilité, appariement, rejets, relecture de sessions, `measure-sync` |
| `calibration/intrinsics.py` | K, D par caméra (mire mobile), résidus global / par zone / vues réservées, `top.yaml` `side.yaml` |
| `calibration/rig_to_base.py` | jig, détection + détrompage, IPPE, `B_T_C`, `rig.yaml`, rayons dans B, undistort, `pair.json` |
| `calibration/validate_rig.py` | validation indépendante (mire à 45°), hors-mire / hors-centre, répétabilité, banc SYN, tableau par cas |
| `schemas/pair.schema.json` + `schemas/examples/` | schéma 2020-12, 1 exemple valide, 6 invalides |
| `tests/test_m2.py` | 49 tests passés, 5 skips explicites `PENDING_HARDWARE` |
| `requirements.txt` | dépendances versionnées |

Seul `pair.json` est produit par M2 ; les quatre autres contrats ne sont pas créés. Les annexes de
l'énoncé ont été extraites telle quelles dans `config/`, `assets/`, `calibration/jig.yaml`.

## Exécuté (SYN)
`python -m pytest tests/test_m2.py -v` : **49 passed, 5 skipped** (log : `pytest_m2.txt`).
`validate_rig.py sim` et `validate_rig.py cases` : `sim/sim_report.json`, `sim/cases.json`.

| Mesure SYN (bruit 1 niveau de gris) | Top | Side |
|---|---|---|
| Intrinsics : RMS ajustement / vues réservées (px) | 0,081 / 0,100 | 0,072 / 0,068 |
| Résidus réservés centre / milieu / bord (px) | 0,087 / 0,112 / 0,075 | 0,048 / 0,072 / 0,127 |
| Extrinsèque vs vérité sim : dt (mm) / angle (°) | 0,16 / 0,024 | 0,12 / 0,031 |
| Reprojection de la mire du gabarit (px) | 0,022 | 0,016 |
| Reprojection sur la validation indépendante (px) | 0,18 | 0,25 |

Validation 3D indépendante, 1260 points, couverture du volume 0,94 / 1,07 / 1,07 :
tous 0,071 mm RMS (p95 0,113, max 0,19) ; dans la mire 0,043 ; **hors mire 0,073 (n=1196)** ;
centre 0,065 ; **hors centre 0,082 (n=449)**. Répétabilité, 3 remontages : 0,023 mm induit.

**Lecture prudente.** Ces erreurs sont très optimistes : le rendu et le modèle de distorsion sont
identiques, la vérité de platine est exacte, il n'y a ni flexion, ni erreur de cote, ni écart d'encre.
Les cibles (0,5 px ; 1 mm) sont donc « tenues » par construction en simulation seulement. Les
trois remontages SYN partagent la même vérité : ils mesurent le bruit de calibration, pas la
répétabilité mécanique.

## Par cas, rejets compris (`cases.json`)
| Cas SYN | Résultat |
|---|---|
| extrinsèques exactes / bruit 1 / bruit 3 | acceptés, ≤ 0,15 mm et ≤ 0,03° |
| face posée à 180° | **rejet** : 209 mm / 179° d'écart à la conception (tolérance 20 mm / 5°) |
| face en miroir | **rejet** : orientation incertaine |
| caméras permutées | **rejet** : damier 7×5 introuvable |
| pas imprimé 10,5 mm supposé 10 mm | **accepté par la calibration** (reprojection 0,015 px, erreur de caméra 14,7 / 11,5 mm), **rejeté par la validation indépendante** |
| capture : saine / source périmée / saut temporel / écart 2 s / flou / mouvement | acceptée / 5 rejets avec motif |

Un défaut a été trouvé par ce tableau puis corrigé : la face à 180° était d'abord acceptée. Une garde
de cohérence avec la conception rejette maintenant ce cas (test dédié).
Performances par classe de fragment : sans objet pour M2.

## En attente (aucune donnée réelle)
- Écart de temps Top/Side sur matériel (300 ms reste une attente à tester) ; mode MJPG 1920×1080 négocié ; commandes V4L2 effectivement relues.
- Cotes as-built du gabarit : `jig.real.{B_T_J_as_built, J_T_faces_as_built, printed_pitch}` sont null, la calibration réelle est donc **refusée** (testé en CLI).
- 25 vues d'intrinsics par caméra plus série indépendante avec une mire mesurée ; extrinsèques réelles ; platine de validation ; 3 vrais remontages.
- Seuils de capture null à mesurer : `max_age_ns`, `max_jump_ns`, `sharpness_min`, `motion_max_px`.

## Hypothèses à confirmer
- Point de détrompage : centre à 2 mm des bords haut/gauche du papier, damier centré, rayon 0,8 mm → local (−3, −2) mm sur Top et (−8, −3) mm sur Side. À vérifier sur `mires_1_1.pdf` imprimé (non fourni).
- Mire mobile SYN : 9×6 coins, 20 mm. Fixture, pas la vraie mire ; la CLI exige `--cols --rows --square-m` mesurés.
- Cibles proposées par moi : 3D interprétée comme p95 ≤ 1 mm (et pas le maximum) ; répétabilité ≤ 1 mm induit ; garde de conception 20 mm / 5°.
- `v4l2-ctl` n'est testé que contre une sortie de **format** écrite à la main (fixture), jamais contre une C920. L'horodatage est pris au retour de `grab()` : il inclut la latence USB/MJPG, non caractérisée.
- Le pas imprimé n'est pas observable depuis une seule mire plane (ambiguïté d'échelle) : seule la validation par platine le détecte.
- Les solutions IPPE ne sont pas ambiguës dans la sim (rapport ≈ 150–200). Le drapeau d'ambiguïté et la levée par points étagés sont testés sur un cas quasi frontal construit pour cela, pas sur le banc.
- La CLI réelle `staged` (validation) refuse faute de données : la fonction `validate_staged` existe et est testée en SYN uniquement.

`runs/SYN_example/` contient la paire d'exemple (source SYN) référencée par `schemas/examples/pair.valid.json`.
