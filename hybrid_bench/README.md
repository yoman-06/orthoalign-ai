# Banc P09 hybride (SEG + POSE + servos)

Intégration du pack `OrthoAlign_Hybrid_3classes` / `OrthoAlign_REAL_P09` dans
ORTHOALIGN AI. Le serveur remplace l'ancien flux YOLO `best.pt` par les deux
modèles ONNX :

- `orthoalign_p09/weights/model.onnx` : segmentation 3 classes
  (`transversale`, `oblique_30`, `chevron`) ;
- `orthoalign_p09/weights/pose.onnx` : rôles `T01`/`T02`, 7 repères par fragment.

## Lancer

```bash
cd /home/sa3d/ORTHOALIGN-AI
python3 hybrid_bench/server.py
```

Le serveur écoute `http://127.0.0.1:5000` et expose les mêmes routes que le
serveur du digital twin : `/frame`, `/stop`, `/p09/status`,
`/p09/live/<0|1>`, `/p09/ai/<0|1>`, `GET /p09/alignment-plan` et
`POST /p09/action/<cmd>`.

`/p09/status` publie la pose plateforme, la position os estimée par SEG+POSE et
l'écart os/plateforme. `/p09/alignment-plan` transforme ces valeurs en plan 3D
réel (os mesuré → HOME, plateforme → -écart) avec la géométrie CAO copiée dans
`hybrid_bench/cad/`. La fracture aléatoire (`Simuler fracture`, `--random`) a été
retirée : la position os vient uniquement des modèles.

Les caméras et le port ESP32 se règlent dans `config/banc.env` (`TOP`, `SIDE`,
`ESP`) ou par l'environnement. Sous Windows, les caméras USB (`USB`/`UVC`) sont
priorisées et la caméra intégrée écartée via pygrabber. Les modèles sont
cherchés automatiquement dans `orthoalign_p09/weights/` ; `HYBRID_MODELS_DIR`
permet de pointer ailleurs.

## Firmware

Le firmware P09_REAL est dans `orthoalign_p09/firmware/P09_REAL/` (copie du pack
d'origine). Protocole et sécurité : voir `docs/P09_REAL_LIRE_AVANT_ESSAI.md`.

## Gardes

Le calcul se fait par asservissement visuel (`control.py`) sur les 28 repères
des deux vues. Le déplacement n'est émis qu'après `arm`, calibration des axes
(`cal`) et référence HOME. Le firmware ESP32 P09_REAL contrôle l'enveloppe et le
jeu de la plateforme ; `STOP` fige les sorties. Le banc est une maquette inerte :
ne jamais l'utiliser sur une personne.

## Tests

```bash
PYTHONPATH=. python3 -m pytest -q tests/test_hybrid_bench.py
```
