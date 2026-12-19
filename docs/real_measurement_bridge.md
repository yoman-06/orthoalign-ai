# Pont mesure réelle → digital twin

Ce document décrit le chaînon logiciel ajouté pour qu'un run réel de
`orthoalign_p09` puisse être présenté au digital twin et à F-Automation sans
attendre que les caméras soient calibrées.

## 1. Ce qui est en place

| Élément | Rôle |
|---|---|
| `src/orthoalign_core/orthoalign_core/measurement_bridge.py` | Lit un run réel (ou SYN de test) et le convertit en plan twin + payload WF2 |
| `GET /api/real/measurement` (gateway, port 8000) | Aperçu en lecture seule d'un run ; ne démarre aucune session et n'envoie aucun webhook |
| Bouton « Aperçu mesure réelle » (twin > Automatisation > Workflows) | Affiche les champs du dernier run dans le twin, en lecture seule |
| `src/orthoalign_core/test/test_measurement_bridge.py` | 10 tests sans ROS ni matériel |
| `orthoalign_p09/tools/check_readiness.py` | Inventaire des données de calibration/mouvement encore manquantes |
| `orthoalign_p09/run_pipeline.sh` | Lance `start.py` avec GLFW local et NumPy 1.26 isolé |
| `orthoalign_p09/setup_native.sh` | Reconstruit `build/raster.so` et `build/refine` ; extrait GLFW sans sudo |
| `orthoalign_p09/calibration/capture.nextronic.json` + `NEXTRONIC.md` | Profil de capture Nextronic (si les caméras du banc sont des Nextronic) |

## 2. Ce que le pont lit

Un run `runs/<id>/` produit par `start.py` :

- `pair.json` : source, `pair_id`, calibration, images ;
- `diagnostic.json` : poses M3T et erreur résiduelle ;
- `result.json` : décision M4 (`OK`, `REJECTED`, `SYN`), poses `B_T_P`,
  `B_T_P_star`, `delta_t_B_m`, `delta_R_B` ;
- `command.json` : action (`P11`, `CARRIAGE_X`, `DONE`, `HOLD`), cible,
  `admissible`, `physical_emission_allowed` ;
- éventuellement `candidates.json` (montage retenu).

Aucune valeur n'est inventée. Si une pose ou un delta est absent, le champ
correspondant reste à zéro ou vide et `poses_available` vaut `false`.

## 3. Ce que le pont produit

Un contrat `orthoalign_real_measurement` :

```json
{
  "kind": "orthoalign_real_measurement",
  "run_dir": "…/runs/<id>",
  "pair_id": "…",
  "source": "REAL",
  "status": "PROPOSAL",
  "result_status": "OK",
  "action": "P11",
  "admissible": true,
  "plan_ready": true,
  "plan_status": "PENDING",
  "reason": "…",
  "physical_emission_allowed": false,
  "plan": { }
}
```

Règles importantes :

- `plan_ready` n'est vrai que si `result.status` vaut `OK`/`SYN`,
  `command.status` vaut `PROPOSAL`/`SYN`, `admissible` est vrai, l'action est
  `P11` ou `CARRIAGE_X` et les poses `B_T_P` / `B_T_P_star` sont réellement
  présentes (`poses_available`).
- `HOLD`, `REJECTED` et `DONE` ne produisent **jamais** de mouvement ;
  `plan_ready` vaut `false` et `build_wf2_payload` lève une erreur.
- Un HOLD reste un résultat valide : sa raison est conservée dans
  `measurement.reason` et `measurement.plan.reason`, pour l'afficher dans le
  twin.
- `current_position` et `target_position` sont les poses absolues de la
  plateforme P11 dans le repère B, en mm et degrés.
- `proposed_movement` vient des deltas M4 :
  - `P11` : `delta_t_B_m` (m → mm) et `delta_R_B` (euler → degrés) ;
  - `CARRIAGE_X` : `target.delta_X_B_m` (m → mm) sur X uniquement.
- `servo_deltas` (`S0`…`S5`) et `servo_horn_delta_deg` viennent de
  `command.target.horn_delta_deg_by_servo`. Pour `CARRIAGE_X`, ils restent
  vides : aucun mouvement P11 n'est encore proposé.
- `steps` est vide : la maquette n'anime pas un plan réel comme un plan de
  simulation.

## 4. Utilisation (aperçu, sans session)

Depuis la racine du workspace :

```bash
# Dernier run sous orthoalign_p09/runs
PYTHONPATH=src/orthoalign_core python3 -m orthoalign_core.measurement_bridge --latest

# Run précis, sortie JSON complète
PYTHONPATH=src/orthoalign_core python3 -m orthoalign_core.measurement_bridge \
  --run-dir orthoalign_p09/runs/<id> --json

# Payload WF2 prêt (refusé si le plan n'est pas prêt)
PYTHONPATH=src/orthoalign_core python3 -m orthoalign_core.measurement_bridge \
  --run-dir orthoalign_p09/runs/<id> --wf2 --json
```

Via l'API du gateway :

```bash
curl http://localhost:8000/api/real/measurement
curl 'http://localhost:8000/api/real/measurement?run_dir=orthoalign_p09/runs/<id>'
```

La réponse est `{"ok": true, "measurement": …}`. Aucun webhook n'est appelé
et aucune session n'est modifiée. Le bouton **Aperçu mesure réelle** du panneau
Workflows affiche les mêmes champs dans le twin (lecture seule).

## 5. Ce qui n'est pas encore branché

- **Acquisition réelle** : le pont lit un run déjà produit. Le lancement
  `./run_pipeline.sh --live --yolo` exige les deux caméras calibrées et
  `calibration/capture.json`.
- **Mode réel dans l'interface** : le twin conserve ses modes Simulation et
  Démo. Un plan réel a déjà le format d'affichage attendu (poses absolues,
  source, action, raison, servos) mais le démarrage d'une session réelle et
  l'exécution ESP32 restent à raccorder.
- **Servos** : `physical_emission_allowed` reste `false` tant que la course S7,
  l'ordre des canaux, les limites de collision et l'enveloppe de mouvement ne
  sont pas qualifiés.
- **Webhooks** : le payload WF2 est construit et testé, mais F-Automation doit
  avoir des workflows actifs pour le recevoir.

## 6. Environnement vérifié

- `build/refine` fonctionne avec GLFW extrait dans `~/.local/glfw` ; le
  `run_pipeline.sh` ajoute ce chemin et le NumPy 1.26 de `.pydeps`.
- Un run de démonstration `./run_pipeline.sh --example demo` a abouti à un
  HOLD attendu (M3/M3T/M4 exécutés, aucune émission).
- Le modèle actif est `weights/best.pt` (le dépôt impose un seul poids à la
  fois ; les exports ONNX de D restent optionnels).
- La machine de développement a OpenCV 5.1 (hors bornes `requirements.txt`) :
  deux tests synthétiques d'ambiguïté M2 échouent avec cette version et
  passent avec OpenCV 4.6. Pour la calibration réelle, utiliser OpenCV
  4.10–4.12 comme demandé par le projet.

## 7. Ce qui reste à faire après la calibration

1. Lancer `tools/check_readiness.py` jusqu'à ce que la partie vision soit verte.
2. Capturer une paire réelle et lancer `./run_pipeline.sh --live --yolo`.
3. Vérifier le run avec le pont (`--json`), puis brancher le mode réel dans le
   gateway/twin et l'exécution des servos.
4. Qualifier le mouvement (S7, collisions, enveloppe) avant toute émission.
