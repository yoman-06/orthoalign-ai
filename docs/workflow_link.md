# Liaison Digital Twin <-> Workflows (WF1)

## Ce qui se passe quand on clique Start

```
Digital Twin (bouton Start)
   -> ROS topic /ortho/start_request  (via rosbridge, aucun HTTP cote twin)
      -> gateway (noeud ROS, detient les URLs des webhooks)
         1. POST WF1  SESSION_STARTED {event_type, source, timestamp, device_id}
            (entree du PDF "input workflow")
         2. recoit la sortie {session_id, session_status, validation_status...}
            (sortie du PDF "workflow output")
         3. publie la reponse sur /ortho/workflow_response -> le twin affiche
            les statuts de session et d'acquisition recus de Hafsa
         4. cree le goal d'alignement avec ce session_id
         5. publie /ortho/button START quand le noeud est en WAIT_START
```

L'entree envoyee correspond exactement a `Event 1 — SESSION_STARTED` du PDF
(`event_type`, `source`, `timestamp`, `device_id`) ; la sortie attendue est
`Session Started To Digital Twin`. `session_id` vient de la reponse : il n'est
plus invente par le twin.

## Affichage dans le digital twin

Les cartes **SESSION STATUS** et **ACQUISITION STATUS** du twin n'affichent que
les valeurs reçues des workflows Hafsa (réponses HTTP ou callbacks WF1), via
`/ortho/workflow_response`. Le fallback local du gateway (`local_fallback`,
`/ortho/workflow_session`) et le compteur local de frames ne sont plus utilisés
pour remplir ces deux popups : sans réponse de Hafsa, les cartes restent à
`—` et les popups indiquent qu'aucune donnée n'a été reçue.

## Comment recevoir la sortie de Hafsa

Deux mecanismes, selon ce que son workflow sait faire.

### A. Reponse synchrone (le plus simple, aucune adresse a donner)

Le gateway POSTe l'entree sur son URL ; son workflow renvoie la sortie dans le
corps de la reponse HTTP. C'est ce que fait deja le gateway : il lit la reponse
et passe le `session_id` au reste du systeme. **Rien a exposer.**

Valable si son outil a un noeud du type "Respond to Webhook". A lui demander.

### B. Rappel (callback) : son workflow POSTe vers nous

Le gateway expose deja l'endpoint d'ecoute :

    POST http://<adresse-nous>:8000/api/webhook/wf1

Ce qu'on lui donne : une URL publique + "POST, JSON, la sortie du PDF".
Reponse : `{"received": true, "wf": "wf1"}`.

Notre adresse : le gateway tourne dans WSL, sur `localhost:8000` — **pas
joignable depuis l'exterieur** (NAT). Il faut une adresse publique :

| Solution | Adresse pour Hafsa |
|---|---|
| Tunnel (dev/demo) `cloudflared tunnel --url http://localhost:8000` | `https://xxxx.trycloudflare.com/api/webhook/wf1` |
| Reseau du labo (meme LAN) | `http://<IP-Windows>:8000/api/webhook/wf1` (+ redirection vers WSL) |
| Serveur public | `https://<domaine>/api/webhook/wf1` |

Une URL, pas une IP : le tunnel gratuit suffit pour la demo. Suffixes exprimes
par endpoint : `/api/webhook/wf1`, `/wf2`, `/wf3`, `/wf4`.

## Mettre le simulateur pour developper sans Hafsa

    python3 tools/wf_sim.py --port 8765
    ros2 run orthoalign_core gateway --ros-args \
        -p webhook_wf1:=http://localhost:8765/webhook/wf1

Simuler le mode rappel :

    python3 tools/wf_sim.py --port 8765 --callback http://localhost:8000/api/webhook/wf1

## Verifie

- [x] entree WF1 conforme au PDF
- [x] sortie capturee, `session_id` et statuts WF1 publies sur `/ortho/workflow_response`
- [x] mode rappel (`POST /api/webhook/wf1`) recu et publie sur
      `/ortho/workflow_response`
- [x] `GET /api/webhook/last` renvoie la derniere reponse
- [x] ACQUISITION_STARTED : envoye quand la camera du twin demarre (bouton Focus ecran)
  ou au premier frame ROS si une session est deja ouverte
- [x] ACQUISITION_UPDATED : periodique (2 s) depuis le compteur de frames du twin
- [x] SESSION_COMPLETED : bouton Stop (source physical_button)
- [x] ACQUISITION_ERROR / ACQUISITION_RESUMED : surveillance du flux (3 s sans frame)
- [x] WF2 entrant : plan (Human Validation) et decision humaine (VALIDATE/REJECT/CANCEL)
- [x] WF3 FINAL_MEASUREMENTS et WF4 FINAL_CORRECTION_COMPLETED (deja en place)
