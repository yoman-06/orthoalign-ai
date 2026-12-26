# Banc OA6 · sessions et automatisation

Le contrôleur live envoie les événements et reçoit les réponses. Chaque session est enregistrée dans un fichier JSONL séparé sous `logs/sessions/`, modifiable avec `ORTHO_SESSION_STORE`. L’ID de session sert de nom au fichier. Chaque ligne contient un événement envoyé ou une réponse reçue avec son horodatage. Les fichiers restent disponibles après redémarrage. Le Twin lit
ces réponses dans `/p09/status`. L'ancien gateway ROS doit rester arrêté.
Les PDF du Bureau décrivent les messages, sans donner les URL de destination.

## Déployer la modification locale

Sur un banc arrêté et sécurisé par l'opérateur, arrêter les anciens services
et tunnels. Le Twin du Bureau est déjà modifié. Depuis le dépôt backend WSL,
avec `ORTHO_JETSON_SSH` défini à la cible SSH réelle, copier le correctif.

```bash
scp deliverables/oa6-workflows-jetson-973e470.patch "$ORTHO_JETSON_SSH:/tmp/"
```

Dans le dépôt backend Jetson à la révision `973e470`, vérifier avant application.

```bash
git status --short
git rev-parse --short HEAD
git apply --check /tmp/oa6-workflows-jetson-973e470.patch &&
  git apply /tmp/oa6-workflows-jetson-973e470.patch
```

Conserver les réglages locaux dans `.env` à la racine de la Jetson.
Compléter les variables suivantes sans écraser les réglages du banc.

| Variable | Destination POST JSON |
| --- | --- |
| ORTHO_WEBHOOK_WF1 | Session et acquisition |
| ORTHO_WEBHOOK_WF2 | Human Validation |
| ORTHO_WEBHOOK_WF2_TWIN | Human Decision |
| ORTHO_WEBHOOK_WF3 | Final Measurements |
| ORTHO_WEBHOOK_WF4 | Final Correction Completed |

Une destination vide désactive cet envoi. Sans WF1, la session est locale
et les champs de retour restent vides. Le mode synthétique utilise uniquement
les variables `ORTHO_TEST_WEBHOOK_*` pour les envois. Configurer un jeton
privé `ORTHO_CALLBACK_TOKEN` sur la Jetson et faire envoyer l'en-tête
`Authorization: Bearer <jeton>` par les workflows avant exposition publique.
Sans jeton configuré, le port de rappel accepte les POST sans authentification.

## Liaison PC et Jetson

Avec la cible SSH configurée, le lanceur WSL `./RUN_BANC_PC.sh` démarre la
Jetson et le Twin sans armer. Il transmet le port `ORTHO_CALLBACK_PORT`
(8000 par défaut, même valeur sur les deux machines) via le lanceur du Twin.
Si la Jetson a son propre terminal, lancer `bash START_JETSON.sh`
puis `ORTHO_TRANSPORT=ssh bash START_DGX.sh` depuis le dossier de l'application
Twin avec la variable exportée `ORTHO_JETSON_SSH`.

Avec un tunnel manuel existant pour 5000, 8765 et 9090, ajouter uniquement
la redirection manquante dans un terminal WSL séparé.

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8000:127.0.0.1:8000 "$ORTHO_JETSON_SSH"
```

Vérifier que le port 8000 aboutit au service de rappel isolé. Un GET sur
`/api/webhook` doit donner 405 et un GET sur `/api/health` doit donner 404.
Ne jamais exposer les ports des commandes, caméras, Twin ou de la télémétrie.

```bash
ngrok http http://127.0.0.1:8000
```

Les cinq destinations et le callback public fournis sont dans
`config/workflows.env`, suivi par Git et chargé automatiquement au démarrage.
Le callback est `https://ivy-jackpot-sprang.ngrok-free.dev/api/webhook`. Le
nom de domaine ngrok doit être actif et son tunnel vers le port 8000 doit tourner.

Dans les workflows, envoyer les réponses par POST JSON vers
`https://<domaine-ngrok>/api/webhook`. Les variantes par workflow
`/api/webhook/wf1`, `/api/webhook/wf2`, `/api/webhook/wf2_twin`,
`/api/webhook/wf3` et `/api/webhook/wf4` sont également acceptées.
Un retour HTTP direct du webhook est aussi traité. Un jeton incorrect donne
403. Une réponse inconnue ou périmée donne 409. Les callbacks n'exécutent
aucune commande. Le tampon est en mémoire, sans nouvelle tentative automatique
en cas d'échec. Vérifier les retours avant de passer à la session suivante.

## Déroulement opérateur

1. **Démarrer la session** ouvre TOP (VIDEO-001) et SIDE (VIDEO-002).
   La source d'ouverture et de clôture est `digital_twin` pour le bouton logiciel.
   WF1 attribue le `session_id` dans SESSION_STARTED. Les événements suivants
   attendent cet identifiant. Vérifier INITIALIZED et les deux flux avant armement.
2. ACQUISITION_STARTED puis ACQUISITION_UPDATED toutes les trois secondes par
   flux. Une coupure déclenche ACQUISITION_ERROR. Le retour du flux pendant
   la session déclenche ACQUISITION_RESUMED avec l'error_id retourné par WF1.
   Une perte en phase armée peut verrouiller STOP. Aucun réarmement automatique.
3. L'opérateur vérifie le banc et confirme. **Armer** exécute des mouvements
   physiques, dont les autotests et le COMBO. **Simuler une fracture** commande
   aussi le banc réel en mode matériel, quelle que soit la vue sélectionnée.
4. Après mesure et vérification IK, WF2 reçoit la proposition. **Rejeter**
   envoie REJECT, refait les mesures et produit un nouveau plan sans mouvement.
   La cible reste celle du préréglage. **Annuler** clôt la
   session et envoie CANCEL si une décision est attendue.
5. **Valider** envoie VALIDATE et lance le retour contrôlé. Après le bilan,
   le contrôleur envoie FINAL_MEASUREMENTS, SESSION_COMPLETED, puis
   FINAL_CORRECTION_COMPLETED. La session logique se termine. Le banc reste
   armé et surveillé en phase NEAR. **STOP** verrouille le contrôleur et
   demande l'arrêt des caméras. Le couple peut persister. Respecter la procédure
   matérielle d'arrêt. Avant armement, en phase OFF au repos, STOP ou Annuler
   termine simplement la session. Le bouton Démarrer la session réapparaît.
   Après un arrêt en phase armée ou un défaut, une nouvelle session permet
   de consulter les caméras. La reprise des mouvements nécessite l'inspection
   du banc, la résolution du défaut et le redémarrage du service.

## Limite de mesure

Le Twin suit les consignes OA6. TOP et SIDE mesurent des écarts en pixels et
des angles projetés. Le calcul WF2 est la différence entre cible et consigne
courante dans le repère HOME. Pour WF3 et WF4 en mode matériel, le JSON contient
`coordinate_frame: oa6_home`, `commanded_position`, `image_residual` et
`actual_position: null`. La maquette ne fournit pas de mesure 6D calibrée
dans le repère monde. Un workflow qui exige six nombres dans ce champ doit
traiter explicitement la mesure absente ou recevoir une mesure calibrée.
Ne pas convertir une valeur absente en zéro. Seul le mode synthétique fournit
une pose simulée dans ce champ. Un retour RECALCULATION_REQUEST est affiché
pour examen humain et ne lance aucun mouvement.
