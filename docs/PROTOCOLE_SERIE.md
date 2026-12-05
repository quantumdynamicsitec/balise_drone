# Protocole série

Lignes JSON terminées par un saut de ligne, 115200 bauds, 8N1. Chaque commande reçoit une réponse `{"ok":true|false,...}` ; les événements asynchrones portent la clé `event` (`boot`, `sim_end`, `radio_test_end`). L'ouverture du port peut redémarrer la carte : attendre environ 2,5 s ou l'événement `boot` avant la première commande.

Commandes de lecture et de session : `hello` ou `status` (version, état, compteurs d'inhibition, `admin`, `sealed`, `password_set`) ; `heartbeat` (maintient la session de configuration, à envoyer toutes les 2 s ; sans battement depuis 5 s, l'émission est inhibée) ; `get_config`.

Configuration : `set_config` avec `key` et `value` (validé par le schéma et par le niveau d'accès ; `rf_enabled` et les clés inconnues sont refusés).

Accès administrateur (firmware 0.3) : `set_password` avec `password` (8 caractères au moins ; premier mot de passe libre, ensuite réservé à l'administrateur) ; `login` avec `password` (trois échecs bloquent 30 s) ; `logout` ; `seal` avec `state` valant `on` ou `off` (scellage des identifiants, administrateur) ; `journal` (20 dernières modifications : `key`, niveau, horodatage) ; `factory_reset` avec `confirm` valant `REINITIALISATION` (administrateur).

Émission : `enable_rf` avec `confirm` valant `EMISSION-REGLEMENTAIRE` (administrateur) ; ne doit jamais être envoyée pendant le développement ni les tests.

Essais sans émission réglementaire : `preview` (construit une trame à partir de valeurs données, sans l'émettre) ; `flight_sim` (rejoue la règle de cadence) ; `sim` et `sim_stop` (état injecté, radio inhibée, 60 s au plus) ; `radio_test` et `radio_test_stop` (réseau neutre `BALISE-TEST-XXXX`, canal 6, ouvert, 30 s au plus, sans élément 6A:5C:35) ; `odid_preview` (firmware 0.4 : construit sans émettre les messages Open Drone ID à partir des champs donnés, parmi ceux de `SCENE_NAMES` dans `app/balise_core/odid.py`, les champs absents prenant les valeurs par défaut ; répond `ok`, `emitted` toujours faux, puis en hexadécimal `basic`, `location`, `self`, `system`, `operator`, `pack`, `wifi` et `bt4` ; refuse avec `err` valant `valeur` (et `key`) ou `construction` ; ligne de 1536 octets au plus).

Le client Python (`app/balise_core/client.py`) valide chaque valeur avec le même schéma avant l'envoi et expose `set_password`, `login`, `logout`, `seal`, `journal` et `factory_reset`.

## Champs ajoutés par l'option `-DFC_LINK` (lot 3)
`status` ajoute `"fc_link"` (vrai si un HEARTBEAT valide du contrôleur de vol date de moins de 3 s) et `"fc_armed"` (vrai si de plus le contrôleur est armé). Ces champs n'apparaissent pas dans le firmware par défaut. Ils n'influent sur aucune décision d'émission (D-24). Lot 4 : `"fc_pos"` est vrai quand la position utilisée vient du contrôleur de vol (GNSS propre sans fix depuis plus de 2 s, D-25) ; la porte d'émission reste la même.

