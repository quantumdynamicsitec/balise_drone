# Protocole de communication entre les deux drones et la station sol (version 3)

Ce document décrit comment le drone de détection (drone 1), le drone de largage (drone 2) et la station sol échangent le plan de largage. Il accompagne le code du dossier : `lib/` (trames, plan, signature, réseau maillé, pont MAVLink), `src/` (firmware ESP32), `tools/` (planificateur et outils PC) et `test/`.

## Ce qui a changé dans la version 3 : alignement sur le dépôt Cohendrone

Le dépôt GitHub de l'équipe (Cohendrone) fixe déjà le contrat de la liaison entre les deux drones : messages MAVLink TUNNEL (`interfaces/mavlink/tunnel_payloads.md`, ADR-0006, ADR-0017, ADR-0089), un `DROP_PLAN` de 114 octets calculé par le SCOUT (le drone 1), réémis par l'application toutes les 2 s puis rappelé toutes les 10 s. La version 3 ajoute donc un **profil TUNNEL**, qui est maintenant celui par défaut du firmware : les ESP32 deviennent le tuyau radio sous `MavlinkTunnelPort`, sans que le code du dépôt change. L'ancien profil à lignes de texte et plan signé HMAC reste disponible pour le banc (`-DCOMPANION_LINE`). Voir la section « Profil TUNNEL ».

## Ce qui a changé depuis la version 1

La version 1 envoyait une simple alerte (position du feu) et le drone 2 calculait lui-même sa trajectoire. Ici, le calcul se fait en vol sur le drone 1 : le Jetson Orin Nano repère le feu, calcule les points que le drone 2 doit suivre (approche, point de largage, sortie) à partir du vent et des vitesses, puis envoie ce plan au drone 2 par radio. La station sol ne peut pas influencer le vol, ce qui est la règle du concours.

Deux modes existent dans le code. Le mode automatique est celui du concours et celui qui est compilé par défaut. Le mode validé, où un opérateur relit et valide le plan dans Mission Planner « comme avec un Canadair », reste disponible pour une démonstration, mais il doit être désactivé pour le concours.

## Vue d'ensemble (mode automatique)

```mermaid
sequenceDiagram
    participant J as Jetson (drone 1)
    participant D1 as ESP32 détecteur
    participant D2 as ESP32 largueur
    participant S as Station sol (écoute)
    J->>J: position du feu, vent, calcul des points
    J->>D1: PLAN,4,0,lat,lon,alt,1,...
    D1->>D2: fragments du plan
    D2-->>D1: accusé cumulatif + nonce (défi)
    D1->>D2: AUTH signé (HMAC lié au plan et au nonce)
    D2-->>D1: ACK de l'autorisation
    D2->>D2: vérifie la signature, exécute la mission
    D1->>J: OK,id
    Note over S: entend les fragments et l'ACK :<br/>affiche le plan dans Mission Planner,<br/>sans pouvoir valider, modifier ni annuler
```

Ce schéma a été écrit en Mermaid (texte), il s'affiche dans tout lecteur Markdown qui le gère.

Le drone 2 n'exécute rien tant qu'il n'a pas reçu un plan complet, puis une autorisation dont la signature est valable pour ce plan exact et pour son nonce du moment. La condition de blocage du cahier des charges (« pas de largage sans autorisation authentifiée ») est donc conservée ; ce qui change, c'est l'émetteur : le drone 1 en mode automatique, la station sol en mode validé.

## Le calcul du plan (Jetson)

Le script `tools/approach_planner.py` ne dépend que de Python. Il prend la position du feu, la direction d'où vient le vent et sa vitesse, la vitesse air de l'avion et la hauteur de largage, et renvoie quatre points : un waypoint d'entrée à 260 m avant le point de largage, le point de largage, un waypoint de sortie à 120 m après l'impact, et le point d'impact (distances du dépôt, `ParametresLargage`).

Ce script est le planificateur de banc de ce projet. Celui de l'équipe, `planifier_largage` (`src/uav_mission/plan_largage.py` du dépôt), est le seul qui choisisse l'axe de passe, tienne compte du rayon de virage et **refuse un plan qui sort de la zone de vol** ; celui-ci ne connaît pas la zone. Sur le Jetson, c'est `planifier_largage` qui doit tourner, et ce script ne sert qu'à essayer la radio sans lui.

Le modèle est volontairement simple. L'avion arrive face au vent, donc sa vitesse sol est sa vitesse air moins le vent. L'eau part avec cette vitesse et tombe pendant sqrt(2h/g) secondes, sans traînée par défaut. Le point de largage est reculé de cette distance par rapport au feu. Par exemple, 30 m de hauteur et 18 m/s sans vent donnent environ 45 m d'avance. Le paramètre `--drag` (de 0 à 1) permet de rapprocher le comportement d'une chute freinée par l'air ; sa valeur réelle ne peut venir que d'essais de largage, elle n'est pas calibrée. Le calcul suppose un terrain plan et un petit secteur (quelques kilomètres) ; il refuse les cas où le vent de face laisse moins de 5 m/s de vitesse sol.

Exemple, et envoi direct à l'ESP32 branchée en série :

    python tools/approach_planner.py --fire 48.8160 2.1200 --wind-from 250 --wind 6 --airspeed 18 --height 30
    python tools/approach_planner.py --fire 48.8160 2.1200 --wind-from 250 --wind 6 --serial /dev/ttyUSB0

Les 400 m des versions 1 et 2 sortaient largement d'une zone de 50 sur 100 m : c'était une erreur, corrigée ici.

## Liaison Jetson vers ESP32 du détecteur (profil à lignes de texte, `-DCOMPANION_LINE`)

Lignes de texte terminées par un saut de ligne, 115200 bauds, par USB ou par l'UART matériel (compiler avec `-DJETSON_ON_UART1`, niveaux 3,3 V).

- Jetson vers ESP32 : `PLAN,<n>,<genre>,<lat_deg>,<lon_deg>,<alt_m>,...` avec quatre champs par point (2 à 12 points). Le genre vaut 0 pour un waypoint, 1 pour le largage, 2 pour l'impact. Les altitudes sont en mètres au-dessus du point de décollage. Il faut exactement un largage et un impact. Une ligne `ABORT` annule le plan en cours.
- ESP32 vers Jetson : `DELIVERED,<id>` quand le drone 2 a reçu tout le plan, `OK,<id>` quand il a accepté l'autorisation (la mission est lancée), `FAIL,<id>` après huit essais sans réponse, `ERR,<raison>` pour une ligne refusée, `LINK,<noeud>,<0|1>` pour l'état des liens, `ABORT,<id>`.
- Les lignes qui commencent par `# ` sont du débogage, à ignorer côté Jetson.

L'identifiant du plan est attribué par l'ESP32, avec un départ aléatoire à chaque démarrage pour qu'un redémarrage ne réutilise pas un ancien identifiant.

## Profil TUNNEL (par défaut) : le contrat du dépôt Cohendrone

Le calculateur compagnon (Jetson) parle MAVLink v2 à l'ESP32 par un UART matériel (`Serial1`, 115200 bauds, broches `JETSON_RX_PIN` et `JETSON_TX_PIN` de `src/config.h` ; 16 et 17 sur un ESP32 classique, 5 et 6 sur la Heltec V3). Ce port ne porte que du MAVLink : les messages de diagnostic restent sur l'USB. Côté Python, c'est `uav_comms.mavlink_link.MavlinkTunnelPort("COMx")` du dépôt, tel quel.

Ce que fait le pont (`lib/mesh_core/tunnel_bridge.c`) :

- Il prend chaque message TUNNEL (id 385) venu du Jetson et l'envoie par le réseau maillé à l'autre drone, dans une trame radio de type TUNNEL (un seul message par trame, 123 octets pour un `DROP_PLAN`). Il ne réémet rien et ne retient rien : les réémissions (2 s, puis rappel toutes les 10 s), les doublons (`plan_id`), la péremption et les refus motivés (`PLAN_REPORT`) restent ceux de l'application, comme l'impose le dépôt (« la radio n'est pas fiable, donc l'application l'est »).
- Il n'accepte que les `payload_type` du contrat, avec la taille exacte du contrat : 32768 `FIRE_TARGET` (34 octets), 32769 (10), 32770 (26), 32771 (26), 32774 `PLAN_REPORT` (50), 32775 `DROP_PLAN` (114), 32776 `PLAN_DECISION` (19). 32772 et 32773, retirés par l'ADR-0088 et gelés, sont refusés. Un test compare cette table aux tailles réellement produites par le code du dépôt, pour qu'elles ne divergent pas en silence.
- Il vérifie l'émetteur radio réel de chaque trame, ce que le dépôt prévoit mais ne peut pas faire sur un lien sans identité (« le TANKER n'accepte `DROP_PLAN` que du SCOUT ») : le largueur ne remet à son Jetson que des messages venus du détecteur, jamais un plan seulement proposé (`etat` = `PROPOSE`), et seulement une annulation en `PLAN_DECISION`. Le détecteur ne remet que ce que le largueur a le droit d'émettre.
- Mode automatique : la station sol ne peut rien émettre ni faire accepter (`PLAN_DECISION` refusé à l'émission comme à la réception). En mode validé, une décision du sol n'est transmise qu'au détecteur, jamais au largueur, et le détecteur ne relaie au largueur qu'une annulation. Une proposition (`DROP_PLAN` à l'état `PROPOSE`) part vers le sol, pas vers le largueur.
- Il envoie au Jetson, une fois par seconde tant que l'autre drone est joignable, un HEARTBEAT MAVLink portant le numéro de système du pair (1 pour le SCOUT, 2 pour le TANKER). `MavlinkTunnelPort` attend ce heartbeat à la connexion, et sa disparition signale une coupure. C'est un heartbeat d'ordinateur de bord, pas d'autopilote : pymavlink ne s'y « verrouille » donc pas, `target_system` reste à 0 (diffusion), ce qui convient pour TUNNEL.
- La station sol recopie sur son port les échanges qu'elle observe, en messages TUNNEL au format « copie sol » du dépôt (numéro de système de l'émetteur), à titre d'affichage seulement.

Ce profil n'utilise pas le plan fragmenté ni l'autorisation signée HMAC du profil à lignes de texte : le verrou est celui du dépôt (liste blanche, contrôle de l'émetteur, un plan proposé n'est jamais un ordre, plan périmé ou rejoué refusé par le Tanker). Il n'y a pas de signature des trames : un nœud radio qui se ferait passer pour le détecteur serait cru. Si l'équipe le veut, la signature peut être ajoutée au pont sans changer le Python ; ce n'est pas fait.

Deux limites à connaître. Le heartbeat du pair ne reflète que la liaison directe : si elle est coupée et que seul le relais par la station sol porte encore les trames, le Jetson cesse de voir le heartbeat alors que les ordres passent encore. Et sur LoRa, une trame `DROP_PLAN` dure 205 ms en l'air à SF7 / 125 kHz (calcul d'après la formule du constructeur, à mesurer) : l'hypothèse H6 du dépôt (latence inférieure à 200 ms) n'est donc tenue en LoRa SF7 que pour les trames plus courtes (heartbeat 41 ms, `PLAN_DECISION` 67 ms, `PLAN_REPORT` 113 ms) ; en ESP-NOW elle l'est largement. Le temps d'émission est compté par le limiteur du firmware sur une heure glissante (10 % = 360 s par nœud). Les heartbeats à une trame par seconde pèsent déjà 4,1 % ; le scénario du dépôt (2 s pendant une minute, puis rappel toutes les 10 s) reste à 6,3 % pour le détecteur, 5,2 % pour le largueur et 7,4 % pour la station sol, heartbeats compris. Une réémission permanente toutes les 2 s dépasserait la limite : le limiteur refuserait des émissions, et c'est l'application qui renverrait.

Banc d'essai avec le code du dépôt, sans Jetson : `tools/tunnel_bench.py` (`send-plan` sur l'ESP32 détecteur, `listen --accept` sur le largueur) construit un `DropPlan` avec les classes du dépôt, l'envoie et attend le `PLAN_REPORT`.

## Réseau maillé

Les trois nœuds ont un numéro : 1 détecteur, 2 largueur, 3 station sol. Chacun annonce sa présence par un heartbeat par seconde, et un lien est tenu pour perdu après 5 s de silence. Toute autre trame est relayée une fois par les nœuds qui n'en sont pas la destination, après un délai aléatoire de 20 à 80 ms contre les collisions, avec une mémoire des trames déjà vues pour éviter les boucles. Le plan est découpé en fragments de deux points au plus, acquittés par un masque cumulatif, et les fragments manquants sont renvoyés toutes les 1,5 s, huit fois au plus.

Format de trame, tous les nombres en petit-boutiste : octet de synchronisation 0xA5 ; version (4 bits) et type (4 bits) ; numéro de séquence ; source (4 bits) et destination (4 bits) ; longueur de la charge utile ; charge utile ; CRC-16/CCITT-FALSE. Les types sont : 0 heartbeat, 1 alerte (réservé, plus utilisé), 2 accusé, 3 autorisation, 4 annulation, 5 fragment de plan, 6 accusé de plan avec nonce. Une trame de plan fait 34 octets au plus.

Durées d'émission calculées avec la formule du constructeur en SF7 / 125 kHz : environ 41 ms pour un heartbeat, 77 ms pour un fragment de deux points, 62 ms pour l'autorisation. Un plan de quatre points tient en quelques centaines de millisecondes d'émission, le reste du temps d'émission étant surtout les heartbeats (environ 4 % pour chaque nœud). Ces chiffres sont des calculs, pas des mesures.

## Verrou de sécurité avant le largage

Il n'y a pas d'adversaire dans ce projet : c'est un système de secours. Le verrou ci-dessous sert uniquement à éviter qu'une erreur ou une confusion déclenche un largage au mauvais endroit ou au mauvais moment (paquet corrompu, plan reçu à moitié, message ancien arrivé en retard, message destiné à un autre appareil, ou autre émetteur radio sur la même fréquence).

Le drone 2 génère un nombre aléatoire (nonce) quand il a reçu un plan complet. Le drone 1 lui renvoie une autorisation qui contient ce nombre et une somme de contrôle HMAC-SHA256 tronquée à 8 octets, calculée sur l'identifiant du plan, la décision, le nonce et une empreinte du plan tel que le drone 2 l'a reçu. Le drone 2 ne lance la mission que si tout concorde. Conséquences, vérifiées en simulation : l'autorisation ne vaut que pour le plan exact que le drone 2 a en mémoire (un fragment abîmé fait tout refuser), une seule fois, et pendant 120 s au plus.

En mode automatique, le drone 2 ne prend un plan et une autorisation que du drone 1. La station sol n'a aucun rôle de commande : elle écoute et affiche, comme l'impose le règlement du concours. Tant qu'une mission est en cours, un autre plan est ignoré ; le drone 2 redevient disponible quand le programme appelle `mesh_mission_done` à la fin de la mission (en banc d'essai : commande `done` sur le port USB).

Points à connaître, sans lien avec une menace : les trames ne sont pas chiffrées, ce qui n'a pas d'importance ici puisque rien de secret n'y circule. La clé partagée de `src/secrets.h` est un exemple ; la remplacer (`python tools/gen_key.py`) évite simplement que deux équipes qui utiliseraient le même code se parlent par erreur. L'annulation n'est pas signée, car elle va dans le sens de la sécurité. Une signature de 8 octets est un compromis de taille de trame.

## Station sol et Mission Planner

L'ESP32 de la station sol se présente à Mission Planner comme un véhicule MAVLink à voilure fixe (système 3), par son port COM à 115200 bauds. Connecter Mission Planner à ce port, sans autre programme ouvert dessus (Arduino, moniteur série).

En mode automatique, le plan du drone 1 apparaît quand on lit les points du véhicule (Plan de vol, « Lire les WPs »), avec un message d'état « Plan N en vol (lecture seule) ». « Écrire les WPs » et « Effacer » sont refusés par l'ESP32 (code MAV_MISSION_DENIED) : l'opérateur regarde sans agir. Les points affichés sont les waypoints, un servo (point de largage : servo 7, 2000 µs) et un repère d'impact représenté par un DO_SET_ROI.

En mode validé (`-DMODE_VALIDATED` sur les trois cartes), « Lire les WPs » affiche le plan à relire, « Écrire les WPs » après correction éventuelle le valide et déclenche l'envoi au drone 2, « Effacer » le rejette.

Pour tester sans Mission Planner : `python tools/gcs_check.py COM7` lit et affiche le plan, et avec `--validate` ou `--reject` en mode validé joue le rôle de l'opérateur. Cet outil a été essayé contre le code du serveur via un port série virtuel, pas avec une carte.

## Essai sur table avec des ESP32

Avec la clé changée, flasher trois cartes avec `esp32_detector`, `esp32_dropper` et `esp32_ground` (voir `platformio.ini`), toutes en mode automatique. Ouvrir le moniteur du largueur, lancer `tools/approach_planner.py ... --serial <port du détecteur>`, et regarder : `DELIVERED` puis `OK` côté détecteur, `PLAN`, `AUTHORIZED` et la liste `MISSION,...` côté largueur, et le plan dans Mission Planner côté sol. Avec seulement deux cartes, le détecteur et le largueur suffisent pour la partie commande. Pour le profil TUNNEL (par défaut) : relier l'UART de chaque carte à un PC ou au Jetson par un adaptateur USB-série 3,3 V (croiser RX et TX, masse commune), puis lancer `python tools/tunnel_bench.py --repo-src <dossier src du dépôt> listen --port <port du largueur> --accept` et, sur l'autre carte, `... send-plan --port <port du détecteur> --fire 48.8160 2.1200 --wind-from 250 --wind 6`.

## Ce qui est testé, et ce qui ne l'est pas

Testé sur PC (`sh test/run_tests.sh`) : le format des trames, le limiteur d'émission, SHA-256 et HMAC contre des valeurs de référence, le plan et sa fragmentation, la lecture de la ligne envoyée par le Jetson (y compris la ligne produite par le planificateur), le planificateur, et une simulation du réseau complet avec 25 % de paquets perdus, des topologies avec relais, des autorisations erronées, périmées ou en double, un plan corrompu en route, une autorisation qui n'arrive jamais, une annulation, une mission en cours, et des commandes parasites venant de la station sol en mode automatique. Des défauts introduits volontairement dans le code (suppression d'un contrôle de source, d'annulation ou de mission en cours) sont bien détectés par ces tests. Le serveur MAVLink est comparé à pymavlink, une implémentation indépendante, y compris le refus en lecture seule.

Profil TUNNEL, testé sur PC : la politique d'émission et de réception (une trentaine de cas), l'acheminement de bout en bout sur le réseau simulé, le heartbeat du pair (présent, absent quand le pair disparaît, de retour ensuite), le bruit et les trames corrompues sur l'UART, 100 graines avec 30 % de pertes par saut et réémission applicative (100 sur 100 livrés, 1,3 envoi en moyenne), le même cas avec la liaison directe coupée et relais par la station sol (100 sur 100, 2,1 envois en moyenne, au pire 8), et surtout le code Python du dépôt : `MavlinkTunnelPort` et les messages `DropPlan`, `PlanReport`, `FireTarget`, `TargetAck`, `DropIntent`, `DropReport`, `PlanDecision` écrivent et lisent sur deux ports série virtuels branchés sur le banc, et ressortent identiques octet pour octet. Des défauts introduits volontairement dans le pont (source non vérifiée, décision du sol acceptée en mode automatique, proposition acceptée, types retirés acceptés, heartbeat absent ou permanent) sont tous détectés.

Pas testé non plus : le plugin Mission Planner du dépôt avec les copies que recopie la station sol ESP32 ; la machine à états `Scout`/`Tanker` du dépôt branchée sur ce pont (seuls les messages et le port le sont) ; le routage de l'UART du Jetson et l'attente du heartbeat sur le vrai matériel.

Pas testé : Mission Planner lui-même (le comportement exact de l'affichage du point d'impact, de la lecture de paramètres avec un pilote automatique générique et de la détection du point « home » à l'écriture repose sur ma connaissance du protocole, pas sur un essai) ; aucune carte ESP32 réelle ; la compilation avec PlatformIO (le firmware a seulement été compilé avec des bouchons, pour les versions 2 et 3 d'Arduino-ESP32 et pour les deux radios) ; la portée, notamment d'ESP-NOW à 200 à 500 m avec des antennes de carte, qui n'est pas garantie et pour laquelle la liaison LoRa reste la référence ; les chiffres de la réglementation européenne (10 % de temps d'émission, 500 mW sur 869,4 à 869,65 MHz), cités de mémoire et à vérifier avant tout vol.

Reste à faire : le raccordement à l'ArduPilot du drone 2 (le point d'accroche est `executeMission` dans `src/main.cpp` : envoi de la mission en MAVLink par la liaison série, passage en AUTO, et appel de `mesh_mission_done` en fin de mission), le calibrage de la chute de l'eau, l'essai de portée à 200 puis 500 m, et la décision en équipe de ce que fait le drone 2 si le lien disparaît pendant une mission.

## Simulation visuelle

La page `tools/simulation_mission.html` (avec `tools/simulation_mission.js`, dans le même dossier) se lance par un double-clic dans n'importe quel navigateur, sans internet. Elle rejoue la mission en mode automatique : détection, calcul du plan, échange radio avec pertes réglables, vol du drone 2 et largage. C'est une réécriture en JavaScript de la logique pour l'affichage ; le code C et le firmware sont vérifiés par `test/run_tests.sh`.

Un cas que la simulation montre avec 60 % de pertes : le drone 2 peut accepter l'autorisation alors que tous ses accusés se perdent. Le drone 1 conclut alors à un échec (`FAIL`) alors que la mission est partie. Le Jetson doit donc traiter `FAIL` comme « état incertain » et non comme « le drone 2 n'a rien fait ».

## Lancer les tests sur PC

Avec gcc, g++ et python3, depuis le dossier du projet :

    sh test/run_tests.sh

Pour que le test du code Python du dépôt tourne, donner son dossier `src` : `COHENDRONE_SRC=<chemin>/Cohendrone-main/src sh test/run_tests.sh` (le dépôt est aussi cherché à côté du projet ; sans lui, ce test est ignoré).

Le test du pont MAVLink demande `pip install pymavlink` ; sans lui, il est simplement ignoré. Les fichiers de la version 1 qui ne servent plus sont rangés dans `_to_delete/` et peuvent être supprimés.

## Largueur sans calculateur compagnon : profil FC_DIRECT (lot L5)

Décision A-12 d'`architecture_drones` : le drone 2 n'a pas de calculateur compagnon ; la carte LoRa est branchée directement sur le port série de l'ArduPlane (SERIAL4, MAVLink 2, 115200 bauds). Pour l'essayer : `pio run -e heltec_dropper_fc -t upload` après avoir renseigné `ZONE_LAT_E7`, `ZONE_LON_E7`, `ZONE_RADIUS_M` dans `src/config.h` ou en `build_flags`.

Ce que fait `lib/mesh_core/fc_direct.c`, à la place du TANKER applicatif du dépôt :
- Il décode le DROP_PLAN de 114 octets (`drop_plan.c`, CRC-16/CCITT vérifié) et le refuse s'il est seulement proposé, rejoué (identifiant non croissant), périmé, daté du futur de plus de 2 s, hors de la zone de vol, ou au-dessus du plafond de hauteur (30 m par défaut). Zone non renseignée ou heure commune absente : tout est refusé.
- Il convertit le plan en mission et l'envoie à l'autopilote par le protocole de mission MAVLink (`mission_client.c` : MISSION_COUNT, MISSION_REQUEST_INT, MISSION_ITEM_INT, MISSION_ACK, avec renvoi du COUNT jusqu'à 3 fois). Contenu : élément 0 = départ, un NAV_WAYPOINT par point de vol, au point de largage NAV_WAYPOINT puis DO_SET_SERVO (trappe ouverte), après la sortie DO_SET_SERVO (fermée) puis RTL. Le point d'impact n'est pas volé.
- Il répond au détecteur par un PLAN_REPORT (50 octets, CRC) : accepté une fois l'autopilote d'accord, ou refusé avec la raison du contrat (PERIME, REJOUE, FUTUR, DEJA_ENGAGE, PLAN_IMPOSSIBLE, PAS_UN_ORDRE). Une réémission de l'ordre déjà accepté reçoit la même réponse, sans renvoyer la mission.
- Il ne renvoie aucun HEARTBEAT du pair à l'autopilote.

Écarts avec le dépôt, à faire accepter : (1) pas d'affinage de la solution de largage en finale avec la vitesse et la hauteur mesurées (ADR-0013) : la trappe s'ouvre au franchissement du point de largage calculé par le détecteur ; (2) heure commune = temps UTC de l'autopilote (SYSTEM_TIME, GPS), alors que le dépôt utilise `time_boot_ms` en simulation : le détecteur devra dater `t_calcul_us` dans la même horloge ; (3) FIRE_TARGET et annulations (PLAN_DECISION) ne sont pas traités sur ce profil.

Non fait : passage automatique en AUTO (désactivé par défaut, `MISSION_START_AUTO`), essai contre un ArduPlane (simulateur ou réel) : le comportement de l'élément 0 et de DO_SET_SERVO à l'envoi sont à vérifier en simulateur. Tests : `test/test_drop_repo.py` (plans produits par le code Python du dépôt, trames décodées par pymavlink) et `test/test_fc_direct.c` (réseau maillé simulé, faux autopilote).

