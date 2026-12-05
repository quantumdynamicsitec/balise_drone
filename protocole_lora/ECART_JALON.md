# Le protocole radio face au dépôt Cohendrone : ce qui correspond, ce qui manque

Lu le 15 novembre 2026 dans l'archive `Cohendrone-main.zip` : `AGENTS.md`, `CHANTIERS.md`, `docs/07`, `docs/09`, `docs/10-roadmap.md`, ADR-0006, ADR-0017, ADR-0089, `interfaces/mavlink/tunnel_payloads.md`, et le code de `src/uav_comms/` et `src/uav_mission/plan_largage.py`.

Le dépôt n'a pas de jalon intitulé « électronique » ou « ESP32 ». Ce qui concerne la liaison est réparti entre l'ADR-0017 (liaison dédiée entre les deux calculateurs compagnons), l'ADR-0089 (le SCOUT calcule l'approche et envoie l'ordre au cargo), `docs/07` (messages, fiabilité, verrous), le chantier P (programme compagnon embarqué), le chantier O (carte de mission au sol), et les jalons M18, M19 (HIL) et M21 (station sol). J'ai comparé à l'ensemble. Si le jalon visé est un autre, c'est à préciser.

## Ce qui correspondait déjà

- Mode automatique de référence : SCOUT vers TANKER directement, copie au sol, le sol n'influence pas le vol (ADR-0089, `AGENTS.md`). Le mode validé du dépôt (pompier dans Mission Planner) correspond au mode validé de mon code, gardé pour démonstration.
- Liaison dédiée entre les deux calculateurs compagnons, sans passer par un autopilote, un UART du compagnon vers un module radio : c'est exactement le rôle des ESP32 (ADR-0017). Le module LoRa visé (E22, SX1262) est de la même famille que la Heltec V3.
- Calcul de l'approche sur le drone 1, en vol, par un programme et non une IA.
- Trames avec CRC, contrôle de l'émetteur, ordre refusé s'il n'est qu'une proposition.

## Ce qui ne correspondait pas, et ce qui a été fait

- **Format des messages.** Le dépôt transporte ses messages en MAVLink TUNNEL (`DROP_PLAN` de 114 octets, `PLAN_REPORT`, etc.) lus et écrits par `MavlinkTunnelPort`. Mon protocole avait ses propres trames et un Jetson parlant par lignes de texte. Fait : profil TUNNEL, maintenant par défaut, où les ESP32 sont le tuyau radio sous `MavlinkTunnelPort`, sans toucher au code du dépôt. Vérifié avec les vraies classes du dépôt : tous les messages ressortent identiques octet pour octet, avec pertes, relais par la station sol, et avec les contrôles du contrat (voir `test/test_tunnel_repo.py`).
- **Fiabilité.** Le dépôt veut que la liaison soit un tuyau et que l'application réémette (2 s, rappel toutes les 10 s). Mon réseau fragmentait et réémettait lui-même, ce qui est conservé dans l'ancien profil seulement. Le profil TUNNEL ne réémet rien.
- **Contrôle de l'émetteur.** Le dépôt demande que le TANKER n'accepte `DROP_PLAN` que du SCOUT et ignore tout `PLAN_DECISION` qui ne soit pas une annulation. Sur un lien sans identité, seul l'ESP32 connaît l'émetteur réel : le pont le vérifie (types du contrat uniquement, tailles exactes, 32772 et 32773 refusés, aucun ordre venant du sol en mode automatique).
- **Heartbeat.** `MavlinkTunnelPort` attend un HEARTBEAT du correspondant : le pont fournit celui du pair (sysid 1 ou 2) tant qu'il est joignable.
- **Distances du planificateur de banc.** Mon planificateur utilisait 400 m avant et après, alors que la zone de l'épreuve est de 50 sur 100 m et que le dépôt prend 260 m et 120 m. Corrigé, et il est maintenant dit clairement que `planifier_largage` du dépôt est le planificateur de référence (il choisit l'axe, tient compte du rayon de virage et refuse un plan qui sort de la zone) ; le mien n'a ni zone ni rayon de virage.
- **Brochage.** Les broches du port compagnon (5 et 6) conviennent à la Heltec V3 mais pas à un ESP32 classique (GPIO6 est relié à la flash) : 16 et 17 sur ESP32 classique.
- **Tampon de réception.** Une émission LoRa bloque la boucle jusqu'à 205 ms ; le tampon série du compagnon est agrandi à 1 Ko pour ne rien perdre pendant ce temps.

## Ce qui reste hors de ce que j'ai fait

- **Le programme compagnon embarqué (chantier P).** Il lit l'autopilote, fait tourner `Scout` ou `Tanker`, parle par `MavlinkTunnelPort`, commande l'autopilote et recopie vers le sol. Il n'existe pas encore dans le dépôt. La liaison est prête à le recevoir ; `tools/tunnel_bench.py` montre comment l'utiliser et permet d'essayer le lien sans lui.
- **Les deux machines à états du dépôt branchées sur le pont.** Seuls le port et les messages ont été testés, pas `Scout` et `Tanker`.
- **Horloge commune.** `DROP_PLAN` porte l'heure de calcul, et le TANKER refuse un ordre périmé ou daté du futur. La liaison ne synchronise aucune horloge : les deux compagnons doivent prendre l'heure GPS, sinon un plan valide sera refusé.
- **Armement explicite du largage** (`docs/07`, verrou n° 3) : état `DROP_ARMED`, interrupteur radio ou commande GCS. Ce n'est pas le rôle de la liaison ; il reste à faire côté autopilote ou compagnon.
- **Signature des trames.** Le dépôt ne signe pas ses trames (CRC seulement) et le profil TUNNEL non plus : un nœud radio qui se ferait passer pour le détecteur serait cru. La signature peut être ajoutée au pont sans changer le Python ; ce n'est pas demandé par le dépôt, donc pas fait.
- **Mission Planner.** Le dépôt a son plugin, qui lit les copies TUNNEL de la télémétrie des drones (mLRS, ADR-0082). Mon nœud sol qui joue un faux véhicule MAVLink n'est pas prévu par le dépôt : il est utile pour une démonstration et pour le relais, mais n'est pas nécessaire au mode automatique de référence. Les copies TUNNEL recopiées par mon nœud sol n'ont pas été essayées avec le plugin du dépôt.
- **Maillage.** L'ADR-0017 écrit qu'un point à point suffit pour deux appareils. Le relais par la station sol est donc un plus, pas une exigence du dépôt ; il est testé et peut rester.

## Chiffres de la liaison face aux hypothèses du dépôt

- H6 (latence inférieure à 200 ms, pertes inférieures à 10 %) : en ESP-NOW, largement tenue en simulation. En LoRa à SF7 et 125 kHz, une trame `DROP_PLAN` dure 205 ms en l'air (calcul, à mesurer) : H6 n'est tenue que pour les trames plus courtes (heartbeat 41 ms, `PLAN_DECISION` 67 ms, `PLAN_REPORT` 113 ms). Un SF8 doublerait ces durées.
- Temps d'émission en LoRa SF7 : le limiteur du firmware compte sur une heure glissante (10 % = 360 s par nœud, valeur de la CEPT ERC/REC 70-03 lue ; le texte français n'est pas lu). Un heartbeat par seconde pèse déjà 4,1 % (41 ms par trame). Le scénario du dépôt (réémission toutes les 2 s pendant une minute, puis rappel toutes les 10 s, compte rendu toutes les 10 s) donne, heartbeats compris, 6,3 % pour le détecteur, 5,2 % pour le largueur et 7,4 % pour la station sol qui relaie (calcul d'architecture_drones, `hw/legal.py`). Une réémission permanente toutes les 2 s dépasserait 10 % : le limiteur refuserait des émissions, et c'est l'application qui renverrait.

## Non testé

Aucune carte réelle, pas de compilation PlatformIO (compilation avec bouchons seulement), pas de portée mesurée, pas de HIL (M19), pas de Mission Planner.
