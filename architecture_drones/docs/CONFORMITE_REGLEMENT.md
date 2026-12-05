# Conformité au règlement du Dassault UAV Challenge (Release C) et à la réglementation française

Ce document met en regard les exigences que j'ai relues dans le PDF « DASSAULT UAV CHALLENGE - Rules - Release C » et la réglementation française, et ce que l'architecture électronique fait pour chacune. « Vérifié » veut dire contrôlé par un calcul, un test du dépôt ou une lecture de source ; « à mesurer » veut dire que rien n'a été essayé sur du matériel.

## Deux points de vocabulaire et de périmètre
- Vous avez écrit « DGA France ». Le PDF ne cite aucune DGA ; il renvoie seulement au portail de l'aviation civile (alphatango.aviation-civile.gouv.fr). J'ai donc lu cette demande comme « DGAC » (direction générale de l'aviation civile, qui régit les drones civils). Si vous visiez vraiment la DGA (armement), merci de le préciser.
- L'annexe A du règlement (les exigences détaillées) est absente du PDF fourni. Tout ce qui suit vient du corps du règlement ; il faudra relire l'annexe A dès qu'on l'aura.

## Exigences du règlement et réponse de l'architecture
- Épreuve 1 : drone de plus de 800 g, marquage, pilote titulaire du brevet requis. Les masses des deux drones ne sont pas encore pesées ; le marquage et le pilote relèvent de l'équipe, pas de l'électronique. Statut : à faire.
- Épreuve 2 : la position du drone doit apparaître sur la station sol quand on le déplace à la main, avec un suivi en temps réel « à tout instant ». Réponse : télémétrie MAVLink par la liaison ELRS (A-11), vers Mission Planner ; la position de la balise passe par le contrôleur de vol (A-08). Statut : conception faite, ELRS en mode MAVLink à valider sur banc (conditions de A-11), rien de mesuré.
- Retour au point de départ (RTH) : paramètres ArduPlane dans `out/` (fichiers de paramètres) ; le retour automatique en cas de perte de liaison est réglé mais jamais chargé sur un contrôleur de vol. Statut : à essayer.
- Épreuve 3 : arrêt du moteur en moins d'une seconde radio coupée, et, pour une aile fixe, piqué. Réponse : perte de signal du récepteur ELRS, puis réaction du contrôleur de vol. Aucun délai n'a été mesuré. Statut : à mesurer sur banc, hélices démontées (point ouvert 1 de `DECISIONS.md`).
- Épreuves 4 à 6 : missions de reconnaissance et de largage. Réponse : drone 1 (Pi 5 et Hailo) détecte et planifie ; le plan part en LoRa au drone 2, qui largue (lot L5, A-17 : mission envoyée à l'autopilote, trappe sur DO_SET_SERVO). Statut : firmware du drone 2 écrit et testé sur PC en simulation, jamais essayé avec un ArduPlane ni avec la carte.
- Zone de vol de 50 m sur 100 m et 30 m de hauteur : un geofence (hauteur, cercle, polygone, retour au point de départ) est prévu en commentaire dans les fichiers de paramètres, à activer quand la zone définitive est connue. Statut : à régler.
- Budget de 1 000 € au plus : voir le budget du projet ; la troisième carte LoRa du sol (A-15) ajoute 20 à 25 € et consomme presque toute la marge de 29 €. Statut : à valider.

## Réglementation radio et aviation civile (France)
- 2,4 GHz (ELRS, balise Wi-Fi) : 100 mW de p.i.r.e. au plus (ANFR, annexe 7 du TNRBF, bande 57c, lue). ELRS réglé à 50 mW, balise plafonnée à 17 dBm conduits. Vérifié par `hw/legal.py` ; réglage réel à contrôler sur le matériel.
- 869,4 à 869,65 MHz (LoRa) : 500 mW de p.a.r. au plus (lu) et 10 % de temps d'émission (CEPT ERC/REC 70-03, lue). Le LoRa émet à 14 dBm, soit 13,8 dBm de p.a.r., et le scénario horaire donne au pire 7,4 % (`lora_hour_scenario`). Le texte français des limites de temps d'émission n'est pas lu.
- Identification à distance (drone de plus de 800 g) : le signalement français est la référence retenue, voir la balise ; l'annexe finale de l'arrêté du 27 décembre 2019 n'a pas pu être lue, donc l'émission réglementaire ne doit pas être activée avant. Statut : non vérifié.
- Exploitation (scénario, catégorie, enregistrement, assurance) : à confirmer auprès des organisateurs et sur le portail de l'aviation civile ; je n'ai rien vérifié à ce sujet au-delà de ce que dit le PDF.
