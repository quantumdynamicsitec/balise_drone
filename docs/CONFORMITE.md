# Conformité : sources et état

Chaque point cite ses sources. « Lu » signifie lu directement ; « recoupement » signifie relevé dans une synthèse secondaire.

## Signalement électronique français

Cadence, canal, trame. Un message de signalement est une trame Wi-Fi unique, non chiffrée, sur le canal 6 ou un canal de la bande 2400-2483,5 MHz, envoyée au plus toutes les 3 secondes et tous les 30 mètres (recoupement : https://www.helicomicro.com/2019/12/29/larrete-definissant-les-dispositifs-de-signalement-electronique-et-lumineux-a-ete-publie/ qui cite l'article 2, I, 9°, et https://letelepilote.fr/index.php/2020/07/01/dispositifs-de-signalement-electronique-et-lumineux-ce-quil-faut-savoir-pour-les-pilotes-de-loisir/). Le projet d'arrêté notifié à l'OMC en 2018 décrit la même structure (trame unique, non chiffrée) : https://members.wto.org/crnattachments/2018/TBT/FRA/18_2739_00_f.pdf. Ce projet mentionnait un sous-type 6 ; voir DECISIONS.md D-02.

Identifiant. Format de 30 caractères : trigramme constructeur, trigramme modèle, 24 caractères alphanumériques. Le trigramme générique « 000 » est autorisé pour une balise assemblée ou codée par son utilisateur final ; il est interdit pour une fabrication en série destinée à d'autres utilisateurs, qui demande un trigramme propre via le CERFA 15963*01. Les espaces de l'exemple ne se saisissent pas dans AlphaTango, et l'unicité ne se vérifie qu'en tentant l'enregistrement (lu : https://www.ecologie.gouv.fr/sites/default/files/documents/DSAC_signalement_electronique_trigramme_constructeur.pdf). L'exemple `000NMR000000000000000000000001` est reproduit par le code et testé.

Contenu de l'élément propriétaire (OUI 6A:5C:35, type 0x01, TLV 1 à 11, coordonnées multipliées par 10^5). Source : le cadrage du projet, non recoupée dans le texte de l'annexe. À confirmer (D-02).

Puissance. Cadrage : PIRE au plus 20 dBm. À confirmer.

Obligation d'équipement. Les aéronefs de plus de 800 g sont concernés, sauf exemptions (recoupement : note DSAC 21-001, première page ; décret 2019-1114 : https://technical-regulation-information-system.ec.europa.eu/en/notification/18057/text/F/FR).

## Identification directe européenne (lot 2 : cœur Python seulement)
Formats des messages. Open Drone ID, bibliothèque de référence opendroneid-core-c (Apache-2.0), lue dans ses fichiers `opendroneid.h`, `opendroneid.c` et `wifi.c` par l'intermédiaire d'un outil de lecture qui en restitue le contenu (recoupement, pas une lecture intégrale du texte) : https://github.com/opendroneid/opendroneid-core-c/blob/master/libopendroneid/opendroneid.h , https://github.com/opendroneid/opendroneid-core-c/blob/master/libopendroneid/opendroneid.c , https://github.com/opendroneid/opendroneid-core-c/blob/master/libopendroneid/wifi.c . Messages de 25 octets (Basic ID, Location, System, Operator ID, Self-ID), version de protocole 2, Message Pack de 9 messages au plus avec en-tête 0xF2. Correction apportée à mon hypothèse de départ : le seuil du multiplicateur de vitesse est 63,75 m/s (255 × 0,25), et les vitesses valides sont limitées à 254,25 m/s, ±62 m/s en vertical (63 signifie inconnue).
Wi-Fi Beacon. Élément spécifique du fabricant, OUI FA:0B:BC, type 0x0D, compteur de message, puis le message pack ; SSID de 1 à 32 octets ; débit 0x8C ; capacité 0x0420 (wifi.c). La taille exacte de l'en-tête de service (compteur seul) reste à confirmer.
Bluetooth 4 legacy. UUID de service 0xFFFA et code d'application 0x0D confirmés (https://docs.rs/crate/remote-id/0.1.2/source/src/lib.rs ; https://mavlink.io/en/services/opendroneid.html pour les quatre modes de diffusion). La disposition de l'annonce de 31 octets (longueur 0x1E, type 0x16, UUID, code, compteur, message) vient de ma connaissance du format et n'est pas recoupée : à confirmer.
Numéro d'exploitant. 16 caractères publics (3 lettres du pays, 12 caractères, 1 caractère de contrôle) suivis de 3 caractères secrets, jamais diffusés ni stockés : https://knowledge.wingtra.com/en/oprn , https://www.caa.co.uk/drones/open-category/moving-on-to-more-advanced-flying/remote-id-rid/ , https://regulatorylibrary.caa.co.uk/2019-945/Content/Regs/PART%206%20-%20Requirements%20for%20a%20direct%20remote%20identification%20add-on.htm (le système doit contrôler la cohérence de la chaîne complète lors du chargement). L'algorithme du caractère de contrôle n'est pas vérifié : il figure dans EN 4709-002 §4.5 (sommaire consulté : https://standards.iteh.ai/catalog/standards/cen/e7d7fd95-18b9-48e1-b793-9123d3691281/pren-4709-002), texte non lu. Seul le format est contrôlé.
Non vérifié : horodatage du message System (origine supposée au 1er janvier 2019 UTC), fréquence minimale de diffusion, choix du type d'identifiant et de la catégorie pour un drone assemblé, et toute comparaison avec la sortie d'un récepteur réel.

## Règlement du Dassault UAV Challenge
Épreuve 1, conformité à la réglementation européenne, catégorie ouverte A3 : drone marqué, télépilote formé, identification à distance active au-dessus de 800 g (fichier du projet : `DASSAULT UAV CHALLENGE  - Rules - Release C.pdf`, section « Test #1 »). Budget total de 1 000 euros (section « UAV assembly and components »).

## Radio de la carte (ESP32)
`esp_wifi_80211_tx()` permet d'envoyer beacon, probe request/response, action et trames de données non QoS, mais pas de trames chiffrées ou QoS ; le matériel Wi-Fi doit avoir été initialisé avant l'appel (https://docs.espressif.com/projects/esp-idf/en/v6.0/esp32c6/api-guides/wifi-driver/wifi-vendor-features.html). L'ESP32 classique est visé : voir DECISIONS.md D-01.
