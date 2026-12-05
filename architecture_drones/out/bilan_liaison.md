# Bilan de liaison du lien entre les deux drones

Genere par programme (hw/linkbudget.py). Pertes de montage de 6 dB (hypothese). Une liaison est jugee tenable avec au moins 20 dB de marge. Rien n'est mesure.

Exigence de l'equipe : portee de 100 a 300 m, satisfaisante a partir de 150 m. Deux modeles : espace libre, et terrain encombre (exposant 3, hypothese severe : herbe haute, fuselage, personnes).

## Marge par distance (dB), espace libre puis terrain encombre

- LoRa SX1262, SF7, 125 kHz (Heltec V3). Espace libre : 100 m : +65.3, 150 m : +61.8, 300 m : +55.8. Terrain encombre : 100 m : +45.3, 150 m : +40.0, 300 m : +31.0. Portee a 20 dB de marge : plus de 10 km (theorique) en espace libre, environ 697 m en terrain encombre. Exigence de l'equipe : satisfaisant a 150 m et complet jusqu'a 300 m. Sensibilite -124.5 dBm, trame de 255 octets au plus. bande 869,4-869,65 MHz, a l'ecart du 2,4 GHz ; gain d'antenne et facteur de bruit supposes.
- nRF24L01+ 250 kbit/s (RF-Nano). Espace libre : 100 m : +7.8, 150 m : +4.3, 300 m : -1.7. Terrain encombre : 100 m : -12.2, 150 m : -17.5, 300 m : -26.5. Portee a 20 dB de marge : environ 25 m en espace libre, environ 8 m en terrain encombre. Exigence de l'equipe : ne tient pas a 150 m. Sensibilite -94.0 dBm, trame de 32 octets au plus. sans amplificateur (0 dBm au plus), antenne imprimee supposee a 0 dBi ; 2,4 GHz comme l'ELRS et la balise.
- ESP-NOW 1 Mbit/s (ESP32 classique, banc d'essai). Espace libre : 100 m : +32.8, 150 m : +29.3, 300 m : +23.3. Terrain encombre : 100 m : +12.8, 150 m : +7.5, 300 m : -1.5. Portee a 20 dB de marge : environ 438 m en espace libre, environ 58 m en terrain encombre. Exigence de l'equipe : ne tient pas a 150 m. Sensibilite -98.0 dBm, trame de 250 octets au plus. 2,4 GHz comme l'ELRS et la balise ; puissance reglable, 17 dBm supposes.

## Duree d'une trame LoRa en l'air (125 kHz, codage 4/5, 8 symboles de preambule)

- SF7 : HEARTBEAT du maillage (12 octets, deduits des 41 ms du protocole) de 12 octets : 41 ms (espacement d'au moins 0.41 s pour 10 % sur une heure) ; DROP_PLAN (MAVLink 2, TUNNEL) de 124 octets : 205 ms (espacement d'au moins 2.05 s pour 10 % sur une heure). Sensibilite -124.5 dBm.
- SF8 : HEARTBEAT du maillage (12 octets, deduits des 41 ms du protocole) de 12 octets : 82 ms (espacement d'au moins 0.82 s pour 10 % sur une heure) ; DROP_PLAN (MAVLink 2, TUNNEL) de 124 octets : 369 ms (espacement d'au moins 3.69 s pour 10 % sur une heure). Sensibilite -127.0 dBm.
- SF9 : HEARTBEAT du maillage (12 octets, deduits des 41 ms du protocole) de 12 octets : 144 ms (espacement d'au moins 1.44 s pour 10 % sur une heure) ; DROP_PLAN (MAVLink 2, TUNNEL) de 124 octets : 656 ms (espacement d'au moins 6.56 s pour 10 % sur une heure). Sensibilite -129.5 dBm.

Le DROP_PLAN (124 octets) dure plus de 200 ms a SF7 : l'exigence H6 du depot (latence inferieure a 200 ms) ne se verifie donc que sur le delai applicatif, pas sur la duree d'emission. Passer en SF8 ou SF9 ne se justifie pas : la marge est deja tres large a SF7 et chaque pas double la duree d'emission.
