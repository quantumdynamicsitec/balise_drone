# Controles de l'electronique et des liaisons radio

Genere par `build.py` ; ne pas modifier a la main. Niveaux : erreur (a corriger), avertissement (a verifier), info.

## Drone 1 (reconnaissance, SCOUT)

- info (gpio) : BAL1.GPIO2 : broche de demarrage ; ne rien lui imposer au demarrage (voyant : sans effet).
- info (alim) : VBAT : 25.80 A moyens, 52.80 A en pointe pour 100.00 A (BAT).
- info (hypothese) : VBAT : chiffres de BAT, BECS, CONV1, ESC1, FC1 a confirmer sur fiche.
- info (alim) : 5V_AV : 0.24 A moyens, 0.78 A en pointe pour 2.40 A (FC1).
- info (hypothese) : 5V_AV : chiffres de BAL1, FC1, GPS1, PIT1, RX1 a confirmer sur fiche.
- info (alim) : 5V_SRV : 0.85 A moyens, 3.70 A en pointe pour 5.00 A (BECS).
- info (hypothese) : 5V_SRV : chiffres de BECS, FC1, SRV1, SRV2, SRV3, SRV4 a confirmer sur fiche.
- info (alim) : 5V_CMP : 1.72 A moyens, 4.25 A en pointe pour 5.00 A (CONV1).
- info (hypothese) : 5V_CMP : chiffres de CONV1, LORA1, PI1 a confirmer sur fiche.
- info (serie) : Numerotation SERIALn lue sur la page ArduPilot de la carte (hw/model.py, FC_SERIAL) ; a recouper avec le marquage Rn/Tn de la carte reelle.
- info (serie) : SERIAL2 n'est un UART ordinaire qu'avec BRD_ALT_CONFIG 1 (l'entree SBUS inversee est alors perdue ; la commande passe par SERIAL1, en MAVLink avec l'ELRS).

## Drone 2 (largage, TANKER)

- info (gpio) : BAL1.GPIO2 : broche de demarrage ; ne rien lui imposer au demarrage (voyant : sans effet).
- info (alim) : VBAT : 25.35 A moyens, 51.60 A en pointe pour 100.00 A (BAT).
- info (hypothese) : VBAT : chiffres de BAT, BECS, ESC1, FC1 a confirmer sur fiche.
- info (alim) : 5V_AV : 0.36 A moyens, 1.03 A en pointe pour 2.40 A (FC1).
- info (hypothese) : 5V_AV : chiffres de BAL1, FC1, GPS1, LORA1, PIT1, RX1 a confirmer sur fiche.
- info (alim) : 5V_SRV : 1.05 A moyens, 4.60 A en pointe pour 5.00 A (BECS).
- info (hypothese) : 5V_SRV : chiffres de BECS, FC1, SRV1, SRV2, SRV3, SRV4, SRV5 a confirmer sur fiche.
- info (serie) : Numerotation SERIALn lue sur la page ArduPilot de la carte (hw/model.py, FC_SERIAL) ; a recouper avec le marquage Rn/Tn de la carte reelle.
- info (serie) : SERIAL2 n'est un UART ordinaire qu'avec BRD_ALT_CONFIG 1 (l'entree SBUS inversee est alors perdue ; la commande passe par SERIAL1, en MAVLink avec l'ELRS).

## Liaisons radio et reglementation

- info : Commande et telemetrie ELRS 2,4 GHz (emetteur de la radiocommande) : 19.0 dBm EIRP pour une limite de 20.0 dBm (marge +1.0 dB).
- info : Telemetrie ELRS du recepteur (reglage de puissance du recepteur) : 19.0 dBm EIRP pour une limite de 20.0 dBm (marge +1.0 dB).
- info : Liaison LoRa inter-drones : 13.8 dBm ERP pour une limite de 27.0 dBm (marge +13.2 dB).
- info : Balise Wi-Fi (maximum permis par config_schema.json) : 19.0 dBm EIRP pour une limite de 20.0 dBm (marge +1.0 dB).
- avertissement : LoRa : un DROP_PLAN de 124 octets reemis toutes les 2 s demande 10.3 % de temps d'emission pour 10 % permis ; le limiteur du firmware (fenetre glissante d'une heure) refusera des emissions si cela dure. Espacer les reemissions d'au moins 2.1 s, et davantage pour laisser place aux autres trames.
- info : LoRa, drone 1 : 6.3 % de temps d'emission sur une heure dans le scenario prudent (heartbeats compris), pour 10 % permis.
- info : LoRa, drone 2 : 5.2 % de temps d'emission sur une heure dans le scenario prudent (heartbeats compris), pour 10 % permis.
- info : LoRa, station sol (relais) : 7.4 % de temps d'emission sur une heure dans le scenario prudent (heartbeats compris), pour 10 % permis.

Sources des limites : voir docs/CONFORMITE_RADIO.md.
