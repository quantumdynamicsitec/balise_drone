/*
 * Lecture d'une ligne de plan envoyée par la Raspberry Pi à l'ESP32 du détecteur :
 *   PLAN,<n>,<genre>,<lat_deg>,<lon_deg>,<alt_m>, ... (4 champs par point)
 * genre : 0 waypoint, 1 largage, 2 impact. Altitudes en mètres au-dessus du point de décollage.
 * Sans dépendance Arduino : testé sur PC (test/test_plan_line.c). L'identifiant du plan est attribué par l'appelant.
 */
#ifndef PLAN_LINE_H
#define PLAN_LINE_H

#include "plan.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLAN_LINE_MAX 512   /* taille de tampon conseillée pour une ligne (12 points tiennent en moins de 400 octets) */

/* Renvoie NULL si la ligne est valide (out->plan_id est mis à 0), sinon un message d'erreur court. */
const char *plan_parse_line(const char *line, plan_t *out);

#ifdef __cplusplus
}
#endif

#endif
