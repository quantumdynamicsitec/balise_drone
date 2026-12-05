#include <stdio.h>
#include <string.h>
#include "plan_line.h"

static int failures = 0;
#define CHECK(c, m) do { if (!(c)) { printf("ECHEC : %s (ligne %d)\n", m, __LINE__); failures++; } } while (0)

int main(void)
{
    plan_t p;
    const char *e;

    /* ligne produite par tools/approach_planner.py */
    e = plan_parse_line("PLAN,4,0,48.8173216,2.1255145,30.0,1,48.8160913,2.1203809,30.0,0,48.8147697,2.1148664,30.0,2,48.8160000,2.1200000,0.0", &p);
    CHECK(e == NULL, "ligne du planificateur acceptee");
    CHECK(p.n == 4 && p.plan_id == 0, "4 points, identifiant laisse a 0");
    CHECK(p.items[0].kind == PLAN_WAYPOINT && p.items[1].kind == PLAN_RELEASE && p.items[3].kind == PLAN_IMPACT, "genres");
    CHECK(p.items[0].lat_e7 == 488173216 && p.items[0].lon_e7 == 21255145, "coordonnees en degres x 1e7");
    CHECK(p.items[1].alt_dm == 300 && p.items[3].alt_dm == 0, "altitudes en decimetres");

    e = plan_parse_line("PLAN,2,1,-33.9,-58.1,-12.5,2,-33.9,-58.1,0\r\n", &p);
    CHECK(e == NULL && p.items[0].lat_e7 == -339000000 && p.items[0].alt_dm == -125, "valeurs negatives et fin de ligne CRLF");

    CHECK(plan_parse_line("HELLO", &p) != NULL, "commande inconnue");
    CHECK(plan_parse_line("PLAN,", &p) != NULL, "ligne vide apres PLAN");
    CHECK(plan_parse_line("PLAN,1,1,48,2,10", &p) != NULL, "un seul point refuse");
    CHECK(plan_parse_line("PLAN,13,0,48,2,10", &p) != NULL, "13 points refuses");
    CHECK(plan_parse_line("PLAN,2.5,1,48,2,10,2,48,2,0", &p) != NULL, "nombre de points non entier");
    CHECK(plan_parse_line("PLAN,2,1,48,2,10,2,48,2", &p) != NULL, "champ manquant");
    CHECK(plan_parse_line("PLAN,2,1,48,2,10,2,48,2,0,7", &p) != NULL, "champs en trop");
    CHECK(plan_parse_line("PLAN,2,1,48,2,10,2,48,2,", &p) != NULL, "dernier champ vide");
    CHECK(plan_parse_line("PLAN,2,1,95,2,10,2,48,2,0", &p) != NULL, "latitude 95 refusee");
    CHECK(plan_parse_line("PLAN,2,1,48,200,10,2,48,2,0", &p) != NULL, "longitude 200 refusee");
    CHECK(plan_parse_line("PLAN,2,1,48,2,5000,2,48,2,0", &p) != NULL, "altitude 5000 m refusee");
    CHECK(plan_parse_line("PLAN,2,1,nan,2,10,2,48,2,0", &p) != NULL, "latitude NaN refusee");
    CHECK(plan_parse_line("PLAN,2,1,inf,2,10,2,48,2,0", &p) != NULL, "latitude infinie refusee");
    CHECK(plan_parse_line("PLAN,2,3,48,2,10,2,48,2,0", &p) != NULL, "genre 3 refuse");
    CHECK(plan_parse_line("PLAN,2,0,48,2,10,2,48,2,0", &p) != NULL, "plan sans largage refuse");
    CHECK(plan_parse_line("PLAN,2,1,48,2,10,1,48,2,0", &p) != NULL, "plan sans impact refuse");
    CHECK(plan_parse_line("PLAN,3,1,48,2,10,1,48,2,10,2,48,2,0", &p) != NULL, "deux largages refuses");
    CHECK(plan_parse_line("PLAN,2,1,48x,2,10,2,48,2,0", &p) != NULL, "caractere parasite refuse");

    /* 12 points : la ligne tient dans le tampon prevu */
    char line[PLAN_LINE_MAX]; size_t n = (size_t)snprintf(line, sizeof(line), "PLAN,12");
    for (int i = 0; i < 12; i++) n += (size_t)snprintf(line + n, sizeof(line) - n, ",%d,48.8160913,-122.1203809,1000.0", i == 5 ? 1 : (i == 11 ? 2 : 0));
    CHECK(n < PLAN_LINE_MAX, "12 points tiennent dans le tampon");
    CHECK(plan_parse_line(line, &p) == NULL && p.n == 12, "12 points acceptes");

    if (failures == 0) printf("Tests ligne de plan : OK.\n");
    return failures ? 1 : 0;
}
