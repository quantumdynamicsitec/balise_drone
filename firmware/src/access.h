/* Niveaux d'acces, identifiants scelles et journal des 20 dernieres modifications. Portable. */
#ifndef ACCESS_H
#define ACCESS_H
#include <stdint.h>
#define ACC_OK 0
#define ACC_NEED_ADMIN -1
#define ACC_UNKNOWN -2
/* admin : 1 si l'utilisateur est connecte en administrateur ; sealed : identifiants scelles. */
int access_check_set(const char *key, int admin, int sealed);

#define JOURNAL_MAX 20
typedef struct { uint32_t t_ms; char key[24]; uint8_t admin; } journal_entry_t;
typedef struct { journal_entry_t e[JOURNAL_MAX]; uint32_t total; } journal_t;   /* anneau ; total = nombre d'ajouts */
void journal_init(journal_t *j);
void journal_add(journal_t *j, uint32_t t_ms, const char *key, int admin);
int journal_count(const journal_t *j);
/* i = 0 : la plus recente. Retourne NULL si hors limites. */
const journal_entry_t *journal_get(const journal_t *j, int i);

/* Migration de schema : 0 = rien a faire, 1 = migrer, -1 = version stockee plus recente que le firmware. */
int cfg_migration_needed(int stored, int current);
#endif
