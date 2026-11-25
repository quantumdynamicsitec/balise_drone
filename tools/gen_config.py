#!/usr/bin/env python3
"""Genere config_gen.h (firmware) et config_gen.py (validateurs) depuis config_schema.json."""
import json, pathlib, sys
ROOT = pathlib.Path(__file__).resolve().parent.parent
schema = json.loads((ROOT / "config_schema.json").read_text(encoding="utf-8"))
F = schema["fields"]

h = ["/* Fichier genere par tools/gen_config.py : ne pas modifier. */",
     "#ifndef CONFIG_GEN_H", "#define CONFIG_GEN_H", "",
     f"#define CFG_SCHEMA_VERSION {schema['schema_version']}"]
for k, f in F.items():
    K = k.upper()
    if f["type"] == "bool":
        h.append(f"#define CFG_DEF_{K} {1 if f['default'] else 0}")
    elif f["type"] == "int":
        h += [f"#define CFG_DEF_{K} {f['default']}", f"#define CFG_MIN_{K} {f['min']}", f"#define CFG_MAX_{K} {f['max']}"]
    elif f["type"] == "string":
        h.append(f'#define CFG_DEF_{K} "{f["default"]}"')
    elif f["type"] == "enum":
        h.append(f'#define CFG_DEF_{K} "{f["default"]}"')
h += ["", "#endif", ""]
(ROOT / "firmware/include/config_gen.h").write_text("\n".join(h), encoding="utf-8")

p = ['"""Fichier genere par tools/gen_config.py : ne pas modifier."""', "import json", "import re", "",
     f"SCHEMA_VERSION = {schema['schema_version']}",
     "FIELDS = json.loads(" + repr(json.dumps(F, ensure_ascii=False)) + ")", "",
     "def defaults():",
     "    return {k: f['default'] for k, f in FIELDS.items()}", "",
     "def validate(cfg):",
     '    """Retourne la liste des erreurs (vide si valide)."""',
     "    errs = []",
     "    for k in cfg:",
     "        if k not in FIELDS:",
     "            errs.append(f'champ inconnu : {k}')",
     "    for k, f in FIELDS.items():",
     "        if k not in cfg:",
     "            errs.append(f'champ manquant : {k}'); continue",
     "        v = cfg[k]; t = f['type']",
     "        if t == 'bool' and not isinstance(v, bool): errs.append(f'{k} : booleen attendu')",
     "        elif t == 'int':",
     "            if isinstance(v, bool) or not isinstance(v, int): errs.append(f'{k} : entier attendu')",
     "            elif not f['min'] <= v <= f['max']: errs.append(f\"{k} : hors bornes [{f['min']}, {f['max']}]\")",
     "        elif t == 'string':",
     "            if not isinstance(v, str) or not re.fullmatch(f['pattern'], v): errs.append(f\"{k} : format invalide ({f['pattern']})\")",
     "        elif t == 'enum' and v not in f['values']: errs.append(f\"{k} : valeur hors {f['values']}\")",
     "    return errs", ""]
(ROOT / "app/balise_core/config_gen.py").write_text("\n".join(p), encoding="utf-8")
print("genere : firmware/include/config_gen.h, app/balise_core/config_gen.py")

# ---- validateur C genere : firmware/include/config_validate.h ----
import re
c = ["/* Fichier genere par tools/gen_config.py : ne pas modifier. */",
     "#ifndef CONFIG_VALIDATE_H", "#define CONFIG_VALIDATE_H",
     "#include <stdlib.h>", "#include <string.h>", "",
     "static inline int cfg_alnum_up(const char *s, size_t lo, size_t hi) {",
     "    size_t n = strlen(s);",
     "    if (n < lo || n > hi) return 0;",
     "    for (size_t i = 0; i < n; i++) if (!((s[i] >= 'A' && s[i] <= 'Z') || (s[i] >= '0' && s[i] <= '9'))) return 0;",
     "    return 1;", "}", "",
     "static inline int cfg_parse_long(const char *s, long *out) {",
     "    char *e; if (!*s) return 0; *out = strtol(s, &e, 10); return *e == 0;", "}", "",
     "/* 0 = valide, -1 = champ inconnu, -2 = valeur invalide. */",
     "static inline int cfg_validate_kv(const char *k, const char *v) {", "    long n;"]
for k, f in F.items():
    c.append(f'    if (!strcmp(k, "{k}")) {{')
    if f["type"] == "bool":
        c.append('        return (!strcmp(v, "true") || !strcmp(v, "false")) ? 0 : -2;')
    elif f["type"] == "int":
        c.append(f'        return (cfg_parse_long(v, &n) && n >= {f["min"]} && n <= {f["max"]}) ? 0 : -2;')
    elif f["type"] == "string":
        m = re.fullmatch(r"\^\[A-Z0-9\]\{(\d+)(?:,(\d+))?\}\$", f["pattern"])
        if not m:
            raise SystemExit(f"motif non pris en charge par le generateur C : {f['pattern']}")
        lo = int(m.group(1)); hi = int(m.group(2) or m.group(1))
        c.append(f"        return cfg_alnum_up(v, {lo}, {hi}) ? 0 : -2;")
    elif f["type"] == "enum":
        c.append("        return (" + " || ".join(f'!strcmp(v, "{x}")' for x in f["values"]) + ") ? 0 : -2;")
    c.append("    }")
c += ["    return -1;", "}", "", "#endif", ""]
(ROOT / "firmware/include/config_validate.h").write_text("\n".join(c), encoding="utf-8")
print("genere : firmware/include/config_validate.h")
