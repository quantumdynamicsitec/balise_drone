#!/usr/bin/env python3
"""Regenere tous les fichiers du dossier out/ et ardupilot/ depuis hw/model.py. N'emet rien."""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT))
from hw.model import designs  # noqa: E402
from hw import ardupilot, checks, export, linkbudget, render  # noqa: E402


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="\n")
    print("ecrit :", path.relative_to(ROOT))


def main():
    ds = designs()
    for k, d in ds.items():
        write(ROOT / "out" / f"{k}_cablage_signaux.svg", render.signal_svg(d)[0])
        write(ROOT / "out" / f"{k}_alimentation.svg", render.power_svg(d))
        write(ROOT / "out" / f"{k}_netlist.json", export.netlist_json(d))
        write(ROOT / "out" / f"{k}_netlist.csv", export.netlist_csv(d))
        write(ROOT / "ardupilot" / f"{k}_plane.param", ardupilot.param_file(d))
    write(ROOT / "out" / "D1_brochage_balise_ESP32.svg", render.pinout_svg(ds["D1"], "BAL1"))
    write(ROOT / "out" / "D1_brochage_LoRa_Heltec.svg", render.pinout_svg(ds["D1"], "LORA1"))
    write(ROOT / "out" / "D2_brochage_LoRa_Heltec.svg", render.pinout_svg(ds["D2"], "LORA1"))
    write(ROOT / "out" / "systeme_liaisons.svg", render.system_svg())
    write(ROOT / "out" / "nomenclature.csv", export.bom_csv(ds))
    write(ROOT / "out" / "controles.md", export.report_md(ds))
    write(ROOT / "out" / "bilan_liaison.md", linkbudget.report_md())
    errors = [f for d in ds.values() for f in checks.run_all(d) if f.level == "erreur"]
    from hw import legal
    errors += [m for m in legal.check_links() if m[0] == "erreur"]
    print("erreurs de controle :", len(errors))
    for e in errors:
        print(" -", e)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
