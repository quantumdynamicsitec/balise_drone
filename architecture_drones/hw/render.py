"""Schemas SVG du modele : cablage des signaux, alimentation, brochage."""
from __future__ import annotations
import html
from . import checks

CW = 6.2                      # largeur moyenne d'un caractere a 11,5 px
COL = {"UART": "#2563eb", "I2C": "#15803d", "PWM": "#c2410c", "POWER": "#b91c1c", "SPI": "#7c3aed", "CSI": "#0e7490", "PCIE": "#a16207"}
INK, QUIET, LINE = "#1f2937", "#6b7280", "#374151"
FRIENDLY = {"GPS": "UART GPS", "RC": "UART commande (ELRS)", "CMP": "UART compagnon",
            "LORA": "UART LoRa", "USB_PI2": "liaison USB", "BAL_FC": "UART balise (position)",
            "PWM_MOT": "PWM moteur", "MOT_PH": "3 phases", "IMU_SPI": "SPI interne", "CAM_CSI": "camera (CSI)", "AIH_PCIE": "Hailo (PCIe)", "PWM_S1": "PWM servo 1", "PWM_S2": "PWM servo 2", "PWM_S3": "PWM servo 3", "PWM_S4": "PWM servo 4", "PWM_S5": "PWM servo 5"}

PIN_FUNCS = {
    "GPIO25": "UART1 RX (MAVLink, position)", "GPIO2": "voyant integre",
    "GPIO5": "UART1 RX (compagnon)", "GPIO6": "UART1 TX (compagnon)",
}


def esc(s):
    return html.escape(str(s), quote=True)


def wrap(text, width_px):
    n = max(8, int((width_px - 16) / CW))
    lines, cur = [], ""
    for w in str(text).split():
        if cur and len(cur) + 1 + len(w) > n:
            lines.append(cur)
            cur = w
        else:
            cur = (cur + " " + w).strip()
    if cur:
        lines.append(cur)
    return lines


def _box(part, x, y, w):
    title = wrap(part.label, w)
    role = wrap(part.role + (" (option)" if part.optional else ""), w)
    h = 14 + 15 * len(title) + 14 * len(role)
    return {"ref": part.ref, "x": x, "y": y, "w": w, "h": h, "title": title, "role": role, "optional": part.optional}


def _kind(net):
    if net.kind == "power":
        return "POWER"
    p = net.proto
    if p in ("I2C", "PWM"):
        return p
    if p.startswith("SPI"):
        return "SPI"
    if p.startswith("MIPI CSI"):
        return "CSI"
    if p.startswith("PCIe"):
        return "PCIE"
    if p.startswith("puissance"):
        return "POWER"
    return "UART"


def _edges(design):
    E = {}
    for net in design.nets:
        if net.kind != "signal":
            continue
        refs = [r for r, _ in net.nodes]
        pairs = [(refs[0], r) for r in refs[1:]] if net.proto == "I2C" else [(refs[0], refs[1])]
        for a, b in pairs:
            k = _kind(net)
            key = (*sorted((a, b)), k)
            e = E.setdefault(key, {"kind": k, "name": "", "protos": [], "optional": net.optional})
            base = net.name.replace("_TX", "").replace("_RX", "").replace("_SDA", "").replace("_SCL", "")
            base = FRIENDLY.get(base, base)
            if k == "I2C":
                base = "I2C"
            if not e["name"]:
                e["name"] = base
            if net.proto and net.proto not in e["protos"] and net.proto not in ("PWM", "I2C") and k in ("UART",):
                e["protos"].append(net.proto)
    return E


def _group_servos(design, E):
    """Un seul bloc « Servos » et un seul lien PWM, a la place d'un lien par servo."""
    servos = sorted(r for r in design.parts if r.startswith("SRV"))
    merged = {}
    for key, e in E.items():
        a, b, k = key
        a, b = ("SRVS" if r.startswith("SRV") else r for r in (a, b))
        merged.setdefault((*sorted((a, b)), k), e)
    for key, e in merged.items():
        if "SRVS" in key[:2]:
            e["name"] = "PWM servos"
    return servos, merged


def signal_svg(design):
    boxes = {}
    for ref, (x, y, w, h) in design.layout.items():
        if ref in design.parts and not ref.startswith("SRV"):
            boxes[ref] = _box(design.parts[ref], x, y, w)
    E = _edges(design)
    servos, E = _group_servos(design, E)
    if servos:
        names = [design.parts[r].label.replace("Servo ", "").replace("de ", "").replace("aileron gauche", "aileron").replace("aileron droit", "aileron") for r in servos]
        names = list(dict.fromkeys(names))
        x0 = design.layout[servos[0]][0]
        grp = _box(type("G", (), {"ref": "SRVS", "label": f"Servos ({len(servos)})", "role": ", ".join(names), "optional": False})(), x0, 250, design.layout[servos[0]][2])
        boxes["SRVS"] = grp
    used = {r for k in E for r in k[:2]}
    boxes = {r: b for r, b in boxes.items() if r in used}
    sides = {}
    plan = []
    for key, e in E.items():
        a, b = boxes[key[0]], boxes[key[1]]
        if a["x"] + a["w"] + 20 <= b["x"]:
            sa, sb = "R", "L"
        elif b["x"] + b["w"] + 20 <= a["x"]:
            sa, sb = "L", "R"
        elif a["y"] + a["h"] <= b["y"]:
            sa, sb = "B", "T"
        else:
            sa, sb = "T", "B"
        plan.append((key, e, a, b, sa, sb))
    for i, (key, e, a, b, sa, sb) in enumerate(plan):
        sides.setdefault((a["ref"], sa), []).append((i, b["x"] + b["w"] / 2, b["y"] + b["h"] / 2))
        sides.setdefault((b["ref"], sb), []).append((i, a["x"] + a["w"] / 2, a["y"] + a["h"] / 2))
    point = {}
    for (ref, s), lst in sides.items():
        bx = boxes[ref]
        lst.sort(key=lambda t: t[2] if s in "LR" else t[1])
        n = len(lst)
        for k, (i, _, _) in enumerate(lst):
            if s in "LR":
                point[(i, ref)] = (bx["x"] + (bx["w"] if s == "R" else 0), bx["y"] + bx["h"] * (k + 1) / (n + 1), k, n)
            else:
                point[(i, ref)] = (bx["x"] + bx["w"] * (k + 1) / (n + 1), bx["y"] + (bx["h"] if s == "B" else 0), k, n)
    W = max(b["x"] + b["w"] for b in boxes.values()) + 30
    H = max(b["y"] + b["h"] for b in boxes.values()) + 80
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W:.0f} {H:.0f}" width="{W:.0f}" height="{H:.0f}" font-family="Segoe UI, Arial, sans-serif" role="img" aria-label="{esc(design.title)} : cablage des signaux">',
           '<rect width="100%" height="100%" fill="#ffffff"/>',
           f'<text x="24" y="24" font-size="15" font-weight="600" fill="{INK}">{esc(design.title)} : cablage des signaux</text>']
    labels, wires = [], []
    for i, (key, e, a, b, sa, sb) in enumerate(plan):
        x1, y1, k1, n1 = point[(i, a["ref"])]
        x2, y2, k2, n2 = point[(i, b["ref"])]
        col = COL[e["kind"]]
        dash = ' stroke-dasharray="6 4"' if e["optional"] else ""
        txt = [e["name"] + (" (option)" if e["optional"] else "")] + e["protos"][:1]
        lw = max(len(t) for t in txt) * 6.0 + 6
        if sa in "LR":
            sgn = 1 if sa == "R" else -1
            if n1 >= n2:                      # la piece a plusieurs liens (le controleur de vol) est le moyeu
                mx = x1 + sgn * (22 + 10 * k1)
                cx, cy = (mx + x2) / 2, y2
            else:
                mx = x2 - sgn * (22 + 10 * k2)
                cx, cy = (x1 + mx) / 2, y1
            d = f"M{x1:.1f} {y1:.1f}H{mx:.1f}V{y2:.1f}H{x2:.1f}" if abs(y1 - y2) > 0.5 else f"M{x1:.1f} {y1:.1f}H{x2:.1f}"
            for j, t in enumerate(txt):
                labels.append((cx, cy - 5 - 14 * (len(txt) - 1 - j), t))
        else:
            my = (y1 + y2) / 2
            d = f"M{x1:.1f} {y1:.1f}V{my:.1f}H{x2:.1f}V{y2:.1f}" if abs(x1 - x2) > 0.5 else f"M{x1:.1f} {y1:.1f}V{y2:.1f}"
            for j, t in enumerate(txt):
                labels.append((max(x1, x2) + 8 + len(t) * 3.0, my - 6 + 14 * j, t))
        wires.append(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="1.8"{dash}/>')
    out += wires
    geo = {"boxes": boxes, "labels": [], "width": W, "height": H}
    for bx in boxes.values():
        dash = ' stroke-dasharray="6 4"' if bx["optional"] else ""
        out.append(f'<rect x="{bx["x"]}" y="{bx["y"]}" width="{bx["w"]}" height="{bx["h"]}" rx="8" fill="#f9fafb" stroke="{LINE}" stroke-width="1.2"{dash}/>')
        y = bx["y"] + 18
        for t in bx["title"]:
            out.append(f'<text x="{bx["x"] + 8}" y="{y}" font-size="12" font-weight="600" fill="{INK}">{esc(t)}</text>')
            y += 15
        for t in bx["role"]:
            out.append(f'<text x="{bx["x"] + 8}" y="{y - 2}" font-size="11" fill="{QUIET}">{esc(t)}</text>')
            y += 14
    for (cx, cy, t) in labels:
        w = len(t) * 6.0 + 6
        out.append(f'<rect x="{cx - w / 2:.1f}" y="{cy - 10:.1f}" width="{w:.1f}" height="13" fill="#ffffff" fill-opacity="0.9"/>')
        out.append(f'<text x="{cx:.1f}" y="{cy:.1f}" font-size="11" text-anchor="middle" fill="{INK}">{esc(t)}</text>')
        geo["labels"].append((cx - w / 2, cy - 10, w, 13, t))
    ly = H - 52
    x = 24
    present = {e["kind"] for e in E.values()}
    for name, kind in (("UART", "UART"), ("I2C", "I2C"), ("PWM", "PWM"), ("SPI", "SPI"), ("CSI", "CSI"), ("PCIe", "PCIE"), ("puissance", "POWER")):
        if kind not in present:
            continue
        out.append(f'<line x1="{x}" y1="{ly}" x2="{x + 28}" y2="{ly}" stroke="{COL[kind]}" stroke-width="1.8"/><text x="{x + 34}" y="{ly + 4}" font-size="11" fill="{INK}">{name}</text>')
        x += 90
    out.append(f'<line x1="{x}" y1="{ly}" x2="{x + 28}" y2="{ly}" stroke="{LINE}" stroke-width="1.8" stroke-dasharray="6 4"/><text x="{x + 34}" y="{ly + 4}" font-size="11" fill="{INK}">option</text>')
    out.append(f'<text x="24" y="{H - 22}" font-size="11" fill="{QUIET}">Masse commune en etoile, non dessinee. Alimentation : voir le schema d\'alimentation. UART croises : TX d\'un cote sur RX de l\'autre.</text>')
    out.append("</svg>")
    return "\n".join(out), geo


def power_svg(design):
    rows = checks.rails(design)
    rail_rows = [r for r in rows if r[0].name != "VBAT"]
    vb = next(r for r in rows if r[0].name == "VBAT")
    colw, x_bat, x_vb, x_rail = 200, 24, 260, 580
    out_parts = []
    y = 56
    placed = []
    for net, src_ref, src, loads in rail_rows:
        lines = [f"{p.ref}   {p.i_typ_a:.2f} A".replace(".", ",") + (" (option)" if p.optional else "") for p, _ in loads]
        typ = sum(p.i_typ_a for p, _ in loads)
        peak = sum(p.i_peak_a for p, _ in loads)
        h = 52 + 15 * len(lines) + 20
        placed.append((net, src_ref, src, lines, typ, peak, y, h))
        y += h + 20
    H = max(y + 60, 260)
    W = 960
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Segoe UI, Arial, sans-serif" role="img" aria-label="{esc(design.title)} : alimentation">',
           '<rect width="100%" height="100%" fill="#ffffff"/>',
           f'<text x="24" y="24" font-size="15" font-weight="600" fill="{INK}">{esc(design.title)} : distribution de l\'alimentation</text>']
    vb_net, vb_src_ref, vb_src, vb_loads = vb
    vb_lines = [f"{p.ref}   {p.i_typ_a:.2f} A".replace(".", ",") for p, _ in vb_loads]
    vb_h = 52 + 15 * len(vb_lines) + 10
    vb_y = 56
    out.append(f'<rect x="{x_bat}" y="{vb_y}" width="{colw}" height="70" rx="8" fill="#fef2f2" stroke="{COL["POWER"]}" stroke-width="1.4"/>')
    for i, t in enumerate(wrap(design.parts["BAT"].label, colw) + ["22,2 V nominal, 25,2 V charge"]):
        out.append(f'<text x="{x_bat + 8}" y="{vb_y + 20 + 15 * i}" font-size="{12 if i == 0 else 11}" font-weight="{600 if i == 0 else 400}" fill="{INK if i == 0 else QUIET}">{esc(t)}</text>')
    out.append(f'<rect x="{x_vb}" y="{vb_y}" width="260" height="{vb_h}" rx="8" fill="#fff7ed" stroke="{COL["POWER"]}" stroke-width="1.4"/>')
    out.append(f'<text x="{x_vb + 8}" y="{vb_y + 20}" font-size="12" font-weight="600" fill="{INK}">Reseau VBAT</text>')
    out.append(f'<text x="{x_vb + 8}" y="{vb_y + 36}" font-size="11" fill="{QUIET}">Batterie : {vb_src.cap_a:.0f} A max.</text>')
    for i, t in enumerate(vb_lines):
        out.append(f'<text x="{x_vb + 8}" y="{vb_y + 54 + 15 * i}" font-size="11" fill="{INK}">{esc(t)}</text>')
    out.append(f'<path d="M{x_bat + colw} {vb_y + 35}H{x_vb}" stroke="{COL["POWER"]}" stroke-width="2" fill="none"/>')
    for (net, src_ref, src, lines, typ, peak, y0, h) in placed:
        ok = peak <= src.cap_a and typ <= checks.DERATE * src.cap_a
        tot_t, tot_p = f"{typ:.2f}".replace(".", ","), f"{peak:.2f}".replace(".", ",")
        out.append(f'<rect x="{x_rail}" y="{y0}" width="340" height="{h}" rx="8" fill="#f9fafb" stroke="{COL["POWER"] if ok else "#7f1d1d"}" stroke-width="{1.4 if ok else 2.4}"/>')
        out.append(f'<text x="{x_rail + 8}" y="{y0 + 20}" font-size="12" font-weight="600" fill="{INK}">{esc(net.name)} : {src.level:g} V</text>')
        out.append(f'<text x="{x_rail + 8}" y="{y0 + 36}" font-size="11" fill="{QUIET}">Source {esc(src_ref)}, {src.cap_a:.1f} A max.</text>')
        for i, t in enumerate(lines):
            out.append(f'<text x="{x_rail + 8}" y="{y0 + 54 + 15 * i}" font-size="11" fill="{INK}">{esc(t)}</text>')
        out.append(f'<text x="{x_rail + 8}" y="{y0 + h - 8}" font-size="11" font-weight="600" fill="{INK if ok else "#7f1d1d"}">Total : {tot_t} A, pointe {tot_p} A</text>')
        out.append(f'<path d="M{x_vb + 260} {vb_y + 30}H{x_rail - 20}V{y0 + 28}H{x_rail}" stroke="{COL["POWER"]}" stroke-width="1.6" fill="none"/>')
        out.append(f'<text x="{x_rail - 24}" y="{y0 + 22}" font-size="11" text-anchor="end" fill="{INK}">via {esc(src_ref)}</text>')
    out.append(f'<text x="24" y="{H - 22}" font-size="11" fill="{QUIET}">Courants a confirmer sur fiche. Regle : moyenne sous 70 % de la capacite, pointe sous la capacite. Masse commune en etoile.</text>')
    out.append("</svg>")
    return "\n".join(out)


def pin_rows(design, ref):
    part = design.parts[ref]
    rows = []
    for net in design.nets:
        for (r, pn) in net.nodes:
            if r != ref:
                continue
            others = [f"{o}.{p}" for (o, p) in net.nodes if o != ref]
            rows.append((pn, PIN_FUNCS.get(pn, ""), net.name, ", ".join(others[:3]), net.proto or ("alimentation" if net.kind == "power" else ""), part.pin(pn).level, net.optional))
    wired = {r[0] for r in rows}
    for p in part.pins:
        if p.name not in wired:
            rows.append((p.name, PIN_FUNCS.get(p.name, ""), "non relie", "", "", p.level, False))
    return rows


def pinout_svg(design, ref):
    part = design.parts[ref]
    rows = pin_rows(design, ref)
    notes = [f.msg for f in checks.check_esp32(design) if f.msg.startswith(ref + ".")]
    heads = ("Broche", "Fonction", "Reseau", "Relie a", "Protocole", "Niveau")
    xs = (24, 100, 270, 400, 570, 770)
    W = 860
    H = 90 + 26 * len(rows) + 18 * len(notes) + 50
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Segoe UI, Arial, sans-serif" role="img" aria-label="{esc(part.label)} : broches utilisees">',
           '<rect width="100%" height="100%" fill="#ffffff"/>',
           f'<text x="24" y="24" font-size="15" font-weight="600" fill="{INK}">{esc(part.label)} ({esc(ref)}) : broches utilisees</text>',
           f'<text x="24" y="44" font-size="11" fill="{QUIET}">{esc(design.title)}</text>']
    y = 70
    for x, t in zip(xs, heads):
        out.append(f'<text x="{x}" y="{y}" font-size="11" font-weight="600" fill="{INK}">{t}</text>')
    out.append(f'<line x1="24" y1="{y + 6}" x2="{W - 24}" y2="{y + 6}" stroke="{LINE}"/>')
    for pn, fn, nn, peer, proto, lvl, opt in rows:
        y += 26
        vals = (pn, fn, nn + (" (option)" if opt else ""), peer, proto, f"{lvl:g} V")
        for x, t in zip(xs, vals):
            out.append(f'<text x="{x}" y="{y}" font-size="11.5" fill="{INK}">{esc(t)}</text>')
        out.append(f'<line x1="24" y1="{y + 8}" x2="{W - 24}" y2="{y + 8}" stroke="#e5e7eb"/>')
    y += 34
    for n in notes:
        out.append(f'<text x="24" y="{y}" font-size="11" fill="{QUIET}">{esc(n)}</text>')
        y += 18
    out.append("</svg>")
    return "\n".join(out)


def system_svg():
    """Vue d'ensemble des liaisons radio, avec les reglages controles par hw/legal.py."""
    from . import legal
    L = {l.name.split(" (")[0]: l for l in legal.links()}
    elrs, lora, bal = (L["Commande et telemetrie ELRS 2,4 GHz"], L["Liaison LoRa inter-drones"],
                       next(l for l in legal.links() if l.name.startswith("Balise")))
    boxes = {"SOL": (24, 150, 250, 170, "Poste au sol", ["Radiocommande RadioMaster Pocket (ELRS)", "PC : station sol, par le Wi-Fi du Backpack de la Pocket", "Telemetrie MAVLink portee par la liaison ELRS"]),
             "D1": (400, 30, 270, 150, "Drone 1 : reconnaissance", ["Controleur de vol ArduPilot", "Raspberry Pi 5 + IA : perception, plan", "Carte LoRa, balise ESP32 (position du controleur)"]),
             "D2": (400, 290, 270, 150, "Drone 2 : largage", ["Controleur de vol ArduPilot", "Carte LoRa : recoit le plan du drone 1", "Balise ESP32, servo de largage"]),
             "OBS": (790, 160, 190, 150, "Observateur", ["Recepteur de signalement", "(autorite, application)", "Reception seule"])}
    W, H = 1010, 480
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Segoe UI, Arial, sans-serif" role="img" aria-label="Liaisons radio des deux drones">',
           '<rect width="100%" height="100%" fill="#ffffff"/>',
           f'<text x="24" y="24" font-size="15" font-weight="600" fill="{INK}">Liaisons radio du systeme et reglages controles</text>']
    def line(x1, y1, x2, y2, col, dash=False, mid=None):
        d = f"M{x1} {y1}L{x2} {y2}" if mid is None else f"M{x1} {y1}H{mid}V{y2}H{x2}"
        out.append(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="2"' + (' stroke-dasharray="6 4"' if dash else "") + "/>")
    def label(x, y, lines):
        for i, t in enumerate(lines):
            w = len(t) * 6.0 + 6
            out.append(f'<rect x="{x - w / 2:.1f}" y="{y + 14 * i - 10}" width="{w:.1f}" height="13" fill="#ffffff" fill-opacity="0.9"/>')
            out.append(f'<text x="{x}" y="{y + 14 * i}" font-size="11" text-anchor="middle" fill="{INK}">{esc(t)}</text>')
    line(274, 200, 400, 100, "#2563eb", mid=337)
    line(274, 250, 400, 360, "#2563eb", mid=312)
    line(535, 180, 535, 290, "#15803d")
    out.append('<path d="M670 100H880V160" fill="none" stroke="#c2410c" stroke-width="2"/>')
    out.append('<path d="M670 360H880V310" fill="none" stroke="#c2410c" stroke-width="2"/>')
    label(337, 78, [f"ELRS 2,4 GHz, {elrs.tx_dbm:.0f} dBm", "commande + telemetrie"])
    label(312, 392, [f"ELRS 2,4 GHz, {elrs.tx_dbm:.0f} dBm", "commande + telemetrie"])
    label(535, 238, [f"LoRa 869,525 MHz, {lora.tx_dbm:.0f} dBm, 10 % au plus", "MAVLink TUNNEL"])
    label(775, 76, [f"Wi-Fi canal 6, {bal.tx_dbm:.0f} dBm", "balise (inhibee par defaut)"])
    label(775, 386, [f"Wi-Fi canal 6, {bal.tx_dbm:.0f} dBm", "balise (inhibee par defaut)"])
    for k, (x, y, w, h, title, lines) in boxes.items():
        out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="#f9fafb" stroke="{LINE}" stroke-width="1.2"/>')
        out.append(f'<text x="{x + 10}" y="{y + 22}" font-size="12.5" font-weight="600" fill="{INK}">{esc(title)}</text>')
        for i, t in enumerate(lines):
            out.append(f'<text x="{x + 10}" y="{y + 46 + 18 * i}" font-size="11" fill="{QUIET}">{esc(t)}</text>')
    out.append(f'<text x="24" y="{H - 22}" font-size="11" fill="{QUIET}">Puissances conduites reglees ; limites et marges dans out/controles.md. Antennes supposees de 2 dBi (a mesurer).</text>')
    out.append("</svg>")
    return "\n".join(out)
