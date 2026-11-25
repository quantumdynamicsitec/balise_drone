#!/usr/bin/env python3
"""T7 : la carte diffuse le reseau neutre BALISE-TEST-XXXX ; le scan Wi-Fi de Windows doit le voir.
Operations cote Windows : demande de scan (WlanScan) puis lecture (netsh wlan show networks). Aucun reglage n'est modifie."""
import ctypes, re, subprocess, sys, time, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from verify_board import SerialLink


def wlan_scan():
    """Demande un nouveau scan sur chaque interface Wi-Fi (lecture seule). Renvoie le nombre d'interfaces sollicitees."""
    try:
        from ctypes import wintypes
        api = ctypes.windll.wlanapi
    except (AttributeError, OSError, ImportError):
        return 0
    handle, ver = wintypes.HANDLE(), wintypes.DWORD()
    if api.WlanOpenHandle(2, None, ctypes.byref(ver), ctypes.byref(handle)) != 0:
        return 0
    n = 0
    plist = ctypes.c_void_p()
    try:
        if api.WlanEnumInterfaces(handle, None, ctypes.byref(plist)) == 0:
            count = ctypes.c_uint32.from_address(plist.value).value
            for i in range(count):
                guid = (ctypes.c_ubyte * 16).from_address(plist.value + 8 + i * 532)
                if api.WlanScan(handle, ctypes.byref(guid), None, None, None) == 0:
                    n += 1
            api.WlanFreeMemory(plist)
    finally:
        api.WlanCloseHandle(handle, None)
    return n


def scan_text():
    return subprocess.run(["netsh", "wlan", "show", "networks", "mode=bssid"], capture_output=True, text=True, errors="replace").stdout


def main(port):
    link = SerialLink(port)
    r = link.cmd({"cmd": "radio_test"})
    print("Carte :", r)
    if not r.get("ok"):
        return 1
    ssid, found, t0 = r["ssid"], False, time.time()
    while time.time() - t0 < 27:
        n = wlan_scan()
        time.sleep(3)
        out = scan_text()
        if ssid in out:
            found = True
            print(f"T7 : reseau {ssid} VISIBLE apres {time.time() - t0:.0f} s (scan demande sur {n} interface(s))")
            print(re.sub(r"\n\s*\n", "\n", out[out.index(ssid):][:520]))
            break
        print(f"... pas encore visible ({time.time() - t0:.0f} s, interfaces sollicitees : {n})")
    try:
        print("Arret :", link.cmd({"cmd": "radio_test_stop"}, wait=2, tries=1))
    except TimeoutError:
        print("Arret : la carte a deja coupe le reseau neutre (limite de 30 s)")
    try:
        st = link.cmd({"cmd": "status"})
        print("Etat final :", {k: st[k] for k in ("radio_test", "rf_enabled", "emitted")})
    except TimeoutError:
        print("Etat final : pas de reponse")
    print("RESULTAT T7 :", "reussi" if found else "ECHEC (reseau non vu ; verifier que le Wi-Fi du PC est actif)")
    return 0 if found else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
