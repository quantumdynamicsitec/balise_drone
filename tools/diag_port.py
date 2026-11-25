#!/usr/bin/env python3
"""Diagnostic de demarrage : reset par RTS, lecture brute a 115200 puis a 74880 bauds (messages du ROM), puis commande hello.
N'envoie aucune commande d'emission."""
import sys, time
import serial


def dump(port, baud, secs, reset=True):
    s = serial.Serial(port, baud, timeout=0.2)
    s.setDTR(False)
    if reset:
        s.setRTS(True); time.sleep(0.15); s.setRTS(False)
    end = time.time() + secs
    data = b""
    while time.time() < end:
        data += s.read(512)
    s.close()
    return data


port = sys.argv[1]
for baud in (115200, 74880):
    d = dump(port, baud, 5)
    print(f"--- {baud} bauds : {len(d)} octets")
    print(d.decode("utf-8", errors="replace")[:1500])
s = serial.Serial(port, 115200, timeout=0.5)
time.sleep(1.5)
s.reset_input_buffer()
s.write(b'{"cmd":"hello"}\n')
t = time.time() + 3
buf = b""
while time.time() < t:
    buf += s.read(256)
print("--- reponse a hello :", buf.decode(errors="replace")[:600] or "(rien)")
