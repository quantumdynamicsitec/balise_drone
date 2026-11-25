#!/usr/bin/env python3
"""Genere app/assets/balise.ico par programme (Pillow) : balise stylisee, pas de logo existant."""
import os
from PIL import Image, ImageDraw
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
S = 256
im = Image.new("RGBA", (S, S), (0, 0, 0, 0))
d = ImageDraw.Draw(im)
d.rounded_rectangle((8, 8, S - 8, S - 8), radius=48, fill=(24, 40, 72, 255))
d.ellipse((108, 108, 148, 148), fill=(255, 190, 40, 255))
for r in (44, 76, 108):
    d.arc((128 - r, 128 - r, 128 + r, 128 + r), start=-50, end=50, fill=(255, 190, 40, 255), width=10)
    d.arc((128 - r, 128 - r, 128 + r, 128 + r), start=130, end=230, fill=(255, 190, 40, 255), width=10)
os.makedirs(os.path.join(ROOT, "app", "assets"), exist_ok=True)
im.save(os.path.join(ROOT, "app", "assets", "balise.ico"), sizes=[(16, 16), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
print("genere : app/assets/balise.ico")
