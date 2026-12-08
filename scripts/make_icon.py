"""Draws the MagCraft icon (stylised motor cross-section) and writes .png, .ico and .icns."""
import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw

root = Path(__file__).resolve().parent.parent
N = 1024
img = Image.new("RGBA", (N, N), (0, 0, 0, 0))
d = ImageDraw.Draw(img)
c = N / 2
# rounded square background
d.rounded_rectangle([40, 40, N - 40, N - 40], radius=210, fill=(24, 30, 38, 255))
# stator ring with slots
R1, R0 = 400, 300
d.ellipse([c - R1, c - R1, c + R1, c + R1], fill=(130, 140, 152, 255))
d.ellipse([c - R0, c - R0, c + R0, c + R0], fill=(24, 30, 38, 255))
slots = 12
phase = [(240, 146, 62), (232, 212, 92), (150, 116, 224)]
for k in range(slots):
    a = 2 * math.pi * k / slots
    w = 0.16
    pts = []
    for r, s in ((R0 - 4, -w * 0.55), (R0 + 75, -w), (R0 + 75, w), (R0 - 4, w * 0.55)):
        pts.append((c + r * math.cos(a + s), c + r * math.sin(a + s)))
    d.polygon(pts, fill=phase[k % 3] + (255,))
# rotor
Rr = 270
d.ellipse([c - Rr, c - Rr, c + Rr, c + Rr], fill=(150, 158, 170, 255))
poles = 8
for k in range(poles):
    a = 2 * math.pi * (k + 0.5) / poles
    col = (214, 64, 64, 255) if k % 2 == 0 else (62, 112, 214, 255)
    for side in (-1, 1):
        p0 = (c + 150 * math.cos(a + side * 0.06), c + 150 * math.sin(a + side * 0.06))
        p1 = (c + 238 * math.cos(a + side * 0.30), c + 238 * math.sin(a + side * 0.30))
        d.line([p0, p1], fill=col, width=34)
d.ellipse([c - 70, c - 70, c + 70, c + 70], fill=(24, 30, 38, 255))
# sweep arc accent
d.arc([c - 455, c - 455, c + 455, c + 455], start=200, end=340, fill=(51, 189, 178, 255), width=26)
out = root / "packaging"
img.save(out / "icon.png")
img.resize((256, 256), Image.LANCZOS).save(root / "docs" / "img" / "icon.png")
img.save(out / "windows" / "magcraft.ico", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
img.save(out / "macos" / "MagCraft.icns")
print("icons written")
