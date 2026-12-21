"""생성된 딸기 20개를 위에서 본 단면(가장 넓은 높이)으로 그린다.

실행: python3 draw_topview.py <assets/strawberries 폴더> <출력.png>
"""
import json
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, "/home/rokey/Desktop/cobot3/ros_ws/src/Hoteasik/isaac/strawberry_asset")
from berry_shape import cross_section, profile_radius, sample_shape  # noqa: E402

meta = json.load(open(f"{sys.argv[1]}/berries.json"))
img = Image.new("RGB", (10 * 110, 2 * 150), "white")
d = ImageDraw.Draw(img)
phi = np.linspace(0, 2 * np.pi, 360, endpoint=False)
for i, b in enumerate(meta["berries"]):
    s = sample_shape(np.random.default_rng(b["seed"]), classes=[b["shape_class"]])  # make_berries 와 같은 난수 순서
    t = np.linspace(0, 1, 400)
    r = profile_radius(s, t[np.argmax(profile_radius(s, t))]) * cross_section(s, phi) * 1500
    cx, cy = 55 + 110 * (i % 10), 70 + 150 * (i // 10)
    d.polygon([(cx + x * np.cos(p), cy - x * np.sin(p)) for x, p in zip(r, phi)], fill=(200, 30, 40))
    d.text((cx - 45, cy + 55), f"{b['name'][-3:]} {max(b['length'], 2 * b['max_radius']) * 1000:.0f}mm", fill="black")
img.save(sys.argv[2])
