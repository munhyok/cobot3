"""측면 정사영 미리보기: 실루엣 안 픽셀마다 (t, phi) 를 구해 albedo 를 읽고, 노멀맵 + 간단 조명으로 음영."""
import json, sys
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, '/home/rokey/Desktop/cobot3/ros_ws/src/Hoteasik/isaac/strawberry_asset')
from berry_shape import profile_radius, class_shape, SHAPE_CLASS_NAMES
from berry_texture import make_textures
S = 4.0e3  # px per m
tiles = []
for k, name in enumerate(SHAPE_CLASS_NAMES):
    s = class_shape(name, 0.036)
    tex = make_textures(s, 0.95, np.random.default_rng(k), 1024)
    alb = tex.albedo.astype(float) / 255; nrm = tex.normal.astype(float) / 127.5 - 1
    W = int(2 * s.radius * S) + 20; H = int(s.length * S) + 20
    img = np.ones((H, W, 3))
    zz = (np.arange(H) - 10) / S; xx = (np.arange(W) - W / 2) / S
    for i, z in enumerate(zz):
        t = z / s.length
        if t <= 0 or t >= 1: continue
        r = float(profile_radius(s, t))
        dr = (float(profile_radius(s, min(t + 1e-3, 1))) - float(profile_radius(s, max(t - 1e-3, 0)))) / (2e-3 * s.length)
        for j, x in enumerate(xx):
            if abs(x) >= r: continue
            phi = np.arcsin(x / r)  # 정면 phi = 0
            u = (phi / (2 * np.pi)) % 1.0
            row = min(int(t * 1024), 1023); col = min(int(u * 1024), 1023)
            # 기하 노멀 (카메라 -y 방향에서 봄): 반경 방향 (sin phi, -cos phi) + 기울기
            ng = np.array([np.sin(phi), -np.cos(phi), -dr]); ng /= np.linalg.norm(ng)
            tu = np.array([np.cos(phi), np.sin(phi), 0.0]); tv = np.array([0, 0, 1.0]) + dr * np.array([np.sin(phi), -np.cos(phi), 0]); tv /= np.linalg.norm(tv)
            nt = nrm[row, col]; n = nt[0] * tu + nt[1] * tv + nt[2] * ng; n /= np.linalg.norm(n)
            L = np.array([-0.4, -0.8, -0.45]); L /= np.linalg.norm(L)
            V = np.array([0, -1.0, 0]); Hh = (L + V) / np.linalg.norm(L + V)
            diff = max(n @ L, 0) * 0.85 + 0.2
            spec = max(n @ Hh, 0) ** 80 * 0.9
            img[i, j] = np.clip(alb[row, col] * diff + spec, 0, 1)
    tiles.append((name, img))
Wt = sum(t[1].shape[1] + 20 for t in tiles); Ht = max(t[1].shape[0] for t in tiles) + 30
sheet = Image.new('RGB', (Wt, Ht), 'white'); d = ImageDraw.Draw(sheet); x = 10
for name, img in tiles:
    sheet.paste(Image.fromarray((img * 255).astype(np.uint8)), (x, 5)); d.text((x, Ht - 20), name, fill='black'); x += img.shape[1] + 20
sheet.save(sys.argv[1]); print(sheet.size)
