"""10~70px 정답 ripe 중 conf0.5에서 놓친 것의 원인 분류 + train/val 크기 분포."""
import sys
from collections import Counter
from pathlib import Path
import numpy as np
ML = Path(__file__).resolve().parents[3] / "ros_ws" / "src" / "Hoteasik" / "ml"  # cobot3 판 코드
sys.path[:0] = [str(ML), str(ML / "evaluation")]
from ultralytics import YOLO
from ultralytics.data.utils import img2label_paths
from strawberry_common import DATASETS, list_images, read_yolo, image_size
from evaluate import box_iou, size_bin, dataset_of

root = DATASETS / "s2"
# 크기 분포
for split in ["train", "val"]:
    c = Counter()
    for p in list_images(root / "images" / split):
        W, H = image_size(p)
        g = np.array(read_yolo(Path(img2label_paths([str(p)])[0])), dtype=float).reshape(-1, 5)
        if not len(g): continue
        xy = np.stack([(g[:,1]-g[:,3]/2)*W,(g[:,2]-g[:,4]/2)*H,(g[:,1]+g[:,3]/2)*W,(g[:,2]+g[:,4]/2)*H],1)
        for b, cl in zip(size_bin(xy, W, H), g[:,0].astype(int)):
            c[(dataset_of(p), b, "ripe" if cl == 0 else "unripe")] += 1
    print(split, sorted(c.items()))

model = YOLO(sys.argv[1])
imgs = list_images(root / "images" / "val")
cause = Counter(); ious = []
for i in range(0, len(imgs), 16):
    chunk = imgs[i:i+16]
    for p, r in zip(chunk, model.predict([str(x) for x in chunk], conf=0.001, verbose=False)):
        W, H = image_size(p)
        g = np.array(read_yolo(Path(img2label_paths([str(p)])[0])), dtype=float).reshape(-1, 5)
        if not len(g): continue
        gxy = np.stack([(g[:,1]-g[:,3]/2)*W,(g[:,2]-g[:,4]/2)*H,(g[:,1]+g[:,3]/2)*W,(g[:,2]+g[:,4]/2)*H],1)
        pxy = r.boxes.xyxy.cpu().numpy(); pc = r.boxes.conf.cpu().numpy(); pk = r.boxes.cls.cpu().numpy()
        iou = box_iou(gxy, pxy)
        for j, (b, cl) in enumerate(zip(size_bin(gxy, W, H), g[:,0])):
            if b != "10to70" or cl != 0: continue
            hi = (pc >= 0.5) & (pk == 0)
            best_hi = iou[j][hi].max() if hi.any() else 0
            if best_hi >= 0.5:
                continue  # 잡음 (대략, 1:1 매칭 무시)
            best_any = iou[j].max() if len(pc) else 0
            k = iou[j].argmax() if len(pc) else -1
            ds = dataset_of(p)
            if best_hi >= 0.3: cause[(ds, "conf≥0.5 박스 있음, IoU 0.3~0.5 (위치/라벨 오차)")] += 1
            elif best_any >= 0.5 and pc[k] < 0.5: cause[(ds, "IoU≥0.5 박스 있음, conf<0.5 (확신 부족)")] += 1
            elif best_any >= 0.5 and pk[k] == 1: cause[(ds, "unripe로 예측")] += 1
            else: cause[(ds, "근처 박스 없음/IoU<0.5 (아예 못 찾음)")] += 1
            ious.append(best_any)
for k, v in sorted(cause.items()): print(v, k)
print("놓친 것 최대 IoU 분포(any conf):", np.percentile(ious, [25, 50, 75]).round(2) if ious else None)
