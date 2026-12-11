import sys
from pathlib import Path
import numpy as np
ML = Path(__file__).resolve().parents[3] / "ros_ws" / "src" / "Hoteasik" / "ml"  # cobot3 판 코드
sys.path[:0] = [str(ML), str(ML / "evaluation")]
from ultralytics import YOLO
from ultralytics.data.utils import img2label_paths
from strawberry_common import DATASETS, list_images, read_yolo, image_size
from evaluate import box_iou, size_bin, dataset_of
root = DATASETS / "s2"
imgs = list_images(root / "images" / "val")
for w in sys.argv[1:]:
    model = YOLO(w); out = {}
    for i in range(0, len(imgs), 16):
        chunk = imgs[i:i+16]
        for p, r in zip(chunk, model.predict([str(x) for x in chunk], conf=0.001, verbose=False)):
            W, H = image_size(p)
            g = np.array(read_yolo(Path(img2label_paths([str(p)])[0])), dtype=float).reshape(-1, 5)
            if not len(g): continue
            gxy = np.stack([(g[:,1]-g[:,3]/2)*W,(g[:,2]-g[:,4]/2)*H,(g[:,1]+g[:,3]/2)*W,(g[:,2]+g[:,4]/2)*H],1)
            pxy = r.boxes.xyxy.cpu().numpy(); pc = r.boxes.conf.cpu().numpy(); pk = r.boxes.cls.cpu().numpy()
            iou = box_iou(gxy, pxy)
            for j, (b, cl) in enumerate(zip(size_bin(gxy, W, H), g[:, 0].astype(int))):
                m = iou[j] >= 0.5
                # 같은 클래스로 IoU≥0.5인 예측 중 최고 conf
                s = pc[m & (pk == cl)].max() if (m & (pk == cl)).any() else 0.0
                out.setdefault((b, dataset_of(p), cl), []).append(s)
    print(Path(w).parts[-3])
    for k in sorted(out):
        if k[0] == "lt10": continue
        v = np.array(out[k])
        print(f"  {k[0]:7} {k[1]:8} {'ripe' if k[2]==0 else 'unripe':6} n={len(v):3}  정답클래스 최고conf 중앙값 {np.median(v):.2f}  "
              f"≥0.5 {np.mean(v>=0.5):.2f}  ≥0.3 {np.mean(v>=0.3):.2f}  ≥0.2 {np.mean(v>=0.2):.2f}")
