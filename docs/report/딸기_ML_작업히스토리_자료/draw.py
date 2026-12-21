import sys, cv2
from pathlib import Path
import numpy as np
ML = Path(__file__).resolve().parents[3] / "ros_ws" / "src" / "Hoteasik" / "ml"  # cobot3 판 코드
sys.path[:0] = [str(ML), str(ML / "evaluation")]
from ultralytics import YOLO
from ultralytics.data.utils import img2label_paths
from strawberry_common import DATASETS, METRICS, list_images, read_yolo
from evaluate import box_iou, size_bin, dataset_of
out = METRICS / "miss"; out.mkdir(parents=True, exist_ok=True)
model = YOLO(sys.argv[1]); n = 0; tiles = []
for p in list_images(DATASETS / "s2" / "images" / "val"):
    if dataset_of(p) != "imanlab": continue
    g = np.array(read_yolo(Path(img2label_paths([str(p)])[0])), dtype=float).reshape(-1, 5)
    im = cv2.imread(str(p)); H, W = im.shape[:2]
    gxy = np.stack([(g[:,1]-g[:,3]/2)*W,(g[:,2]-g[:,4]/2)*H,(g[:,1]+g[:,3]/2)*W,(g[:,2]+g[:,4]/2)*H],1)
    sb = size_bin(gxy, W, H)
    if not any(b == "10to70" and c == 0 for b, c in zip(sb, g[:, 0])): continue
    r = model.predict(str(p), conf=0.05, verbose=False)[0]
    for (x1,y1,x2,y2), c, b in zip(gxy.astype(int), g[:,0], sb):
        cv2.rectangle(im, (x1,y1), (x2,y2), (0,255,0) if c == 0 else (255,255,0), 3 if b == "10to70" else 1)
    for (x1,y1,x2,y2), c, k in zip(r.boxes.xyxy.cpu().numpy().astype(int), r.boxes.conf.cpu().numpy(), r.boxes.cls.cpu().numpy()):
        col = (0,0,255) if k == 0 else (255,0,255)
        cv2.rectangle(im, (x1,y1), (x2,y2), col, 1); cv2.putText(im, f"{c:.2f}", (x1, y2+15), 0, 0.5, col, 1)
    tiles.append(cv2.resize(im, (480, int(480*H/W)))); n += 1
    if n == 8: break
h = min(t.shape[0] for t in tiles); tiles = [t[:h] for t in tiles]
cv2.imwrite(str(out / "imanlab_small_ripe.jpg"), np.vstack([np.hstack(tiles[i:i+4]) for i in (0, 4)]))
print(n, [t.shape for t in tiles[:1]])
