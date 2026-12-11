"""중복 점검 + 분할 + 학습용 데이터셋 구성 (계획 4.3, 5.2).

1) 변환된 모든 이미지(datasets/src/*)에 지각 해시(phash)를 계산해 거의 같은 사진(해밍 거리 ≤ --ham)을 찾는다.
2) 같은 그룹(meta.csv group) 또는 중복끼리 묶어 같은 분할에 둔다.
   - strawdi: 공식 분할(train/val/test) 사용
   - yurdakul: 전부 test_cross (학습에 넣지 않음, 6.4)
   - 나머지: 그룹 단위로 train 70 / val 15 / test 15 (--seed)
   - 한 그룹에 여러 분할이 섞이면 test > val > train 순으로 더 엄격한 쪽을 따른다
3) 데이터셋 구성 (이미지는 심볼릭 링크):
   datasets/s1/  1클래스 strawberry ← strawdi + luke + imanlab   (S1 사전 학습)
   datasets/s2/  2클래스 ripe/unripe ← luke + imanlab            (S2 미세 조정)
   datasets/test_cross/  2클래스 ← yurdakul                       (교차 데이터 평가)
   각각 datasets/<이름>.yaml 생성

4) SHA256 목록 (재현성·무결성, 흐름도 4.5 TR1·TR3): 구성된 데이터셋의 이미지(링크가 가리키는 원본)와
   라벨 파일의 SHA256을 적는다. 데이터셋마다 지문(정렬한 목록 전체의 SHA256)을 만들어 yaml 첫 줄 주석에 넣는다.
   E0·E1·E2가 같은 지문이면 정확히 같은 파일로 학습한 것이다.
   ※ phash(1번)와 목적이 다르다: phash = 눈에 같은 사진(누수 방지), SHA256 = 바이트까지 같은 파일.

결과: datasets/splits.csv, datasets/duplicates.csv, datasets/manifest_sha256.csv

사용: python data/build_splits.py [--ham 5] [--seed 0]
      python data/build_splits.py --manifest-only   # 분할은 그대로 두고 4)만 (학습 중에도 안전)
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import random
import shutil
from collections import defaultdict
from pathlib import Path

import numpy as np

from strawberry_common import DATASETS, FLIP_IDX, KPT_SHAPE, NAMES_1CLS, NAMES_2CLS, SRC, read_meta, read_yolo, write_yolo

PRIORITY = {"test_cross": 4, "test": 3, "val": 2, "train": 1, "": 0}
S1_SETS, S2_SETS, CROSS_SETS = ("strawdi", "luke", "imanlab"), ("luke", "imanlab"), ("yurdakul",)
KPT_SETS = ("imanlab",)  # 키포인트 정답이 있는 데이터셋 (Pose mAP는 이것만으로, 설계 5.4)


def phash_all(paths: list[str]) -> np.ndarray:
    import imagehash
    from PIL import Image

    out = np.zeros(len(paths), dtype=np.uint64)
    for i, p in enumerate(paths):
        with Image.open(p) as im:
            out[i] = np.uint64(int(str(imagehash.phash(im)), 16))
        if (i + 1) % 500 == 0:
            print(f"  phash {i + 1}/{len(paths)}")
    return out


def near_pairs(h: np.ndarray, ham: int, chunk: int = 512):
    """해밍 거리 ≤ ham 인 (i, j, d) 쌍 (i < j)."""
    hb = h.view(np.uint8).reshape(-1, 8)
    for s in range(0, len(h), chunk):
        x = np.bitwise_xor(hb[s : s + chunk, None, :], hb[None, :, :])
        d = np.unpackbits(x, axis=2).sum(axis=2)
        for a, b in zip(*np.nonzero(d <= ham)):
            i, j = s + a, b
            if i < j:
                yield i, j, int(d[a, b])


class UF:
    def __init__(self, n):
        self.p = list(range(n))

    def find(self, a):
        while self.p[a] != a:
            self.p[a] = self.p[self.p[a]]
            a = self.p[a]
        return a

    def union(self, a, b):
        self.p[self.find(a)] = self.find(b)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_manifest():
    """datasets/{s1,s2,test_cross}의 이미지·라벨 SHA256 → manifest_sha256.csv, 데이터셋별 지문 → yaml 첫 줄."""
    rows = []
    for name in ("s1", "s2", "test_cross"):
        root = DATASETS / name
        if not (root / "images").is_dir():
            continue
        for img in sorted((root / "images").glob("*/*")):
            split = img.parent.name
            lab = root / "labels" / split / f"{img.stem}.txt"
            rows.append({"set": name, "split": split, "id": img.stem,
                         "image_sha256": sha256_file(img.resolve()),
                         "label_sha256": sha256_file(lab) if lab.exists() else "",
                         "orig": str(img.resolve())})
        print(f"  sha256 {name}: {sum(r['set'] == name for r in rows)}장")
    if not rows:
        raise SystemExit("datasets/s1, s2, test_cross 가 없음. 먼저 분할을 만든다")
    with open(DATASETS / "manifest_sha256.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for name in sorted({r["set"] for r in rows}):
        lines = sorted(f"{r['split']} {r['id']} {r['image_sha256']} {r['label_sha256']}" for r in rows if r["set"] == name)
        fp = hashlib.sha256("\n".join(lines).encode()).hexdigest()
        y = DATASETS / f"{name}.yaml"
        body = [l for l in y.read_text().splitlines() if not l.startswith("# sha256 ")]
        y.write_text("\n".join([f"# sha256 {fp}  (data/build_splits.py 4: 정렬한 split·id·이미지·라벨 SHA256 목록의 SHA256)"] + body) + "\n")
        # 바이트까지 같은 이미지 (phash 중복과 별개로 센다)
        by_hash = defaultdict(list)
        for r in rows:
            if r["set"] == name:
                by_hash[r["image_sha256"]].append(r)
        same = [v for v in by_hash.values() if len(v) > 1]
        cross = sum(len({r["split"] for r in v}) > 1 for v in same)
        print(f"[{name}] 지문 {fp[:16]}…  바이트까지 같은 이미지 묶음 {len(same)}개 (분할을 넘는 것 {cross}개)")
    print(f"→ {DATASETS / 'manifest_sha256.csv'}")


def build(name: str, rows: list[dict], names: dict[int, str], to_single: bool, kpt: bool):
    """kpt=True → 라벨 14칸(키포인트 없는 데이터셋은 0), yaml에 kpt_shape·flip_idx (포즈 S2·교차)."""
    out = DATASETS / name
    if out.exists():
        shutil.rmtree(out)
    counts = defaultdict(int)
    for r in rows:
        split = "test" if r["split"] == "test_cross" else r["split"]
        src_img = next((SRC / r["dataset"] / "images").glob(f"{r['id']}.*"))
        img = out / "images" / split / src_img.name
        img.parent.mkdir(parents=True, exist_ok=True)
        img.symlink_to(Path(r["orig"]))
        labels = read_yolo(SRC / r["dataset"] / "labels" / f"{r['id']}.txt", with_kpt=kpt)
        if to_single:
            labels = [(0, *b[1:]) for b in labels]
        write_yolo(out / "labels" / split / f"{r['id']}.txt", labels)
        counts[split] += 1
    splits = sorted(counts)
    yaml_lines = [f"path: {out}"] + [f"{s}: images/{s}" for s in splits]
    if "val" not in counts and "test" in counts:  # test_cross: val도 test를 가리킴
        yaml_lines.append("val: images/test")
    if "train" not in counts and "test" in counts:  # Ultralytics가 train 키를 요구 (평가 전용이라 안 씀)
        yaml_lines.append("train: images/test")
    if kpt:
        yaml_lines += [f"kpt_shape: {KPT_SHAPE}", f"flip_idx: {FLIP_IDX}"]
    yaml_lines += ["names:"] + [f"  {k}: {v}" for k, v in names.items()]
    (DATASETS / f"{name}.yaml").write_text("\n".join(yaml_lines) + "\n")
    print(f"[{name}] " + ", ".join(f"{s} {counts[s]}장" for s in splits) + f" → {DATASETS / name}.yaml")


def build_kpt_subset(name: str, rows: list[dict], names: dict[int, str]):
    """build(name) 결과 중 KPT_SETS 이미지만 가리키는 목록 <name>_kpt_<split>.txt와 <name>_kpt.yaml.
    키포인트 정답이 없는 딸기(Luke)는 Pose mAP에서 OKS 0 → 놓침으로 처리되므로 따로 잰다 (evaluate.py)."""
    for old in DATASETS.glob(f"{name}_kpt*"):
        old.unlink()
    by_split = defaultdict(list)
    for r in rows:
        if r["dataset"] in KPT_SETS:
            split = "test" if r["split"] == "test_cross" else r["split"]
            img = next((DATASETS / name / "images" / split).glob(f"{r['id']}.*"))
            by_split[split].append(str(img))  # resolve 안 함: 경로의 /images/ → /labels/로 라벨을 찾는다
    if not by_split:
        return
    lists = {}
    for split, imgs in sorted(by_split.items()):
        lists[split] = DATASETS / f"{name}_kpt_{split}.txt"
        lists[split].write_text("\n".join(sorted(imgs)) + "\n")
    first = next(iter(lists.values()))
    yaml_lines = [f"path: {DATASETS / name}"] + [f"{s}: {f}" for s, f in lists.items()]
    for k in ("train", "val"):  # Ultralytics가 요구하는 키 (평가에는 안 씀)
        if k not in lists:
            yaml_lines.append(f"{k}: {lists.get('test', first)}")
    yaml_lines += [f"kpt_shape: {KPT_SHAPE}", f"flip_idx: {FLIP_IDX}", "names:"] + [f"  {k}: {v}" for k, v in names.items()]
    (DATASETS / f"{name}_kpt.yaml").write_text("\n".join(yaml_lines) + "\n")
    print(f"[{name}_kpt] " + ", ".join(f"{s} {len(v)}장" for s, v in sorted(by_split.items())) + f" ({', '.join(KPT_SETS)}만)")


def main(a):
    if a.manifest_only:
        write_manifest()
        return
    sets = sorted(p.name for p in SRC.iterdir() if (p / "meta.csv").exists()) if SRC.exists() else []
    if not sets:
        raise SystemExit("datasets/src/ 에 변환된 데이터가 없음. 먼저 data/convert.py 실행")
    print("변환된 데이터셋:", ", ".join(sets))
    items = [dict(r, dataset=s) for s in sets for r in read_meta(s)]

    # 1) 중복
    print(f"지각 해시 계산 {len(items)}장")
    h = phash_all([r["orig"] for r in items])
    uf = UF(len(items))
    by_group = {}
    for i, r in enumerate(items):
        key = (r["dataset"], r["group"])
        if key in by_group:
            uf.union(i, by_group[key])
        by_group.setdefault(key, i)
    dup_rows = []
    for i, j, d in near_pairs(h, a.ham):
        uf.union(i, j)
        dup_rows.append({"id_a": items[i]["id"], "id_b": items[j]["id"], "hamming": d,
                         "cross_dataset": items[i]["dataset"] != items[j]["dataset"]})
    with open(DATASETS / "duplicates.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["id_a", "id_b", "hamming", "cross_dataset"])
        w.writeheader()
        w.writerows(dup_rows)
    n_cross = sum(r["cross_dataset"] for r in dup_rows)
    print(f"거의 같은 사진 쌍 {len(dup_rows)}개 (데이터셋 사이 {n_cross}개) → datasets/duplicates.csv")

    # 2) 분할
    clusters = defaultdict(list)
    for i in range(len(items)):
        clusters[uf.find(i)].append(i)
    fixed, free = {}, []
    for c, members in clusters.items():
        forced = [("test_cross" if items[i]["dataset"] in CROSS_SETS else items[i]["official_split"]) for i in members]
        best = max(forced, key=PRIORITY.get)
        if best:
            fixed[c] = best
        else:
            free.append(c)
    rng = random.Random(a.seed)
    free.sort()
    rng.shuffle(free)
    total = sum(len(clusters[c]) for c in free)
    acc = 0
    for c in free:
        frac = acc / max(total, 1)
        fixed[c] = "train" if frac < 0.70 else "val" if frac < 0.85 else "test"
        acc += len(clusters[c])
    for c, members in clusters.items():
        for i in members:
            sp = fixed[c]
            # yurdakul과 중복으로 묶인 다른 데이터 사진은 학습에서 뺀다
            items[i]["split"] = sp if (sp != "test_cross" or items[i]["dataset"] in CROSS_SETS) else "excluded"
    with open(DATASETS / "splits.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["id", "dataset", "split", "group", "orig"])
        w.writeheader()
        w.writerows({k: r[k] for k in ("id", "dataset", "split", "group", "orig")} for r in items)
    summary = defaultdict(lambda: defaultdict(int))
    for r in items:
        summary[r["dataset"]][r["split"]] += 1
    for s, d in summary.items():
        print(f"  {s}: " + ", ".join(f"{k} {v}" for k, v in sorted(d.items())))

    # 3) 구성
    keep = lambda sets_, splits: [r for r in items if r["dataset"] in sets_ and r["split"] in splits]
    if any(s in sets for s in S1_SETS):
        build("s1", keep(S1_SETS, {"train", "val", "test"}), NAMES_1CLS, to_single=True, kpt=False)
    if any(s in sets for s in S2_SETS):
        s2_rows = keep(S2_SETS, {"train", "val", "test"})
        build("s2", s2_rows, NAMES_2CLS, to_single=False, kpt=True)
        build_kpt_subset("s2", s2_rows, NAMES_2CLS)
    if any(s in sets for s in CROSS_SETS):
        build("test_cross", keep(CROSS_SETS, {"test_cross"}), NAMES_2CLS, to_single=False, kpt=True)

    # 4) SHA256 목록
    write_manifest()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ham", type=int, default=5, help="중복으로 볼 phash 해밍 거리 (제안값 5)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--manifest-only", action="store_true",
                    help="분할·구성은 그대로 두고 SHA256 목록과 지문만 다시 쓴다 (datasets/s1 등을 지우지 않음)")
    main(ap.parse_args())
