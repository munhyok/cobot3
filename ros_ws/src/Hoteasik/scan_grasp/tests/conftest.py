"""scan_grasp 폴더를 import 경로 앞에 넣는다 (어느 폴더에서 pytest 를 돌려도 모듈을 찾도록)."""
import sys
from pathlib import Path

SG_DIR = Path(__file__).resolve().parents[1]
if str(SG_DIR) not in sys.path:
    sys.path.insert(0, str(SG_DIR))
