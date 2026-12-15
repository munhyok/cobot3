"""pytest 용: RL/ 과 RL/deps 를 sys.path 맨 앞에 둔다 (ROS source 불필요)."""
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(_HERE, "deps"), _HERE):
    if _p in sys.path:
        sys.path.remove(_p)
    sys.path.insert(0, _p)
