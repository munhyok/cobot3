"""launch/crate_robot.launch.py의 띄울 것 목록(robot_plan) 단독 테스트. 실행 없이 인자 조합만 본다.

    python3 test/test_launch_plan.py        (ROS launch 패키지 필요: source /opt/ros/jazzy/setup.bash)
    python3 -m pytest test/test_launch_plan.py -q
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]

try:
    import launch  # noqa: F401
    HAVE_LAUNCH = True
except ImportError:  # ROS 없는 환경
    HAVE_LAUNCH = False

if not HAVE_LAUNCH and "pytest" in sys.modules:
    import pytest
    pytest.skip("ROS launch 패키지 없음", allow_module_level=True)


def _load():
    spec = importlib.util.spec_from_file_location("crate_robot_launch", PKG_ROOT / "launch" / "crate_robot.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


SHARE = "/opt/share/strawberry_crate"


def _plan(**kw):
    args = dict(robot="robot_a", sim=True, fake_camera=False, noise_k=3.0, require_status=True,
                config_dir="", share_dir=SHARE)
    args.update(kw)
    return _load().robot_plan(**args)


def _names(plan):
    return [p.get("executable", "fake_crate_camera") for p in plan if p["kind"] != "env"]


def _nodes(plan):
    return [p for p in plan if p["kind"] != "env"]


def test_isaac_default():
    plan = _plan()
    assert plan[0] == {"kind": "env", "name": "FASTRTPS_DEFAULT_PROFILES_FILE",
                       "value": SHARE + "/config/fastdds_large_images.xml"}
    plan = _nodes(plan)
    assert _names(plan) == ["crate_height_mapper", "depth_noise_injector"]
    mapper, inj = plan
    assert all(p["namespace"] == "robot_a" for p in plan)
    assert mapper["parameters"] == {"robot": "robot_a", "config_dir": SHARE + "/config", "require_status": True,
                                    "use_sim_time": True, "camera_ns": "/camera", "camera_pose_source": "tf"}
    assert inj["parameters"] == {"k": 3.0, "use_sim_time": True, "camera_ns": "/camera"}


def test_shared_wrist_camera_second_robot_has_no_injector():
    """손목 카메라는 한 대 → 두 번째 로봇은 inject_noise=False로 띄운다 (crate_system.launch.py)."""
    plan = _nodes(_plan(robot="robot_b", inject_noise=False, camera_ns="/wrist", camera_pose_source="nominal"))
    assert _names(plan) == ["crate_height_mapper"]
    assert plan[0]["parameters"]["camera_ns"] == "/wrist" and plan[0]["parameters"]["camera_pose_source"] == "nominal"
    assert "camera_frame" not in plan[0]["parameters"]  # 기본값 camera_color_optical_frame


def test_real_camera_has_no_injector():
    plan = _nodes(_plan(robot="robot_b", sim=False, config_dir="/my/config", require_status=False))
    assert _names(plan) == ["crate_height_mapper"]
    assert plan[0]["namespace"] == "robot_b" and plan[0]["parameters"]["config_dir"] == "/my/config"
    assert plan[0]["parameters"]["use_sim_time"] is False and plan[0]["parameters"]["require_status"] is False


def test_fake_camera_with_and_without_injector():
    plan = _nodes(_plan(fake_camera=True, noise_k=5))
    assert _names(plan) == ["crate_height_mapper", "depth_noise_injector", "fake_crate_camera"]
    assert all(p["parameters"]["use_sim_time"] is False for p in plan[:2])  # 가짜 카메라는 /clock이 없음
    assert plan[1]["parameters"]["k"] == 5.0 and plan[1]["parameters"]["camera_ns"] == "crate_cam"
    assert plan[0]["parameters"]["camera_ns"] == "crate_cam"  # camera_ns 인자와 상관없이 가짜 카메라 토픽
    assert plan[0]["parameters"]["camera_frame"] == "robot_a/fake_camera_optical_frame"
    assert plan[0]["parameters"]["camera_pose_source"] == "tf"
    cmd = " ".join(plan[2]["cmd"])
    assert SHARE + "/scripts/fake_crate_camera.py" in cmd and "__ns:=/robot_a" in cmd
    assert "add_noise:=false" in cmd and "depth_topic:=crate_cam/aligned_depth_to_color/image_raw_clean" in cmd
    cmd = " ".join(_plan(sim=False, fake_camera=True)[-1]["cmd"])  # 주입 노드가 없으면 카메라가 직접 노이즈
    assert "add_noise:=true" in cmd and "image_raw_clean" not in cmd


def test_fastdds_profile():
    env = lambda plan: [p["value"] for p in plan if p["kind"] == "env"]  # noqa: E731
    assert env(_plan(current_env="/mine.xml")) == []          # 사용자가 지정한 프로필은 그대로
    assert env(_plan(fastdds_profile="none")) == []
    assert env(_plan(fastdds_profile="/x.xml", current_env="/mine.xml")) == ["/x.xml"]
    assert (PKG_ROOT / "config" / "fastdds_large_images.xml").is_file()


def test_bad_arguments():
    mod = _load()
    for call in (lambda: _plan(robot="robot_c"), lambda: mod._bool("yes"),
                 lambda: _plan(camera_pose_source="guess")):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 인자를 받아들임")
    assert mod._bool("True") and not mod._bool("0")


def _run_all() -> int:
    if not HAVE_LAUNCH:
        print("SKIP: ROS launch 패키지 없음 (source /opt/ros/jazzy/setup.bash)")
        return 0
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(_run_all())
