"""작은 하우스 USD·GT·베드를 한 번에 생성. 실행 위치와 무관하다."""
import _paths  # noqa: F401  (world / machine / common 폴더를 import 경로에 추가)
import argparse

from scene_paths import DEFAULT_HOUSE, project_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=str(DEFAULT_HOUSE))
    parser.add_argument("--rows", type=int, default=2)
    parser.add_argument("--length", type=float, default=2.0)
    parser.add_argument("--seed", type=int, default=4)
    parser.add_argument("--day", type=float, default=65)
    parser.add_argument("--fruit-mode", choices=["mature", "growth"], default="growth")
    parser.add_argument("--detail", choices=["low", "high"], default="low")
    parser.add_argument("--with-mir", action="store_true", help="MiR250 USD도 함께 준비")
    args = parser.parse_args(argv)
    from build_scene import main as build_scene

    build_scene(["--out", str(project_path(args.out)), "--rows", str(args.rows), "--length", str(args.length),
                 "--seed", str(args.seed), "--day", str(args.day), "--fruit-mode", args.fruit_mode,
                 "--shape-source", "d4", "--physics", "all", "--detail", args.detail])
    if args.with_mir:
        from mir250_asset import ensure_usd
        print(f"MiR250 준비 완료: {ensure_usd()}")


if __name__ == "__main__":
    main()
