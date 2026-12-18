"""작은 하우스 USD·GT·베드를 한 번에 생성. 실행 위치와 무관하다."""
import argparse

from scene_paths import DEFAULT_HOUSE, project_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=str(DEFAULT_HOUSE))
    parser.add_argument("--rows", type=int, default=2)
    parser.add_argument("--length", type=float, default=2.0)
    parser.add_argument("--seed", type=int, default=4)
    parser.add_argument("--variants", default=None, help="모종 변형 USD 폴더 (기본: 저장소의 world/variants/v2)")
    parser.add_argument("--with-mir", action="store_true", help="MiR250 USD도 함께 준비")
    args = parser.parse_args(argv)
    from build_scene import main as build_scene

    build_args = ["--out", str(project_path(args.out)), "--rows", str(args.rows), "--length", str(args.length),
                  "--seed", str(args.seed)]
    if args.variants is not None:
        build_args += ["--variants", args.variants]
    build_scene(build_args)
    if args.with_mir:
        from mir250_asset import ensure_usd
        print(f"MiR250 준비 완료: {ensure_usd()}")


if __name__ == "__main__":
    main()
