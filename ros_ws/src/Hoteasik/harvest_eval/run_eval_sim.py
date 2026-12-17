"""v2 수확 월드(run_cut_sim.py) + 수확 평가 측정기(DamageProbe) 실행.

v2 `integration/strawberry_zone_harvest_v2/tools/run_cut_sim.py` 의 함수를 import 해서 쓰고, 그 파일은 수정하지 않는다.
메인 루프 순서는 run_cut_sim.main() 과 같고, 절단 판정 직후 probe.step() 을 부른다.
Stop(또는 종료) 때 열매별 CSV + 요약 JSON 을 --out-dir 에 남긴다.

실행 (ROS 미source 터미널):
  isaac_ros
  isaac_python ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/run_eval_sim.py --cut-zones aisle0_z1 \
      2>&1 | tee ~/Desktop/cobot3/logs/eval_sim.log
옵션: run_cut_sim.py 옵션 전부 + --damage-config --paint-mode mdl|whole --no-outcome-markers --no-eval --out-dir
"""
from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve()
PKG = HERE.parent
REPO = HERE.parents[4]
V2_TOOLS = REPO / 'ros_ws' / 'src' / 'integration' / 'strawberry_zone_harvest_v2' / 'tools'
for p in (str(PKG), str(V2_TOOLS)):
    if p not in sys.path:
        sys.path.insert(0, p)

import run_cut_sim as v2  # noqa: E402  (munhyok/harvest_test, v2 패키지 경로도 여기서 sys.path 에 들어감)

FPS_LOG_PERIOD_S = 10.0


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='v2 수확 월드 + 수확 평가 (나머지 옵션은 run_cut_sim.py 와 같음)', add_help=False)
    p.add_argument('--damage-config', default=str(PKG / 'config' / 'damage.yaml'))
    p.add_argument('--paint-mode', default='mdl', choices=['mdl', 'whole'])
    p.add_argument('--no-outcome-markers', action='store_true')
    p.add_argument('--no-eval', action='store_true', help='측정기 없이 실행 (부하 비교용)')
    p.add_argument('--out-dir', default=str(REPO / 'logs'))
    p.add_argument('--berries-json', default=str(REPO / 'world' / 'strawberries' / 'berries.json'))
    p.add_argument('-h', '--help', action='store_true')
    ours, rest = p.parse_known_args(argv)
    if ours.help:
        p.print_help()
        v2.parse_args(['--help'])
    return ours, v2.parse_args(rest)


def save_results(probe, cfg, out_dir: str, args, reason: str) -> None:
    from metrics import summarize, summary_line, write_fruit_csv, write_summary_json
    recs = probe.last_records()
    s = summarize(recs, cfg)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    write_fruit_csv(str(out / f'harvest_eval_{stamp}.csv'), recs)
    write_summary_json(str(out / f'harvest_eval_{stamp}.json'), s,
                       {'zones': args.cut_zones, 'reason': reason, 'paint_mode': probe.paint_mode,
                        'stem_flexibility': args.stem_flexibility, 'saved_at': stamp, 'sim_time': probe._sim_time})
    print(f'[harvest_eval] {reason}: {summary_line(s)}')
    print(f'[harvest_eval] 저장: {out}/harvest_eval_{stamp}.json / .csv')


def main() -> None:
    ours, args = parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})

    import omni.timeline
    import omni.usd

    from ros2_bridge_setup import enable_ros2_bridge_extension
    from strawberry_zone_harvest_v2.zone_config import load_zone_plan

    from damage_model import load_config

    if not enable_ros2_bridge_extension():
        print('[run_eval_sim] ROS2 브리지 확장 활성화 실패: isaac_ros 실행 여부 확인')
    for _ in range(args.warmup_updates):      # 시작 크래시 방지 (run_cut_sim 과 같음)
        app.update()
    ctx = omni.usd.get_context()
    ctx.open_stage(args.usd)
    while ctx.get_stage_loading_status()[2] > 0 or ctx.get_stage() is None:
        app.update()
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()

    plan = load_zone_plan(args.zones)
    by_id = {z.zone_id: z for z in plan.zones}
    missing = [z for z in args.cut_zones if z not in by_id]
    if missing:
        raise SystemExit(f'구역 없음: {missing} (가능: {list(by_id)})')
    plants = v2.find_cut_plants(stage, [by_id[z] for z in args.cut_zones], args.reach)
    cutters = v2.setup_cutters(stage, [r for r, _ in plants], args.cut_angle, args.stem_flexibility)
    slots = sum(len(c._slots) for c in cutters)
    print(f'[run_eval_sim] 구역 {args.cut_zones}: 식물 {len(plants)}개, 절단 대상 딸기 {slots}개')

    hold = not args.fruit_gravity_before_cut
    released = set()
    if hold:
        for c in cutters:
            v2.set_fruit_gravity(stage, c, c._slots.keys(), enabled=False)

    cfg = load_config(ours.damage_config)
    probe = None
    if not ours.no_eval:
        from damage_probe import DamageProbe
        probe = DamageProbe(stage, cutters, cfg, ours.berries_json, paint_mode=ours.paint_mode,
                            outcome_markers=not ours.no_outcome_markers, publish=not args.no_sim_state,
                            zones=args.cut_zones)
    else:
        print('[run_eval_sim] --no-eval: 측정기 없이 실행')

    timeline = omni.timeline.get_timeline_interface()

    def _on_stop(_event):
        if probe is not None:
            save_results(probe, cfg, ours.out_dir, args, 'Stop')
            probe.reset()
        for c in cutters:
            c.reset()
            if hold:
                v2.set_fruit_gravity(stage, c, c._slots.keys(), enabled=False)
        released.clear()
        print('[run_eval_sim] Stop -> 잘린 딸기·줄기 원위치')

    stop_sub = timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(  # noqa: F841
        int(omni.timeline.TimelineEventType.STOP), _on_stop)

    sim_state = None if args.no_sim_state else v2.SimStatePublisher()
    if not args.no_play:
        timeline.play()
    print('[run_eval_sim] 실행 중. ROS 터미널에서 zone_harvest_v2.launch.py 를 실행하세요.')
    last_t = None
    fps_t0, fps_n = time.monotonic(), 0
    fps_wall_s = 0.0
    total_frames = 0
    fps_samples = []
    while app.is_running():
        app.update()
        if sim_state is not None:
            sim_state.update(timeline)
        if not timeline.is_playing():
            last_t = None
            fps_t0, fps_n = time.monotonic(), 0
            continue
        t = timeline.get_current_time()
        for c in cutters:
            ev = c.step(t)
            if ev is not None:
                print(f'[CUT t={ev.sim_time:.2f}s] q={ev.finger_rad:.3f} rad | {ev.detail}')
            if hold:
                newly = [p for p in c._cut_slots if p not in released]
                if newly:
                    v2.set_fruit_gravity(stage, c, newly, enabled=True)
                    released.update(newly)
        if probe is not None:
            dt = 0.0 if last_t is None else t - last_t
            probe.step(t, dt)
        last_t = t
        fps_n += 1
        total_frames += 1
        now = time.monotonic()
        if now - fps_t0 >= FPS_LOG_PERIOD_S:
            window_s = now - fps_t0
            window_fps = fps_n / window_s
            fps_samples.append(window_fps)
            fps_wall_s += window_s
            print(f'[run_eval_sim] 재생 FPS {window_fps:.1f} (eval={"off" if probe is None else "on"})')
            fps_t0, fps_n = now, 0
    now = time.monotonic()
    if fps_n:
        window_s = now - fps_t0
        fps_wall_s += window_s
        fps_samples.append(fps_n / max(window_s, 1e-9))
    fps_mean = total_frames / max(fps_wall_s, 1e-9)
    print(f'[PERF] eval={"off" if probe is None else "on"} active_s={fps_wall_s:.1f} '
          f'frames={total_frames} fps_mean={fps_mean:.2f} '
          f'window_min={min(fps_samples, default=0.0):.2f} window_max={max(fps_samples, default=0.0):.2f}')
    if probe is not None:
        ps = probe.performance_stats()
        print(f"[PERF] contact_batches={ps['contact_batches']} headers={ps['contact_headers']} points={ps['contact_points']} "
              f"callback_mean_ms={ps['contact_mean_ms']:.3f} callback_max_ms={ps['contact_max_ms']:.3f} "
              f"paint_calls={ps['paint_calls']} painted_fruits={ps['painted_fruits']} "
              f"paint_mean_ms={ps['paint_mean_ms']:.3f} paint_max_ms={ps['paint_max_ms']:.3f}")
        save_results(probe, cfg, ours.out_dir, args, '종료')
        probe.close()
    if sim_state is not None:
        sim_state.close()
    app.close()


if __name__ == '__main__':
    main()
