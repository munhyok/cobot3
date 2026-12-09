# ============================================================
# 3. 메인 루프
# ============================================================

frame = 0
target = start.copy()

# 최초 목표: -45도, 그리퍼 닫기
target[arm] = np.radians([-45, 0, 90, 0, 90, 0])
target[finger] = 0.9

# 도착 판정 허용 오차: 1도
tolerance = np.radians(1)

# 팔 6개와 그리퍼 구동 관절만 제어
indices = np.array(arm + [finger])

# 최초 이동 명령
robot.apply_action(
    ArticulationAction(
        joint_positions=target[indices],
        joint_indices=indices
    )
)

while simulation_app.is_running():
    world.step(render=True)

    if not world.is_playing():
        continue

    frame += 1

    # 현재 관절 각도 읽기
    current_angle = robot.get_joint_positions()

    # 현재 각도와 목표 각도의 차이
    error = abs(current_angle[arm[0]] - target[arm[0]])

    # 목표 각도에 도착했는지 확인
    if error < tolerance:

        print(
            f"Frame: {frame} | "
            f"Angle: {np.degrees(current_angle[arm[0]]):.2f} deg"
        )

        # 현재 목표가 -45도였다면
        if target[arm[0]] < 0:
            target[arm[0]] = np.radians(45)
            target[finger] = 0.0  # 그리퍼 열기

        # 현재 목표가 +45도였다면
        else:
            target[arm[0]] = np.radians(-45)
            target[finger] = 0.9  # 그리퍼 닫기

        # 변경된 목표를 로봇에 전달
        robot.apply_action(
            ArticulationAction(
                joint_positions=target[indices],
                joint_indices=indices
            )
        )

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
