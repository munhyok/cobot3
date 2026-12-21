import numpy as np
import struct

def save_right_triangle_stl(filename, width=0.025, length=0.030, thickness=0.001, flip_x=False):
    # 직각삼각형 꼭짓점 (X: 접근 방향 길이, Y: 닫힘 방향 폭, Z: 두께)
    sx = -1.0 if flip_x else 1.0
    v = np.array([
        [0.0, 0.0, 0.0], [sx*length, 0.0, 0.0], [0.0, width, 0.0],       # 바닥면 (0, 1, 2)
        [0.0, 0.0, thickness], [sx*length, 0.0, thickness], [0.0, width, thickness] # 윗면 (3, 4, 5)
    ], dtype=np.float32)

    faces = [
        (0, 2, 1), (3, 4, 5),             # 아래, 위
        (0, 1, 4), (0, 4, 3),             # 직각변 1
        (0, 3, 5), (0, 5, 2),             # 직각변 2
        (1, 2, 5), (1, 5, 4)              # 빗변 (절단 날)
    ]
    if flip_x:
        faces = [(a, c, b) for a, b, c in faces]

    with open(filename, "wb") as f:
        f.write(b"\0" * 80)
        f.write(struct.pack("<I", len(faces)))
        for a, b, c in faces:
            p1, p2, p3 = v[a], v[b], v[c]
            n = np.cross(p2 - p1, p3 - p1)
            norm = np.linalg.norm(n)
            if norm > 0:
                n /= norm
            f.write(struct.pack("<3f", *n))
            f.write(struct.pack("<3f", *p1))
            f.write(struct.pack("<3f", *p2))
            f.write(struct.pack("<3f", *p3))
            f.write(struct.pack("<H", 0))

# 경로는 m0609_rg2.urdf의 rg2/meshes/ 경로에 맞춰 저장
save_right_triangle_stl("/home/ubuntu/cobot3_ws/isaacpjt/M0609/robot/rg2/meshes/visual/left_blade.stl", flip_x=False)
save_right_triangle_stl("/home/ubuntu/cobot3_ws/isaacpjt/M0609/robot/rg2/meshes/visual/right_blade.stl", flip_x=True)