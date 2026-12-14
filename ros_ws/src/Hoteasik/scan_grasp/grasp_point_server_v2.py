"""파지점 노드 v2: grasp_point_server.py 와 같고, 파지점만 grasp_v2 (꼭지에서 고정 거리) 로 구한다.

grasp_point_server.py 는 고치지 않는다. 그 모듈이 쓰는 add_grasps 를 pipeline_v2 의 것으로 바꿔 끼운 뒤
같은 노드를 띄운다 (노드 이름·파라미터·서비스·토픽 모두 v1 과 같다: v1 과 동시에 띄우지 않는다).

실행 (scan_grasp/.venv, README "준비" 후: /opt/ros/jazzy·ros_ws/install source):
  .venv/bin/python grasp_point_server_v2.py --ros-args -p use_sim_time:=true
"""
import grasp_point_server
import pipeline_v2

grasp_point_server.add_grasps = pipeline_v2.add_grasps  # _compute 가 이 이름으로 부른다


def main(args=None):
    grasp_point_server.main(args)


if __name__ == '__main__':
    main()
