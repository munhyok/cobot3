"""grasp_point_server: 예상 못 한 예외가 나도 노드가 죽지 않고 실패 결과를 저장하는지."""
import pytest

rclpy = pytest.importorskip('rclpy')
gps = pytest.importorskip('grasp_point_server')


@pytest.fixture
def node():
    rclpy.init()
    n = gps.GraspPointServer()
    yield n
    n.destroy_node()
    rclpy.try_shutdown()


def test_unexpected_exception_is_stored_not_raised(node, monkeypatch):
    def boom():
        raise RuntimeError('bad image step')
    monkeypatch.setattr(node, '_compute', boom)
    node._run_once()  # 예외가 밖으로 나오면 실패
    assert node._last.success is False
    assert node._last.message.startswith('PIPELINE_ERROR')
    assert 'bad image step' in node._last.message
