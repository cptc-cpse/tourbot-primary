import logging
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from communication.message import Message
from services.oak import mqtt_data_node as mqtt_data_node_module
from services.oak import oak_data_collection as oak_module
from services.oak.mqtt_data_node import MqttDataNode


class FakeTransformData:
    def __init__(
        self,
        translation: SimpleNamespace | None = None,
        quaternion: SimpleNamespace | None = None,
    ) -> None:
        self.translation = translation or SimpleNamespace(x=1.0, y=2.0, z=3.0)
        self.quaternion = quaternion or SimpleNamespace(
            qx=0.0,
            qy=0.0,
            qz=0.0,
            qw=1.0,
        )

    def getTranslation(self) -> SimpleNamespace:
        return self.translation

    def getQuaternion(self) -> SimpleNamespace:
        return self.quaternion


class FakeMapData:
    def __init__(self, frame: SimpleNamespace | None = None) -> None:
        self.map = SimpleNamespace(
            getCvFrame=lambda: frame
            or SimpleNamespace(shape=(2, 3), tolist=lambda: [[1, 2, 3], [4, 5, 6]])
        )
        self.minX = -1.5
        self.minY = 2.5


def install_node_runtime(monkeypatch, context, monotonic_values=(1.0,)):
    client = MagicMock()
    context.__enter__.return_value = client
    monkeypatch.setattr(
        mqtt_data_node_module,
        "Client",
        MagicMock(return_value=context),
    )
    monkeypatch.setattr(
        mqtt_data_node_module,
        "dai",
        SimpleNamespace(
            TransformData=FakeTransformData,
            MapData=FakeMapData,
        ),
    )
    monkeypatch.setattr(
        mqtt_data_node_module.time,
        "monotonic",
        MagicMock(side_effect=monotonic_values),
    )
    return client


def test_stream_data_configures_and_connects_pipeline(monkeypatch):
    pipeline = MagicMock()
    pipeline.__enter__.return_value = pipeline
    pipeline.isRunning.side_effect = [True, False]

    left = MagicMock()
    left.build.return_value = left
    right = MagicMock()
    right.build.return_value = right
    imu = MagicMock()
    odometry = MagicMock()
    slam = MagicMock()
    stereo = MagicMock()
    publisher = MagicMock()
    pipeline.create.side_effect = [
        left,
        right,
        imu,
        odometry,
        slam,
        stereo,
        publisher,
    ]

    camera_socket = SimpleNamespace(CAM_B=object(), CAM_C=object())
    imu_sensor = SimpleNamespace(
        ACCELEROMETER_RAW=object(),
        GYROSCOPE_RAW=object(),
    )
    dai = SimpleNamespace(
        Pipeline=MagicMock(return_value=pipeline),
        node=SimpleNamespace(
            Camera=object(),
            IMU=object(),
            RTABMapVIO=object(),
            RTABMapSLAM=object(),
            StereoDepth=object(),
        ),
        CameraBoardSocket=camera_socket,
        IMUSensor=imu_sensor,
    )
    monkeypatch.setattr(oak_module, "dai", dai)
    monkeypatch.setattr(oak_module, "MqttDataNode", type("FakeMqttDataNode", (), {}))
    sleep = MagicMock()
    monkeypatch.setattr(oak_module.time, "sleep", sleep)

    oak_module.stream_data()

    left.build.assert_called_once_with(
        camera_socket.CAM_B,
        sensorFps=oak_module.CAMERA_FPS,
    )
    right.build.assert_called_once_with(
        camera_socket.CAM_C,
        sensorFps=oak_module.CAMERA_FPS,
    )
    slam.setParams.assert_called_once_with(oak_module.SLAM_PARAMS)
    imu.enableIMUSensor.assert_called_once_with(
        [imu_sensor.ACCELEROMETER_RAW, imu_sensor.GYROSCOPE_RAW],
        oak_module.IMU_FREQUENCY,
    )
    assert left.requestOutput.return_value.link.call_args.args == (stereo.left,)
    assert right.requestOutput.return_value.link.call_args.args == (stereo.right,)
    stereo.rectifiedLeft.link.assert_any_call(odometry.rect)
    stereo.rectifiedLeft.link.assert_any_call(slam.rect)
    stereo.depth.link.assert_any_call(odometry.depth)
    stereo.depth.link.assert_any_call(slam.depth)
    imu.out.link.assert_called_once_with(odometry.imu)
    odometry.transform.link.assert_called_once_with(slam.odom)
    slam.transform.link.assert_called_once_with(publisher.inputPose)
    slam.occupancyGridMap.link.assert_called_once_with(publisher.inputGrid)
    pipeline.start.assert_called_once_with()
    sleep.assert_called_once_with(1)


def test_publish_pose_and_grid_serializes_complete_payload():
    client = MagicMock()
    pose = FakeTransformData()
    grid = FakeMapData()

    MqttDataNode._publish_pose_and_grid(client, pose, grid)

    client.publish.assert_called_once()
    topic, serialized_message = client.publish.call_args.args
    assert topic == mqtt_data_node_module.OAK_TOPIC
    assert Message.from_json(serialized_message).payload == {
        "position": {"x": 1.0, "y": 2.0, "z": 3.0},
        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        "map_origin": {"x": -1.5, "y": 2.5},
        "map_width": 3,
        "map_height": 2,
        "map": [[1, 2, 3], [4, 5, 6]],
    }


def test_publish_pose_and_grid_skips_default_lost_tracking_pose(caplog):
    client = MagicMock()
    pose = FakeTransformData(
        translation=SimpleNamespace(x=0, y=0, z=0),
        quaternion=SimpleNamespace(qx=0.5, qy=0.5, qz=0.5, qw=0.5),
    )

    with caplog.at_level(logging.WARNING):
        MqttDataNode._publish_pose_and_grid(client, pose, FakeMapData())

    client.publish.assert_not_called()
    assert "default pose values; not publishing" in caplog.text


def test_run_skips_missing_pose_then_publishes_valid_sample(monkeypatch, caplog):
    context = MagicMock()
    client = install_node_runtime(monkeypatch, context)
    pose = FakeTransformData()
    node = SimpleNamespace(
        mainLoop=MagicMock(side_effect=[True, True, False]),
        inputPose=SimpleNamespace(get=MagicMock(side_effect=[None, pose])),
        inputGrid=SimpleNamespace(tryGet=MagicMock(return_value=FakeMapData())),
        _publish_pose_and_grid=MqttDataNode._publish_pose_and_grid,
    )

    with caplog.at_level("WARNING"):
        MqttDataNode.run(node)

    assert "OAK pose unavailable; missing readings=1" in caplog.text
    node.inputGrid.tryGet.assert_called_once_with()
    client.publish.assert_called_once()
    context.__exit__.assert_called_once()


def test_run_throttles_publish_rate_before_reading_grid(monkeypatch):
    context = MagicMock()
    client = install_node_runtime(monkeypatch, context, monotonic_values=(1.0, 1.05))
    monkeypatch.setattr(mqtt_data_node_module, "PUBLISH_INTERVAL", 0.1)
    node = SimpleNamespace(
        mainLoop=MagicMock(side_effect=[True, True, False]),
        inputPose=SimpleNamespace(
            get=MagicMock(side_effect=[FakeTransformData(), FakeTransformData()])
        ),
        inputGrid=SimpleNamespace(tryGet=MagicMock(return_value=FakeMapData())),
        _publish_pose_and_grid=MqttDataNode._publish_pose_and_grid,
    )

    MqttDataNode.run(node)

    node.inputGrid.tryGet.assert_called_once_with()
    client.publish.assert_called_once()


@pytest.mark.parametrize(
    ("pose", "grid", "expected_error"),
    [
        (object(), None, "Expected TransformData"),
        (FakeTransformData(), object(), "Expected MapData"),
    ],
)
def test_run_rejects_unexpected_pose_or_grid_type(
    monkeypatch,
    pose,
    grid,
    expected_error,
):
    context = MagicMock()
    install_node_runtime(monkeypatch, context)
    node = SimpleNamespace(
        mainLoop=MagicMock(return_value=True),
        inputPose=SimpleNamespace(get=MagicMock(return_value=pose)),
        inputGrid=SimpleNamespace(tryGet=MagicMock(return_value=grid)),
    )

    with pytest.raises(TypeError, match=expected_error):
        MqttDataNode.run(node)

    context.__exit__.assert_called_once()


if __name__ == "__main__":
    raise SystemExit(pytest.main([str(Path(__file__).resolve()), "-v"]))
