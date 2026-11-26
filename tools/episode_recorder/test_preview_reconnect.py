"""用真实 DDS 图像流验证预览断流恢复及健康通道隔离。"""

import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from desktop_console import Cameras, PREVIEW_RECONNECT_SEC


def test_stalled_preview_recovers_without_replacing_healthy_or_absent_sources(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '204')
    rclpy.init()
    source = rclpy.create_node('preview_reconnect_source')
    topics = [f'/camera_{side}/color/image_raw' for side in ('wrist_left', 'wrist_right', 'top')]
    cameras = Cameras({'topics': topics, 'frame_topics': topics})
    executor = SingleThreadedExecutor()
    executor.add_node(source)
    executor.add_node(cameras.node)
    publishers = [source.create_publisher(Image, topic, qos_profile_sensor_data) for topic in topics[:2]]
    image = Image(width=640, height=480, step=1920, encoding='rgb8', data=bytes(640 * 480 * 3))

    def publish():
        image.header.stamp = source.get_clock().now().to_msg()
        for publisher in publishers:
            publisher.publish(image)

    timer = source.create_timer(1 / 15, publish)

    def spin_until(condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
            if condition():
                return
        raise AssertionError(cameras.snapshot())

    try:
        spin_until(lambda: all(row['online'] for row in cameras.snapshot()[:2]), 8)
        healthy = cameras.image_subscriptions[(0, 1)]
        absent = cameras.image_subscriptions[(0, 2)]
        count = len(list(cameras.node.subscriptions))
        # 模拟仍被发现、却不再向预览回调交付消息的订阅。
        cameras.node.destroy_subscription(cameras.image_subscriptions[(0, 0)])
        stalled = cameras.node.create_subscription(Image, topics[0], lambda _: None, cameras.image_qos)
        cameras.image_subscriptions[(0, 0)] = stalled
        cameras.subscription_created_at[(0, 0)] = time.monotonic()
        sequence = cameras.sequence[0][0]
        spin_until(lambda: cameras.latest_reference(0) is None, 2)
        assert cameras.sequence[0][0] == sequence
        spin_until(lambda: cameras.sequence[0][0] > sequence, PREVIEW_RECONNECT_SEC + 5)
        assert cameras.latest_reference(0) is not None
        assert cameras.image_subscriptions[(0, 0)] is not stalled
        assert cameras.image_subscriptions[(0, 1)] is healthy
        assert cameras.image_subscriptions[(0, 2)] is absent
        assert len(list(cameras.node.subscriptions)) == count
    finally:
        source.destroy_timer(timer)
        executor.shutdown()
        cameras.node.destroy_node()
        source.destroy_node()
        rclpy.shutdown()
