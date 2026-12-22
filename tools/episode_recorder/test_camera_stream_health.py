"""相机流健康分类的离线测试；不连接 ROS 或相机。"""
import json
import unittest

from camera_stream_health import CameraStreamHealth, FATAL_STATES


class CameraStreamHealthTests(unittest.TestCase):
    def make(self, **kwargs):
        return CameraStreamHealth(('left_wrist', 'right_wrist', 'top'),
                                  {'left_wrist': 15, 'right_wrist': 15, 'top': 30},
                                  started_monotonic=0., **kwargs)

    def feed(self, health, role, *, start=1., seconds=1., fps=15, header_start=1_000_000_000):
        step = 1. / fps
        count = max(1, int(seconds * fps))
        for index in range(count):
            header = header_start + int(index * step * 1e9)
            health.observe(role, 'image', header_ns=header, received_monotonic=start + index * step)
            health.observe(role, 'info', header_ns=header, received_monotonic=start + index * step)

    def test_no_frames_becomes_fatal_after_timeout(self):
        health = self.make()
        self.assertEqual(health.snapshot(now=7.9)['roles']['left_wrist']['state'], 'waiting_first_image')
        snapshot = health.snapshot(now=8.0)
        self.assertEqual(snapshot['roles']['left_wrist']['state'], 'no_frames')
        self.assertIn('left_wrist', snapshot['fatal_roles'])
        self.assertEqual(snapshot['overall'], 'fatal')

    def test_image_without_info_is_fatal_after_timeout(self):
        health = self.make()
        for index in range(100):
            health.observe('left_wrist', 'image', header_ns=7_000_000_000 + index * 100_000_000,
                           received_monotonic=7. + index * .1)
        self.assertEqual(health.snapshot(now=7.)['roles']['left_wrist']['state'], 'waiting_first_info')
        snapshot = health.snapshot(now=17.)
        self.assertEqual(snapshot['roles']['left_wrist']['state'], 'info_missing')
        self.assertIn('left_wrist', snapshot['fatal_roles'])

    def test_streaming_roles_are_ok(self):
        health = self.make()
        for role in health.roles:
            self.feed(health, role)
        snapshot = health.snapshot(now=2.)
        self.assertEqual(snapshot['overall'], 'ok')
        self.assertEqual(snapshot['fatal_roles'], [])
        self.assertAlmostEqual(snapshot['roles']['left_wrist']['fps'], 15., places=1)

    def test_image_stall_is_detected(self):
        health = self.make()
        self.feed(health, 'left_wrist', start=1., seconds=1., fps=15)
        snapshot = health.snapshot(now=4.1)
        self.assertEqual(snapshot['roles']['left_wrist']['state'], 'image_stalled')
        self.assertIn('left_wrist', snapshot['fatal_roles'])

    def test_info_stall_is_detected_while_image_continues(self):
        health = self.make()
        self.feed(health, 'left_wrist', start=1., seconds=1., fps=15)
        for index in range(15):
            health.observe('left_wrist', 'image',
                           header_ns=2_000_000_000 + int(index * 1e9 / 15),
                           received_monotonic=2. + index / 15.)
        snapshot = health.snapshot(now=4.1)
        self.assertEqual(snapshot['roles']['left_wrist']['state'], 'info_stalled')
        self.assertIn('left_wrist', snapshot['fatal_roles'])

    def test_low_fps_is_degraded_not_fatal(self):
        health = self.make()
        self.feed(health, 'left_wrist', start=1., seconds=1.2, fps=5)
        snapshot = health.snapshot(now=2.5)
        self.assertEqual(snapshot['roles']['left_wrist']['state'], 'low_fps')
        self.assertNotIn('left_wrist', snapshot['fatal_roles'])
        self.assertIn('left_wrist', snapshot['degraded_roles'])
        self.assertTrue(health.usable(now=2.5))
        self.assertFalse(health.healthy(now=2.5))

    def test_out_of_order_frames_are_ignored(self):
        health = self.make()
        self.assertTrue(health.observe('left_wrist', 'image', header_ns=100, received_monotonic=1.))
        self.assertFalse(health.observe('left_wrist', 'image', header_ns=50, received_monotonic=2.))
        self.assertEqual(health.observations['left_wrist']['image']['count'], 1)

    def test_validation_rejects_bad_inputs(self):
        with self.assertRaises(ValueError):
            CameraStreamHealth(('bad_role',), {'bad_role': 15}, started_monotonic=0.)
        with self.assertRaises(ValueError):
            CameraStreamHealth(('left_wrist',), {'left_wrist': 0}, started_monotonic=0.)
        with self.assertRaises(ValueError):
            self.make().observe('left_wrist', 'bad_kind', header_ns=1, received_monotonic=1.)
        with self.assertRaises(ValueError):
            self.make().observe('left_wrist', 'image', header_ns=0, received_monotonic=1.)
        with self.assertRaises(ValueError):
            self.make().observe('left_wrist', 'image', header_ns=1, received_monotonic=float('nan'))

    def test_snapshot_is_json_safe_and_reports_message(self):
        health = self.make()
        snapshot = health.snapshot(now=9.)
        json.dumps(snapshot, ensure_ascii=False)
        self.assertIn('首帧', snapshot['message'])
        self.assertIn(snapshot['roles']['left_wrist']['state'], FATAL_STATES)


if __name__ == '__main__':
    unittest.main()
