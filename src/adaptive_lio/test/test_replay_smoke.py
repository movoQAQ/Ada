"""Run the actual observer script with fake ROS transport/child processes.

This checks orchestration and summary exit status, not ROS/DDS integration.
"""
import contextlib
import io
import json
from pathlib import Path
import runpy
import signal
import sys
import tempfile
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch


class ReplaySmokeTest(unittest.TestCase):
    def replay(self, estimator_exit=0, player_exit=0, early=False, spawn_failure=False):
        clock = [0.0]
        ticks = [0]
        callbacks = {}

        def monotonic():
            clock[0] += .1
            return clock[0]

        def spin(*args, **kwargs):
            for _ in range(10):
                ticks[0] += 1
                stamp = NS(sec=10, nanosec=ticks[0] * 100000)
                header = NS(stamp=stamp, frame_id='odom')
                p = NS(x=0., y=0., z=0.)
                q = NS(x=0., y=0., z=0., w=1.)
                callbacks['/odom'](NS(header=header, child_frame_id='imu',
                    pose=NS(pose=NS(position=p, orientation=q), covariance=[0.] * 36),
                    twist=NS(twist=NS(linear=p, angular=p), covariance=[0.] * 36)))
                callbacks['/tf'](NS(transforms=[NS(header=header, child_frame_id='imu',
                                                  transform=NS(translation=p, rotation=q))]))
                callbacks['/livox/scan'](NS(header=header))

        node = NS(create_subscription=lambda typ, topic, cb, qos: callbacks.update({topic: cb}),
                  destroy_node=lambda: None)
        modules = {}

        def module(name, **members):
            obj = ModuleType(name)
            obj.__dict__.update(members)
            modules[name] = obj

        module('rclpy', init=lambda: None, shutdown=lambda: None,
               create_node=lambda name: node, spin_once=spin)
        module('rclpy.qos', QoSProfile=lambda **kwargs: None,
               ReliabilityPolicy=NS(BEST_EFFORT=1), DurabilityPolicy=NS(VOLATILE=1))
        for package, message in [('nav_msgs', 'Odometry'), ('sensor_msgs', 'PointCloud2'), ('tf2_msgs', 'TFMessage')]:
            module(package)
            module(package + '.msg', **{message: object})

        class Child:
            def __init__(self, is_player):
                self.is_player = is_player
                self.returncode = player_exit if is_player else None
                self.polls = 0

            def poll(self):
                self.polls += 1
                if early and not self.is_player and self.polls >= 2:
                    self.returncode = 0
                return self.returncode

            def send_signal(self, sig):
                self.returncode = estimator_exit if not self.is_player else -sig

            def wait(self, **kwargs):
                return self.returncode

        def popen(command, **kwargs):
            if spawn_failure:
                raise OSError('simulated executable missing')
            is_player = command[0] == 'ros2'
            if not is_player:
                kwargs['stdout'].write('lio_quality stamp=10.0 accepted=1 seed=0 match_ms=1\n')
                kwargs['stdout'].flush()
            return Child(is_player)

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = root / 'config.yaml'
            config.write_text('common: {lid_topic: /lidar, imu_topic: /imu}\n', encoding='utf-8')
            argv = ['replay_smoke.py', '--executable', str(root / 'estimator'),
                    '--config', str(config), '--bag', str(root / 'bag'), '--output', str(root / 'out')]
            script = Path(__file__).with_name('replay_smoke.py')
            with patch.dict(sys.modules, modules), patch.object(sys, 'argv', argv), \
                 patch('subprocess.Popen', popen), patch('time.monotonic', monotonic), \
                 contextlib.redirect_stdout(io.StringIO()), patch.dict('os.environ', {}, clear=False):
                with self.assertRaises(SystemExit) as result:
                    runpy.run_path(str(script), run_name='__main__')
            summary = json.loads((root / 'out/summary.json').read_text())
            return bool(result.exception.code), summary

    def test_normal_shutdown_produces_successful_summary(self):
        for code in (0, -signal.SIGINT):
            failed, summary = self.replay(estimator_exit=code)
            self.assertFalse(failed, summary['errors'])
            self.assertGreaterEqual(summary['odom_count'], 100)

    def test_crash_on_shutdown_produces_failed_summary(self):
        for code in (-11, 1):
            failed, summary = self.replay(estimator_exit=code)
            self.assertTrue(failed)
            self.assertEqual(summary['estimator_exit'], code)
            self.assertTrue(any('estimator failed' in error for error in summary['errors']))

    def test_player_failures_are_not_ignored(self):
        for code in (1, -11):
            failed, summary = self.replay(player_exit=code)
            self.assertTrue(failed)
            self.assertTrue(any('player failed' in error for error in summary['errors']))

    def test_early_estimator_exit_is_failure(self):
        failed, summary = self.replay(early=True)
        self.assertTrue(failed)
        self.assertTrue(any('before requested shutdown' in error for error in summary['errors']))

    def test_spawn_failure_still_writes_summary(self):
        failed, summary = self.replay(spawn_failure=True)
        self.assertTrue(failed)
        self.assertIsNone(summary['estimator_exit'])
        self.assertTrue(any('executable missing' in error for error in summary['errors']))


if __name__ == '__main__':
    unittest.main()
