import signal
import unittest
from replay_exit import process_exit_error


class ReplayExitTest(unittest.TestCase):
    def test_successful_player(self):
        self.assertIsNone(process_exit_error('player', 0))

    def test_requested_shutdown(self):
        for code in (0, -signal.SIGINT):
            self.assertIsNone(process_exit_error('estimator', code, True, True))

    def test_crash_during_shutdown_is_failure(self):
        for code in (-11, 1, -9):
            for name in ('player', 'estimator'):
                with self.subTest(code=code, name=name):
                    self.assertIsNotNone(process_exit_error(name, code, True))

    def test_unrequested_interrupt_fails(self):
        self.assertIsNotNone(process_exit_error('player', -signal.SIGINT))

    def test_early_clean_estimator_exit_fails(self):
        self.assertIsNotNone(process_exit_error('estimator', 0, False, True))

    def test_missing_or_live_process_fails(self):
        self.assertIsNotNone(process_exit_error('player', None))


if __name__ == '__main__':
    unittest.main()
