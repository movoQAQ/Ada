"""Process status checks shared by the ROS replay observer and portable tests."""
import signal


def process_exit_error(name, returncode, interrupted=False, must_stay_alive=False):
    """Only accept SIGINT when this runner initiated shutdown of a live process."""
    if returncode is None:
        return f'{name} did not exit'
    if must_stay_alive and not interrupted:
        return f'{name} exited before requested shutdown (exit {returncode})'
    if returncode == 0 or (interrupted and returncode == -signal.SIGINT):
        return None
    return f'{name} failed (exit {returncode})'
