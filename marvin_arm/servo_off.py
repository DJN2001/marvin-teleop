"""Servo off the configured Marvin arm from the terminal: hold where it is, then state 0 (brakes on).

  python -m marvin_arm.servo_off

Only lowers risk: it never enables or moves an arm, and only commands the arm in config/marvin.json
(B, the right arm). The hold command equals the measured joints, so the impedance spring has nothing
to pull toward before the brakes engage. The result is read back. UDP 4730 must be free: close
MarvinPlatform and the panel first.
"""
import argparse
import signal
import sys

from .robot import STATE_IDLE, MarvinBackend, describe_state
from .sdk import load_profile

ARM_NAMES = {'A': '左臂 A', 'B': '右臂 B'}


def servo_off(backend, emit=print):
    """Connect, servo off if needed, read back, release. Returns the final (state, error)."""
    name = ARM_NAMES[backend.arm]
    backend.connect()
    try:
        state, error = backend._status(backend._fresh())
        emit(f'{name}：{describe_state(state, error)}')
        if state == STATE_IDLE:
            emit('已经是下伺服，没有发送指令。')
            return state, error
        # Ctrl+C or SIGTERM must not split the hold from the servo off; they are delivered afterwards.
        try:
            previous = signal.pthread_sigmask(signal.SIG_BLOCK, (signal.SIGINT, signal.SIGTERM))
        except (AttributeError, ValueError, OSError):
            previous = None
        try:
            backend.servo_requested = True
            backend.stop_servo()
        finally:
            if previous is not None:
                signal.pthread_sigmask(signal.SIG_SETMASK, previous)
        state, error = backend._status(backend._fresh())
        emit(f'下伺服后：{name}{describe_state(state, error)}')
        return state, error
    finally:
        backend.disconnect()


def main():
    argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter).parse_args()
    state, _ = servo_off(MarvinBackend(load_profile()))
    sys.exit(0 if state == STATE_IDLE else 1)


if __name__ == '__main__':
    main()
