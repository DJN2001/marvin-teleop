"""Servo off a Marvin arm from the terminal: hold where it is, then state 0 (brakes on).

  python -m marvin_arm.servo_off                # the right arm B (default)
  python -m marvin_arm.servo_off --arm A        # the left arm A
  python -m marvin_arm.servo_off --arm both     # left first, then right

Only lowers risk: it never enables or moves an arm, and only commands the arm(s) asked for. An arm that is already
in state 0 gets no command at all. The hold command equals the measured joints, so the impedance spring has nothing
to pull toward before the brakes engage. The result is read back. UDP 4730 must be free: close
MarvinPlatform and the panel first.
"""
import argparse
import signal
import sys

from .robot import STATE_IDLE, MarvinBackend, describe_state
from .companion import companion_profile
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
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arm', choices=('A', 'B', 'both'), default='B', help='which arm (default B, the right arm)')
    args = parser.parse_args()
    profile = load_profile()
    backends = {'A': lambda: MarvinBackend(companion_profile(profile)), 'B': lambda: MarvinBackend(profile)}
    arms = ('A', 'B') if args.arm == 'both' else (args.arm,)       # the left arm first, as everywhere else
    failed = False
    for arm in arms:
        state, _ = servo_off(backends[arm]())
        failed |= state != STATE_IDLE
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
