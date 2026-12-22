"""Linux process-level singleton for the global Gazebo 4WS vehicle interface."""

import errno
import os
import socket
from contextlib import contextmanager


class InstanceAlreadyRunning(RuntimeError):
    """Another guarded interface owns this ROS domain in this network namespace."""


def lock_address():
    # rclpy.init() uses the ROS_DOMAIN_ID environment variable (default 0).
    # Canonicalize numeric spellings so e.g. 0 and 00 cannot bypass the guard.
    domain = int(os.environ.get('ROS_DOMAIN_ID') or '0')
    return f'\0anlorx.gazebo_vehicle_interface.domain.{domain}'


@contextmanager
def exclusive_interface():
    """Hold an atomic abstract Unix socket bind for the entire node lifetime.

    Linux automatically releases the address on close/process termination,
    including SIGKILL. No PID file, stale lock file or ROS discovery is needed.
    This guard is local to a Linux network namespace; it is not a DDS-wide lock.
    """
    address = lock_address()
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as owner:
        try:
            owner.bind(address)
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                domain = address.rsplit('.', 1)[-1]
                raise InstanceAlreadyRunning(
                    f'An interface already owns ROS_DOMAIN_ID={domain} in this '
                    'network namespace; refusing to create duplicate ROS endpoints. '
                    'Stop the existing interface or launch with '
                    'start_vehicle_interface:=false.'
                ) from exc
            # Fail closed on any other binding error as well.
            raise
        yield
