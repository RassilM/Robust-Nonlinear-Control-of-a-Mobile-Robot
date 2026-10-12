"""Keep Gazebo sessions separate and prevent competing controllers on one ROS domain."""

import fcntl
import os
from pathlib import Path
import tempfile
import uuid


class SimulationSession:
    """Hold a process lock until the launch exits; kernel cleanup also handles crashes."""

    def __init__(self, domain=None, lock_dir=None):
        self.domain = str(domain if domain is not None else os.environ.get('ROS_DOMAIN_ID', '0'))
        root = Path(lock_dir or Path(tempfile.gettempdir()) / f'tb3_rnc_{os.getuid()}')
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self._lock = (root / f'ros_domain_{int(self.domain)}.lock').open('a')
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._lock.close()
            raise RuntimeError(
                f'A tb3_robust_control simulation is already running on ROS domain {self.domain}. '
                'Stop it with Ctrl+C before starting another, or use a different ROS_DOMAIN_ID.') from None
        self.partition = os.environ.get('GZ_PARTITION') or f'tb3_rnc_{uuid.uuid4().hex}'

    def close(self):
        self._lock.close()
