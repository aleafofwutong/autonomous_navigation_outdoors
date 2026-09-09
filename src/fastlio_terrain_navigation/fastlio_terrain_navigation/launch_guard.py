"""Validation and process locks shared by terrain-navigation launch files."""

import fcntl
import os
from pathlib import Path


_HELD_LOCKS = {}
_TRUE_VALUES = frozenset(('1', 'true'))
_FALSE_VALUES = frozenset(('0', 'false'))


def parse_launch_boolean(value, name):
    """Parse the boolean spellings accepted by ROS launch conditions."""
    normalized = str(value).strip().lower()
    if normalized in _TRUE_VALUES:
        return True
    if normalized in _FALSE_VALUES:
        return False
    raise RuntimeError(
        "%s must be true, false, 1, or 0; got %r" % (name, value)
    )


def acquire_process_lock(name, lock_directory='/tmp'):
    """Hold a non-blocking lock until this launch process exits.

    Repeated acquisition in the same process is intentional: the Gazebo demo
    acquires the pipeline lock before including the navigation launch file.
    """
    domain_id = os.environ.get('ROS_DOMAIN_ID', '0')
    key = (str(Path(lock_directory).resolve()), name, domain_id)
    if key in _HELD_LOCKS:
        return _HELD_LOCKS[key]

    filename = 'fastlio_terrain_%s_uid%d_domain%s.lock' % (
        name.replace('/', '_'),
        os.getuid(),
        domain_id,
    )
    path = Path(lock_directory) / filename
    handle = path.open('a+', encoding='ascii')
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        handle.seek(0)
        holder = handle.read().strip() or 'unknown process'
        handle.close()
        raise RuntimeError(
            "terrain navigation instance %r is already running (%s); "
            'stop the existing launch with Ctrl+C before starting another'
            % (name, holder)
        ) from error

    handle.seek(0)
    handle.truncate()
    handle.write('pid=%d' % os.getpid())
    handle.flush()
    _HELD_LOCKS[key] = handle
    return handle
