"""ROS spin thread and HTTP loop for the navigation status monitor."""

import os
import sys


def main():
    interpreter = os.environ.get('M1_TELEOP_PYTHON')
    if interpreter and os.path.abspath(sys.executable) != os.path.abspath(interpreter):
        os.execv(interpreter, [
            interpreter, '-m', 'm1_terrain_teleop_web.main', *sys.argv[1:]])

    import threading
    from pathlib import Path

    import rclpy
    import uvicorn
    import yaml
    from ament_index_python.packages import get_package_share_directory

    from .ros_bridge import MonitorBridge
    from .web_server import create_app

    share = Path(get_package_share_directory('m1_terrain_teleop_web'))
    config_path = share / 'config/teleop_web.yaml'
    if '--params-file' in sys.argv:
        config_path = Path(sys.argv[sys.argv.index('--params-file') + 1])
    defaults = yaml.safe_load(
        config_path.read_text()
    )['m1_terrain_teleop_web']['ros__parameters']
    rclpy.init()
    node = None
    stop = threading.Event()
    worker = None
    try:
        node = MonitorBridge(defaults)

        def background():
            while not stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)

        worker = threading.Thread(
            target=background, name='monitor-ros-bridge', daemon=True)
        worker.start()
        c = node.config
        print(
            '\n========================================'
            '\nM1 NAVIGATION AND SAFETY MONITOR'
            '\n========================================'
            '\nMode: GUARDED AUTONOMOUS NAVIGATION + EMERGENCY STOP'
            '\nManual motion controls: DISABLED'
            '\nEmergency stop: ' + c['ros.soft_estop_topic']
            + f'\nHTTP: http://{c["web.host"]}:{c["web.port"]}'
            + '\n========================================\n',
            flush=True,
        )
        uvicorn.run(
            create_app(node, share / 'static'),
            host=c['web.host'],
            port=c['web.port'],
            log_level='info',
            ws_max_size=4096,
            ws_max_queue=4,
        )
    finally:
        stop.set()
        if worker:
            worker.join(timeout=2)
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
