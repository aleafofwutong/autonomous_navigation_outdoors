import math
from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE_DIR = Path(__file__).resolve().parents[1]


def test_gazebo_course_has_separate_four_centimeter_ribbons():
    root = ET.parse(
        PACKAGE_DIR / 'worlds' / 'red_boundary_course.world'
    ).getroot()
    world = root.find('world')
    models = {model.get('name'): model for model in world.findall('model')}

    assert 'left_red_boundary' in models
    assert 'right_red_boundary' in models
    for name, expected_y in (
        ('left_red_boundary', 1.0),
        ('right_red_boundary', -1.0),
    ):
        tape = models[name].find("./link/visual[@name='tape']")
        pose = [float(value) for value in tape.findtext('pose').split()]
        size = [
            float(value)
            for value in tape.findtext('./geometry/box/size').split()
        ]
        assert math.isclose(pose[1], expected_y)
        assert math.isclose(pose[2], 1.20)
        assert math.isclose(size[2], 0.04)
        curve = models[name].find("./link/visual[@name='curve_tape']")
        assert len(curve.findall('./geometry/polyline/point')) == 14
        ramp = models[name].find("./link/visual[@name='ramp_tape']")
        ramp_pose = [
            float(value) for value in ramp.findtext('pose').split()
        ]
        assert math.isclose(ramp_pose[2], 1.70)
        assert math.isclose(ramp_pose[4], -math.atan(0.25), abs_tol=1e-6)


def test_gazebo_robot_has_forward_camera_for_ribbon_follower():
    root = ET.parse(
        PACKAGE_DIR / 'urdf' / 'x30_gazebo.urdf.xacro'
    ).getroot()
    camera = root.find(
        ".//gazebo[@reference='front_camera_link']/sensor[@type='camera']"
    )

    assert camera is not None
    assert camera.findtext('./camera/image/width') == '640'
    assert camera.findtext('./camera/image/height') == '480'
    assert camera.findtext('./camera/horizontal_fov') == '2.09439510'
    assert camera.findtext('./plugin/camera_name') == 'red_boundary_camera'


def test_red_boundary_gazebo_launch_isolated_to_simulation_command_topic():
    source = (
        PACKAGE_DIR / 'launch' / 'gazebo_red_boundary_demo.launch.py'
    ).read_text(encoding='utf-8')

    assert "command_topic = '/red_boundary/sim_cmd_vel'" in source
    assert "'flat_terrain': False" in source
    assert "'terrain_profile': 'red_boundary_course'" in source
    assert "'camera_pose_verified': True" in source
    assert "'use_terrain_guard': False" in source
    assert "'image_topic': '/red_boundary_camera/image_raw'" in source
    assert "'odometry_topic': '/Odometry'" in source
    assert "'expected_lane_width': 2.0" in source
    assert (
        "DeclareLaunchArgument('motion_enabled', default_value='true')"
        in source
    )
