"""
Checks on ekf.yaml and its launch wiring.

A wrong YAML block name or a misordered 15-value config is accepted
silently by robot_localization, so these are checked here instead.
"""

import pathlib

from ament_index_python.packages import get_package_share_directory
import yaml

SHARE = pathlib.Path(get_package_share_directory('mecanum_bringup'))

# robot_localization's order for every *_config list.
FIELDS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw',
          'vx', 'vy', 'vz', 'vroll', 'vpitch', 'vyaw',
          'ax', 'ay', 'az')


def params():
    text = (SHARE / 'config' / 'ekf.yaml').read_text()
    return yaml.safe_load(text)['ekf_node']['ros__parameters']


def fused(config):
    assert len(config) == len(FIELDS)
    return [name for name, on in zip(FIELDS, config) if on]


def test_wheels_give_speeds_only():
    assert fused(params()['odom0_config']) == ['vx', 'vy', 'vyaw']


def test_gyro_gives_turn_rate_only():
    assert fused(params()['imu0_config']) == ['vyaw']


def test_filter_estimates_odom_to_base_link():
    p = params()
    assert p['world_frame'] == p['odom_frame'] == 'odom'
    assert p['base_link_frame'] == 'base_link'
    assert p['publish_tf'] is True
    assert p['two_d_mode'] is True


def test_inputs_are_the_topics_our_nodes_publish():
    p = params()
    assert p['odom0'] == '/odom'
    assert p['imu0'] == '/imu/data_raw'


def test_launch_names_match_and_odometry_tf_is_off():
    launch = (SHARE / 'launch' / 'hardware.launch.py').read_text()
    # The node reads only the YAML block keyed by its name=.
    assert "name='ekf_node'" in launch
    assert "'ekf.yaml'" in launch
    # One publisher per TF edge: the EKF owns odom -> base_link.
    assert "{'publish_tf': False}" in launch
