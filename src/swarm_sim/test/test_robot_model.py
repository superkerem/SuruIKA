import math
import re
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import pytest

PACKAGE = Path(__file__).parents[1]
PROTO = (PACKAGE / 'protos' / 'SwarmRobot.proto').read_text(encoding='utf-8')
URDF = ElementTree.parse(PACKAGE / 'urdf' / 'swarm_robot.urdf').getroot()
PLUGIN = URDF.find('webots/plugin')


def parameter(name):
    return float(PLUGIN.find(name).text)


def test_model_needs_no_download_or_mesh():
    lowered = PROTO.lower()
    for forbidden in ('http', 'webots://', 'externproto', 'mesh', 'imagetexture'):
        assert forbidden not in lowered


def test_five_tof_sensors_span_the_field_of_view():
    sensors = re.findall(
        r'DistanceSensor \{\s+translation 0\.1 0 0\.07\s+rotation 0 0 1 (\S+)\s+name "tof_(\d)"', PROTO
    )
    angles = [math.degrees(float(angle)) for angle, _ in sensors]
    assert [int(index) for _, index in sensors] == [0, 1, 2, 3, 4]
    assert angles == pytest.approx([-60.0, -30.0, 0.0, 30.0, 60.0])
    assert math.degrees(parameter('scanFieldOfView')) == pytest.approx(120.0)


def test_driver_geometry_matches_model():
    radii = {float(value) for value in re.findall(r'radius (0\.03\d+)', PROTO)}
    offsets = [float(value) for value in re.findall(r'anchor 0 (\S+) 0\.0325', PROTO)]
    assert radii == {parameter('wheelRadius')}
    assert max(offsets) - min(offsets) == pytest.approx(parameter('wheelSeparation'))


def test_battery_capacity_matches_model():
    capacity = float(re.search(r'battery \[58600, (\d+), 0\]', PROTO).group(1))
    assert capacity == parameter('batteryCapacity')


def test_speed_and_watchdog_limits():
    assert parameter('maxLinearSpeed') == 0.5
    assert parameter('commandTimeout') == 0.3


def test_automatic_device_topics_are_disabled():
    disabled = {
        device.get('reference')
        for device in URDF.findall('webots/device')
        if device.find('ros/enabled').text == 'false'
    }
    assert disabled == {f'tof_{index}' for index in range(5)}
