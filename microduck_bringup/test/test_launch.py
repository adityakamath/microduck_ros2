"""Check that the bringup launch files and configuration load from the installed package."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import get_launch_description_from_python_launch_file
import pytest
import yaml

SHARE = Path(get_package_share_directory('microduck_bringup'))


@pytest.mark.parametrize('name', ['bringup', 'record', 'replay', 'sim'])
def test_launch_file_loads(name):
    path = SHARE / 'launch' / f'{name}.launch.py'
    assert get_launch_description_from_python_launch_file(str(path)).entities


@pytest.mark.parametrize('name', ['bag_qos', 'joy_teleop'])
def test_config_is_a_mapping(name):
    assert isinstance(yaml.safe_load((SHARE / 'config' / f'{name}.yaml').read_text()), dict)
