#!/usr/bin/env python3
"""Smoke tests for microduck_description's URDF xacro (mirrors pt_description in pantilt_ros2)."""

import math
import os
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest

_SHARE = get_package_share_directory('microduck_description')
_XACRO_FILE = os.path.join(_SHARE, 'urdf', 'microduck.urdf.xacro')
_STATIC_URDF_FILE = os.path.join(_SHARE, 'urdf', 'microduck.urdf')

_LEG_JOINTS = ('hip_yaw', 'hip_roll', 'hip_pitch', 'knee', 'ankle')
_HEAD_JOINTS = ('neck_pitch', 'head_pitch', 'head_yaw', 'head_roll')
_ALL_JOINTS = (
    frozenset(f'{side}_{j}' for side in ('left', 'right') for j in _LEG_JOINTS)
    | frozenset(_HEAD_JOINTS)
    | frozenset({'jaw'})
)


def _run_xacro(*args):
    result = subprocess.run(['xacro', *args], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, f'xacro failed for {args}:\n{result.stderr}'
    return result.stdout


def _process_urdf():
    return ET.fromstring(_run_xacro(_XACRO_FILE))


def _mesh_paths(root):
    for mesh in root.iter('mesh'):
        filename = mesh.get('filename')
        if filename and filename.startswith('package://microduck_description/'):
            yield filename.removeprefix('package://microduck_description/')


def test_processes_to_valid_xml():
    root = _process_urdf()
    assert root.tag == 'robot'
    assert root.get('name') == 'microduck'


def test_all_15_joints_present_with_valid_limits():
    root = _process_urdf()
    joints = {j.get('name'): j for j in root.findall('joint') if j.get('type') != 'fixed'}
    assert set(joints) == _ALL_JOINTS
    for name, joint in joints.items():
        limit = joint.find('limit')
        assert limit is not None, f'{name} has no <limit>'
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        assert lower < upper, f'{name} lower={lower} >= upper={upper}'


def test_referenced_meshes_exist_on_disk():
    root = _process_urdf()
    paths = list(_mesh_paths(root))
    assert paths, 'no mesh references found'
    for rel_path in paths:
        full_path = os.path.join(_SHARE, rel_path)
        assert os.path.isfile(full_path), f'missing mesh {full_path}'


def test_leg_parent_child_chains():
    root = _process_urdf()
    parent_of = {
        j.find('child').get('link'): j.find('parent').get('link') for j in root.findall('joint')
    }
    for side in ('left', 'right'):
        assert parent_of[f'yaw2roll_{side}'] == 'trunk_base'
        assert parent_of[f'hip_{side}'] == f'yaw2roll_{side}'
        assert parent_of[f'upper_leg_{side}'] == f'hip_{side}'
        assert parent_of[f'leg_{side}'] == f'upper_leg_{side}'
        assert parent_of[f'ankle_{side}'] == f'leg_{side}'


def _canonicalize_ignoring_mesh_path_scheme(xml_string):
    # microduck.urdf deliberately uses ../meshes/... instead of package:// (works in any viewer).
    root = ET.fromstring(xml_string)
    for mesh in root.iter('mesh'):
        filename = mesh.get('filename')
        if filename:
            mesh.set(
                'filename',
                filename.removeprefix('package://microduck_description/').removeprefix('../'),
            )
    return ET.canonicalize(ET.tostring(root, encoding='unicode'), strip_text=True)


def test_static_urdf_matches_xacro_output():
    """Guards microduck.urdf against drifting out of sync with the xacro sources."""
    generated = _canonicalize_ignoring_mesh_path_scheme(_run_xacro(_XACRO_FILE))
    with open(_STATIC_URDF_FILE) as f:
        static = _canonicalize_ignoring_mesh_path_scheme(f.read())
    assert generated == static, (
        'microduck.urdf is stale — regenerate it with: '
        'xacro urdf/microduck.urdf.xacro > urdf/microduck.urdf, then re-apply the ../meshes/ '
        'path substitution'
    )


def test_static_urdf_mesh_paths_resolve_on_disk():
    urdf_dir = os.path.dirname(_STATIC_URDF_FILE)
    root = ET.parse(_STATIC_URDF_FILE).getroot()
    paths = [m.get('filename') for m in root.iter('mesh') if m.get('filename')]
    assert paths, 'no mesh references found in microduck.urdf'
    for rel_path in paths:
        assert rel_path.startswith('../meshes/'), f'unexpected mesh path scheme: {rel_path}'
        assert os.path.isfile(os.path.join(urdf_dir, rel_path)), f'missing mesh {rel_path}'


# RViz draws every mesh of a link in the URDF material of the link's first visual, so the colours
# live in the mesh files and the URDF has no materials.
def _visuals(root, link):
    return {
        os.path.splitext(os.path.basename(m.get('filename')))[0]: m.get('filename')
        for m in root.find(f"link[@name='{link}']").iter('mesh')
    }


def _colour(filename):
    path = os.path.join(_SHARE, filename.removeprefix('package://microduck_description/'))
    return ' '.join(
        ''.join(f'{round(float(c) * 255):02x}' for c in color.text.split()[:3])
        for color in ET.parse(path).findall('.//{*}diffuse/{*}color'))


def test_colours_are_stored_in_the_meshes():
    root = _process_urdf()
    assert not list(root.iter('material')), 'RViz would repaint whole links with one material'
    assert all(path.endswith('.dae') for path in _mesh_paths(root))


def test_parts_have_the_colours_of_the_real_cream_duck():
    # The paint table of Duck Deck (view.js), which takes the "Cream" colourway of Pollen's
    # simulator and adds the link boards that the CAD export leaves out.
    colours = {
        'f2efe8': 'top_head_shell trunk_base left_shell right_shell '
        'upper_leg_left upper_leg_right',
        '9b9892': 'face_part',
        '8b8b90': 'hip_l neck neck_pitch yaw_roll_motion leg_left leg_right power_support '
        'upper_leg_rigidity_plate_left upper_leg_rigidity_plate_right bearing_f6700 '
        '22x16x4_bearing__configuration__22x16x4_sealed shaft_sleeve yaw_bearing_surface',
        '1d1d1f': 'xl330_pg xl330_mg np_f550_f570_3200mah yaw2roll cable_guide',
        # Lighter than the motors, so that the boards stand out from them.
        '3a3a42': 'neck_link_pcb knee_link_pcb_left knee_link_pcb_right',
        '080809': 'prt0001',
        'ff7a2f': 'bottom_head_shell jaw ankle_left ankle_right foot_left foot_right',
        'ffb52e': 'eye soft_mouth_top jaw_soft',
        'ffd23f': 'sole_left__insert_molding sole_right__insert_molding',
        'ffc10e': 'th_6p_l5_8_w5_8_p2_00_ls4_5_tl',
        'e8eef2': 'flash_lens',
    }
    expected = {name: colour for colour, names in colours.items() for name in names.split()}
    meshes = {os.path.splitext(os.path.basename(p))[0]: p for p in _mesh_paths(_process_urdf())}
    assert {name: _colour(path) for name, path in meshes.items()} == expected


# The loader fills missing values with a dark ambient and a grey shine, which dulls the colour.
def test_mesh_colours_are_not_dulled_by_loader_defaults():
    for rel_path in set(_mesh_paths(_process_urdf())):
        for effect in ET.parse(os.path.join(_SHARE, rel_path)).findall('.//{*}effect'):
            values = {
                name: [float(c)
                       for c in effect.find(f'.//{{*}}{name}/{{*}}color').text.split()[:3]]
                for name in ('ambient', 'diffuse', 'specular', 'emission')
                if effect.find(f'.//{{*}}{name}') is not None
            }
            assert values.get('ambient') == values['diffuse'], rel_path
            # Only the circuit boards are glossy.
            glossy = values.get('specular') != [0.0, 0.0, 0.0]
            assert glossy == ('link_pcb' in rel_path), rel_path
            assert values.get('emission', [0])[0] > 0, rel_path


def test_body_and_legs_use_the_production_parts():
    root = _process_urdf()
    expected = {
        'trunk_base': {'trunk_base', 'left_shell', 'right_shell', 'np_f550_f570_3200mah'},
        'upper_leg_left': {'upper_leg_left', 'upper_leg_rigidity_plate_left', 'xl330_mg'},
        'upper_leg_right': {'upper_leg_right', 'upper_leg_rigidity_plate_right', 'xl330_mg'},
        'leg_left': {'leg_left', 'xl330_pg'},
        'ankle_right': {'ankle_right', 'foot_right', 'sole_right__insert_molding'},
    }
    for link, parts in expected.items():
        assert parts <= set(_visuals(root, link)), link


def test_hip_yaw_limits_follow_the_production_model():
    limits = {j.get('name'): j.find('limit') for j in _process_urdf().findall('joint')}
    for name, expected in (('left_hip_yaw', (-25, 30)), ('right_hip_yaw', (-30, 25))):
        actual = [math.degrees(float(limits[name].get(k))) for k in ('lower', 'upper')]
        assert actual == pytest.approx(expected, abs=0.01), name


def test_link_boards_are_on_the_neck_and_thighs():
    root = _process_urdf()
    for link, name in (('neck', 'neck_link_pcb'), ('upper_leg_left', 'knee_link_pcb_left'),
                       ('upper_leg_right', 'knee_link_pcb_right')):
        assert name in _visuals(root, link), link
