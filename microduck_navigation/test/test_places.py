from microduck_navigation_node.places import named_pose, read_places, write_places
import pytest


def test_places_and_route_round_trip_preserves_map_and_order(tmp_path):
    path = tmp_path / 'data' / 'places.yaml'
    data = read_places(path, 'lab', create=True)
    data['places'] = {'home': [0, 0, 0], 'desk': [1, 2, 0.5]}
    data['routes'] = {'round_trip': ['home', 'desk', 'home']}
    write_places(path, data)

    loaded = read_places(path, 'lab')
    assert loaded['routes']['round_trip'] == ['home', 'desk', 'home']
    assert named_pose(loaded, 'desk') == (1.0, 2.0, 0.5)
    with pytest.raises(ValueError, match='does not belong'):
        read_places(path, 'other')
    with pytest.raises(ValueError, match='Unknown place'):
        named_pose(loaded, 'door')


def test_non_finite_waypoint_is_rejected():
    with pytest.raises(ValueError, match='finite'):
        named_pose({'places': {'home': [0.0, 0.0, float('nan')]}}, 'home')
