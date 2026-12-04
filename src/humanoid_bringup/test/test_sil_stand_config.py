"""Each SIL robot's stand keyframes against its controller config and generated URDF.
test_robot_configs checks the controller config itself."""
import pytest

from bringup_files import CONFIG, controller, load_yaml, sil_robots, urdf

ROBOTS = sil_robots()


def _keyframes(robot):
    return load_yaml(CONFIG, robot, 'stand_keyframes.yaml')


def test_the_default_robot_is_among_the_sil_robots():
    assert 'unitree_g1' in ROBOTS


@pytest.mark.parametrize('robot', ROBOTS)
def test_keyframes_name_the_controllers_joints(robot):
    # The controller drops a reference that lacks one of its joints or a position for it.
    keyframes = _keyframes(robot)
    joints = controller(robot, 'sil_stand.yaml')['joints']
    assert sorted(keyframes['joint_names']) == sorted(joints)
    for i, frame in enumerate(keyframes['keyframes']):
        assert len(frame['positions']) == len(keyframes['joint_names']), f'keyframe {i}'


@pytest.mark.parametrize('robot', ROBOTS)
def test_keyframe_positions_are_inside_the_joint_limits(robot):
    limits = {j.get('name'): j.find('limit') for j in urdf(robot).findall('joint')}
    keyframes = _keyframes(robot)
    for i, frame in enumerate(keyframes['keyframes']):
        for joint, position in zip(keyframes['joint_names'], frame['positions']):
            limit = limits.get(joint)
            assert limit is not None, f'{joint} has no <limit> in the {robot} URDF'
            lower, upper = float(limit.get('lower')), float(limit.get('upper'))
            assert lower <= position <= upper, \
                f'keyframe {i}: {joint} = {position} is outside [{lower}, {upper}]'
