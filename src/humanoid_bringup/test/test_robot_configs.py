"""Each robot's hand-written configs against its generated description and safety manifest.

Mistakes here only show when a robot is launched: a joint the controller leaves out, a joint
without gains, or linkage gains that the hardware component turns into motor gains the drive
silently clamps. Each controller check runs for every file in config/<robot>/ that configures the
controller.
"""
import os
import xml.etree.ElementTree as ET

import pytest

from bringup_files import (CONFIG, commanded_joints, configured_robots, controller, description_dir,
                           load_launch, load_yaml, transmissions, urdf, urdf_text)

ROBOTS = configured_robots()
# (robot, file) for every file that configures humanoid_mit_controller: a robot's controllers.yaml,
# and the SIL stand's.
CONTROLLER_FILES = [(robot, name) for robot in sorted(os.listdir(CONFIG))
                    for name in ('controllers.yaml', 'sil_stand.yaml')
                    if os.path.isfile(os.path.join(CONFIG, robot, name))]
LINKAGE_FILES = [(robot, name) for robot, name in CONTROLLER_FILES if transmissions(urdf(robot))]
TRANSPORTS = {'sil': 'humanoid_transport_mujoco/MujocoActuatorTransport',
              'hil': 'humanoid_transport_stm32/Stm32SerialTransport'}
MODES = [(robot, mode) for robot in ROBOTS for mode in TRANSPORTS
         if os.path.isfile(os.path.join(CONFIG, robot, f'{mode}.yaml'))]


def ids(files):
    return [f'{robot}/{name}' for robot, name in files]


def test_every_configured_robot_has_a_generated_description():
    for robot in ROBOTS:
        assert os.path.isdir(description_dir(robot)), f'{robot} has no generated description'


@pytest.mark.parametrize(('robot', 'name'), CONTROLLER_FILES, ids=ids(CONTROLLER_FILES))
def test_the_controller_commands_the_descriptions_command_joints(robot, name):
    # The hardware component sends damping until a controller owns every joint's tuple, so one
    # joint left out keeps the whole robot damped. A reference names its joints, in any order.
    assert sorted(controller(robot, name)['joints']) == sorted(commanded_joints(urdf(robot)))


@pytest.mark.parametrize(('robot', 'name'), CONTROLLER_FILES, ids=ids(CONTROLLER_FILES))
def test_the_gains_name_the_controllers_joints(robot, name):
    # The controller fails to load without a joint's kp and kd, and ROS ignores a gain for a joint
    # it does not command.
    parameters = controller(robot, name)
    assert sorted(parameters['gains']) == sorted(parameters['joints'])
    for joint, gains in parameters['gains'].items():
        assert set(gains) == {'kp', 'kd'}, joint


@pytest.mark.parametrize('robot', ROBOTS)
def test_the_sliders_offer_only_the_commanded_joints(robot):
    # The slider GUI offers every movable joint of the description it is given. The controller
    # ignores a linkage's input and coupler in a reference, so their sliders would do nothing.
    sliders = ET.fromstring(load_launch('leg').commanded_only(urdf_text(robot)))
    movable = [j.get('name') for j in sliders.findall('joint') if j.get('type') != 'fixed']
    assert sorted(movable) == sorted(commanded_joints(urdf(robot)))


@pytest.mark.parametrize(('robot', 'name'), LINKAGE_FILES, ids=ids(LINKAGE_FILES))
def test_linkage_gains_stay_inside_the_motors_caps(robot, name):
    # The hardware component multiplies the output joint's gains by ratio^2. The worst ratio is
    # the manifest's motor torque bound over the description's output torque bound, both
    # generated.
    root = urdf(robot)
    envelopes = load_yaml(description_dir(robot), 'config', 'safety_manifest.yaml')['envelopes']
    gains = controller(robot, name)['gains']
    for transmission in transmissions(root):
        envelope = envelopes[transmission.find('actuator').get('name')]
        output = next(j.get('name') for j in transmission.findall('joint')
                      if j.get('role') == 'output')
        joint = next(j for j in root.findall('joint') if j.get('name') == output)
        worst_ratio = envelope['torque_peak_nm'] / float(joint.find('limit').get('effort'))
        assert worst_ratio > 0.0, transmission.get('name')
        assert gains[output]['kp'] * worst_ratio ** 2 <= envelope['stiffness_max_nm_rad'], output
        assert gains[output]['kd'] * worst_ratio ** 2 <= envelope['damping_max_nm_s_rad'], output


@pytest.mark.parametrize(('robot', 'mode'), MODES)
def test_each_mode_selects_its_transport(robot, mode):
    params = load_yaml(CONFIG, robot, f'{mode}.yaml')['humanoidactuatorsystem']['ros__parameters']
    assert params['transport_plugin'] == TRANSPORTS[mode]
