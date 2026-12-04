"""Every key a parameter file sets for one of this project's nodes is a parameter that node declares.

ROS drops an override for a parameter no node declares, so a misspelt or retired key does nothing,
silently. Each node's generate_parameter_library schema, installed with its package, lists what it
declares.
"""
import fnmatch
import glob
import os

from ament_index_python.packages import get_package_share_directory
import pytest

from bringup_files import CONFIG, PACKAGE, ROBOTS, load_yaml


def schema(package, name, prefix=''):
    """The parameters `package`'s installed schema `name`.yaml declares, dotted, under `prefix`."""
    def leaves(tree, path):
        for key, value in tree.items():
            # A mapped parameter, `__map_joints`, is declared once per name in `joints`.
            key = '*' if key.startswith('__map_') else key
            if 'type' in value:
                yield path + key
            else:
                yield from leaves(value, f'{path}{key}.')
    groups = load_yaml(get_package_share_directory(package), f'{name}.yaml')
    return {parameter for tree in groups.values() for parameter in leaves(tree, prefix)}


# Node name -> the parameters it declares, as fnmatch patterns ('*' stands for a joint name).
DECLARED = {
    'humanoid_mit_controller': schema('humanoid_mit_controller', 'mit_controller_parameters'),
    'humanoidactuatorsystem': schema('humanoid_actuator_system', 'actuator_system_parameters'),
    'mujoco_sim': schema('humanoid_transport_mujoco', 'mujoco_sim_parameters'),
    'stm32_serial': schema('humanoid_transport_stm32', 'stm32_serial_parameters') |
    schema('humanoid_transport_stm32', 'stm32_joint_wiring_parameters', 'joints.*.'),
}

PARAMETER_FILES = sorted(
    glob.glob(os.path.join(CONFIG, '**', '*.yaml'), recursive=True) +
    glob.glob(os.path.join(PACKAGE, 'policies', '*', '*.yaml')) +
    glob.glob(os.path.join(ROBOTS, '*', 'config', 'stm32_wiring.yaml')))


def keys(tree, path=''):
    """The dotted parameter names a ros__parameters mapping sets, nested or written dotted."""
    for key, value in tree.items():
        if isinstance(value, dict):
            yield from keys(value, f'{path}{key}.')
        else:
            yield path + key


# (file, node) for every section of a file that sets one of our nodes' parameters.
SECTIONS = [(path, node) for path in PARAMETER_FILES for node, section in load_yaml(path).items()
            if node in DECLARED and 'ros__parameters' in section]


def label(path):
    return os.path.relpath(path, ROBOTS if path.startswith(ROBOTS) else PACKAGE)


def test_every_node_checked_has_a_parameter_file():
    assert {node for _, node in SECTIONS} == set(DECLARED)


@pytest.mark.parametrize(('path', 'node'), SECTIONS,
                         ids=[f'{label(path)}:{node}' for path, node in SECTIONS])
def test_every_key_is_a_declared_parameter(path, node):
    parameters = load_yaml(path)[node]['ros__parameters']
    undeclared = [key for key in keys(parameters)
                  if not any(fnmatch.fnmatchcase(key, p) for p in DECLARED[node])]
    assert not undeclared, f'{node} declares no parameter {undeclared}'
