#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""The initial config of respeaker_node.py (src/respeaker_ros/config.py),
without ROS nor the device: the parameters given at start (e.g. by a launch
file) are written to the device, the others are read from it. Runs as a
rostest (ROS1) or by pytest (ROS2)."""

import os
import sys
import unittest


def config_py():
    "src/respeaker_ros/config.py, next to this file, or (run by the wrapper of catkin_virtualenv) of the package"
    here = os.path.dirname(os.path.abspath(globals().get('__file__', '')))
    path = os.path.join(here, os.pardir, 'src', 'respeaker_ros', 'config.py')
    if os.path.exists(path):
        return path
    import rospkg
    return os.path.join(rospkg.RosPack().get_path('respeaker_ros'), 'src', 'respeaker_ros', 'config.py')


# by its path: `import respeaker_ros` would need the device libraries (usb, pyaudio)
CONFIG_PY = config_py()
if sys.version_info[0] > 2:
    import importlib.util
    _spec = importlib.util.spec_from_file_location('respeaker_ros_config', CONFIG_PY)
    config = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(config)
else:
    import imp
    config = imp.load_source('respeaker_ros_config', CONFIG_PY)


class FakeDevice(object):

    def __init__(self, values):
        self.values = dict(values)
        self.written = {}

    def read(self, name):
        return self.values.get(name)

    def write(self, name, value):
        self.written[name] = value
        self.values[name] = value


class TestInitialConfig(unittest.TestCase):

    def test_given_written_others_read(self):
        device = FakeDevice({'AGCONOFF': 1, 'GAMMA_E': 1.0, 'ECHOONOFF': 1, 'AGCGAIN': 11.1})
        names = ['AGCONOFF', 'GAMMA_E', 'ECHOONOFF', 'AGCGAIN']
        result = config.initial_config(dict((name, None) for name in names),
                                       {'AGCONOFF': False, 'GAMMA_E': 2.5}, device.read, device.write)
        self.assertEqual(device.written, {'AGCONOFF': False, 'GAMMA_E': 2.5})
        self.assertEqual(result, {'AGCONOFF': False, 'GAMMA_E': 2.5, 'ECHOONOFF': 1, 'AGCGAIN': 11.1})

    def test_nothing_given(self):
        device = FakeDevice({'AGCONOFF': 1})
        result = config.initial_config({'AGCONOFF': None}, {}, device.read, device.write)
        self.assertEqual(device.written, {})
        self.assertEqual(result, {'AGCONOFF': 1})

    def test_given_parameters(self):
        params = {'~AGCONOFF': False, '~GAMMA_E': 2.5}
        given = config.given_parameters(['AGCONOFF', 'GAMMA_E', 'AGCGAIN'],
                                        lambda name: params.get(name))
        self.assertEqual(given, {'AGCONOFF': False, 'GAMMA_E': 2.5})


if __name__ == '__main__':
    try:
        import rostest
    except ImportError:
        unittest.main()
    else:
        rostest.rosrun('respeaker_ros', 'test_initial_config', TestInitialConfig)
