# -*- coding: utf-8 -*-
"""The initial config of respeaker_node.py, without ROS nor the device, so
that it is tested without them (test/test_initial_config.py)."""


def given_parameters(names, get):
    """{name: value} of the parameters of the device given at start (e.g.
    by a launch file), get('~NAME') returning None for those not given."""
    given = {}
    for name in names:
        value = get('~' + name)
        if value is not None:
            given[name] = value
    return given


def initial_config(config, given, read, write):
    """The first config of dynamic_reconfigure (ROS1) or of the parameters
    (ROS2): the parameters given at start are written to the device, the
    others are read from it."""
    for name in list(config.keys()):
        if name in given:
            write(name, given[name])
            config[name] = given[name]
        else:
            config[name] = read(name)
    return config
