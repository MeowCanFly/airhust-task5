#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import importlib.util
import random
import sys
import types
import unittest
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "scripts" / "spawn_random.py"


def load_spawner_module():
    rospy = types.ModuleType("rospy")
    rospy.Publisher = object
    rospy.ServiceProxy = object

    gazebo_msgs = types.ModuleType("gazebo_msgs")
    gazebo_srv = types.ModuleType("gazebo_msgs.srv")
    gazebo_srv.SpawnModel = object

    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msg.Pose = object
    geometry_msg.Point = object

    std_msgs = types.ModuleType("std_msgs")
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = object

    modules = {
        "rospy": rospy,
        "gazebo_msgs": gazebo_msgs,
        "gazebo_msgs.srv": gazebo_srv,
        "geometry_msgs": geometry_msgs,
        "geometry_msgs.msg": geometry_msg,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msg,
    }
    previous = {name: sys.modules.get(name) for name in modules}
    sys.modules.update(modules)
    try:
        spec = importlib.util.spec_from_file_location("spawn_random_under_test", SOURCE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for name, value in previous.items():
            if value is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = value


class SpawnSeedTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spawner = load_spawner_module()

    def test_explicit_seed_is_preserved_and_reproducible(self):
        seed = self.spawner.select_seed(7)
        self.assertEqual(seed, 7)
        random.seed(seed)
        first = [random.random() for _ in range(6)]
        random.seed(self.spawner.select_seed(7))
        second = [random.random() for _ in range(6)]
        self.assertEqual(first, second)

    def test_auto_seed_is_a_valid_nonnegative_integer(self):
        seed = self.spawner.select_seed(-1)
        self.assertIsInstance(seed, int)
        self.assertGreaterEqual(seed, 0)
        self.assertLess(seed, 2 ** 31)


if __name__ == "__main__":
    unittest.main(verbosity=2)
