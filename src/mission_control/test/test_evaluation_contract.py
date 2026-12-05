#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


WORKSPACE_DIR = Path(__file__).resolve().parents[3]
PACKAGE_DIR = WORKSPACE_DIR / "src" / "mission_control"
MAP_PACKAGE_DIR = WORKSPACE_DIR / "src" / "airhust_complete_mission"


def attribute_values(root, tag, attribute):
    return [node.attrib[attribute] for node in root.findall(tag) if attribute in node.attrib]


class CleanCloneLaunchContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bringup = ET.parse(PACKAGE_DIR / "launch" / "bringup.launch").getroot()
        cls.mission = ET.parse(MAP_PACKAGE_DIR / "launch" / "mission.launch").getroot()

    def test_bringup_starts_the_complete_stack_once_without_mock_inputs(self):
        include_files = attribute_values(self.bringup, "include", "file")
        self.assertEqual(
            sum(name.endswith("airhust_complete_mission)/launch/mission.launch")
                for name in include_files),
            1,
        )
        for package in (
            "perception_vision",
            "perception_pointcloud",
            "planning_avoidance",
        ):
            self.assertEqual(
                sum(package in name for name in include_files),
                1,
                package,
            )

        nodes = self.bringup.findall("node")
        node_types = attribute_values(self.bringup, "node", "type")
        self.assertEqual(node_types.count("mission_node.py"), 1)
        self.assertNotIn("mock_mission_input.py", node_types)
        self.assertEqual(len(nodes), 1)

    def test_bringup_and_spawner_share_seed_and_headless_arguments(self):
        args = {
            node.attrib["name"]: node.attrib.get("default")
            for node in self.bringup.findall("arg")
        }
        self.assertEqual(args["seed"], "-1")
        self.assertEqual(args["gui"], "true")
        self.assertEqual(args["interactive"], "false")
        self.assertEqual(args["obstacle_cross_height"], "2.0")
        self.assertEqual(args["gate_search_lane_offset"], "1.0")
        self.assertEqual(args["gate1_search_z"], "2.28")
        self.assertEqual(args["gate2_search_z"], "1.6")
        self.assertEqual(args["safe_hold_abort_timeout"], "15.0")
        self.assertEqual(args["avoidance_low_v_max"], "0.20")

        mission_args = {
            node.attrib["name"]: node.attrib.get("default")
            for node in self.mission.findall("arg")
        }
        self.assertEqual(mission_args["seed"], "-1")

        mission_include = next(
            node for node in self.bringup.findall("include")
            if "airhust_complete_mission)/launch/mission.launch"
            in node.attrib["file"]
        )
        passed = {
            arg.attrib["name"]: arg.attrib["value"]
            for arg in mission_include.findall("arg")
        }
        self.assertEqual(passed["seed"], "$(arg seed)")
        self.assertEqual(passed["gui"], "$(arg gui)")
        self.assertEqual(passed["interactive"], "$(arg interactive)")

        spawner = next(
            node for node in self.mission.findall("node")
            if node.attrib.get("type") == "spawn_random.py"
        )
        seed_param = next(
            param for param in spawner.findall("param")
            if param.attrib["name"] == "seed"
        )
        self.assertEqual(seed_param.attrib["value"], "$(arg seed)")

        spawner_source = (
            MAP_PACKAGE_DIR / "scripts" / "spawn_random.py"
        ).read_text(encoding="utf-8")
        self.assertIn("random.SystemRandom()", spawner_source)
        self.assertIn("seed = select_seed(requested_seed)", spawner_source)
        self.assertIn(
            'rospy.get_param("/run_id", "")',
            spawner_source,
        )
        self.assertIn(
            '"run_id": str(run_id or "")',
            spawner_source,
        )

        node_source = (
            PACKAGE_DIR / "scripts" / "mission_node.py"
        ).read_text(encoding="utf-8")
        self.assertIn(
            'rospy.get_param("/run_id", "")',
            node_source,
        )
        self.assertIn(
            "layout_gate1_status(",
            node_source,
        )
        self.assertIn(
            "self.layout_run_id",
            node_source,
        )

    def test_package_declares_runtime_integration_dependencies(self):
        package = ET.parse(PACKAGE_DIR / "package.xml").getroot()
        runtime_dependencies = {
            node.text for node in package
            if node.tag in ("depend", "exec_depend")
        }
        for dependency in (
            "airhust_complete_mission",
            "mavros",
            "perception_pointcloud",
            "perception_vision",
            "planning_avoidance",
        ):
            self.assertIn(dependency, runtime_dependencies)


class LivoxModelContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mission = ET.parse(MAP_PACKAGE_DIR / "launch" / "mission.launch").getroot()
        cls.model = ET.parse(
            MAP_PACKAGE_DIR / "models" / "livox_mid360" / "model.sdf"
        ).getroot()

    def test_repository_model_precedes_other_gazebo_model_paths(self):
        environments = self.mission.findall("env")
        model_path = next(
            node for node in environments
            if node.attrib.get("name") == "GAZEBO_MODEL_PATH"
        )
        prefix = "$(find airhust_complete_mission)/models:"
        self.assertTrue(model_path.attrib["value"].startswith(prefix))

    def test_laser_sensor_is_always_on_and_publishes_contract_topic(self):
        laser = next(
            sensor for sensor in self.model.iter("sensor")
            if sensor.attrib.get("name") == "laser_livox"
        )
        always_on = laser.find("always_on")
        self.assertIsNotNone(always_on)
        self.assertEqual(always_on.text.strip().lower(), "true")
        plugin = laser.find("plugin")
        self.assertIsNotNone(plugin)
        topic = plugin.find("ros_topic")
        self.assertIsNotNone(topic)
        self.assertEqual(topic.text.strip(), "/livox/lidar")

    def test_tracked_primary_vision_model_is_available(self):
        model_path = WORKSPACE_DIR / "src" / "perception_vision" / "models" / (
            "pad-yolo26n.onnx"
        )
        self.assertTrue(model_path.is_file())
        self.assertGreater(model_path.stat().st_size, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
