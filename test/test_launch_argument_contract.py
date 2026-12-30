#!/usr/bin/env python3

from __future__ import annotations

import argparse
import importlib.util
import math
import re
import shlex
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

CONFIG_SCRIPT_PATH = SCRIPTS_DIR / "create_lidar_localization_config.py"
config_spec = importlib.util.spec_from_file_location(
    "create_lidar_localization_config",
    CONFIG_SCRIPT_PATH,
)
config_tool = importlib.util.module_from_spec(config_spec)
assert config_spec.loader is not None
config_spec.loader.exec_module(config_tool)

QUICKSTART_SCRIPT_PATH = SCRIPTS_DIR / "quickstart.py"
quickstart_spec = importlib.util.spec_from_file_location(
    "quickstart", QUICKSTART_SCRIPT_PATH
)
quickstart_tool = importlib.util.module_from_spec(quickstart_spec)
assert quickstart_spec.loader is not None
sys.modules[quickstart_spec.name] = quickstart_tool
quickstart_spec.loader.exec_module(quickstart_tool)


LAUNCH_ARG_RE = re.compile(r"DeclareLaunchArgument\(\s*['\"]([^'\"]+)['\"]")
LAUNCH_ARG_TABLE_RE = re.compile(
    r'^    \("(\w+)", "\w+", (?:float|int|bool|str),', re.M
)


def config_args(**overrides):
    defaults = {
        "map_path": "/maps/site.pcd",
        "output": "generated.yaml",
        "profile": "standalone",
        "cloud_topic": None,
        "imu_topic": None,
        "lidar_frame": None,
        "imu_frame": None,
        "require_cloud_time_field": False,
        "base_frame": "base_link",
        "odom_frame": "odom",
        "global_frame": "map",
        "use_sim_time": False,
        "lidar_tf": None,
        "no_publish_lidar_tf": False,
        "imu_tf": None,
        "no_publish_imu_tf": False,
        "initial_pose": None,
        "imu_mode": "profile",
        "enable_imu": False,
        "enable_continuous_time_deskew": False,
        "deskew_reference_time_sec": 0.0,
        "score_threshold": None,
        "reinitialization_trigger_threshold": 0.95,
        "reinitialization_trigger_gap_scale_sec": 30.0,
        "reinitialization_trigger_seed_translation_scale_m": 100.0,
        "reinitialization_trigger_reject_streak_scale": 200.0,
        "reinitialization_trigger_fitness_explosion_threshold": 1000.0,
        "voxel_leaf_size": None,
        "scan_max_range": None,
        "scan_min_range": None,
        "scan_period": 0.1,
        "ndt_resolution": 1.0,
        "ndt_threads": 4,
        "ndt_max_iterations": 35,
        "overwrite": False,
    }
    defaults.update(overrides)
    return argparse.Namespace(**defaults)


def declared_launch_arguments(launch_file: str) -> set[str]:
    text = (REPO_ROOT / "launch" / launch_file).read_text(encoding="utf-8")
    # quickstart.launch.py declares some of its arguments from a table.
    return set(LAUNCH_ARG_RE.findall(text)) | set(LAUNCH_ARG_TABLE_RE.findall(text))


def launch_file_from_command(command: str) -> str:
    for token in shlex.split(command):
        if token.endswith(".launch.py"):
            return token
    raise AssertionError(f"no launch file token found in command: {command}")


def launch_argument_keys_from_command(command: str) -> set[str]:
    launch_file_seen = False
    keys: set[str] = set()
    for token in shlex.split(command):
        if token.endswith(".launch.py"):
            launch_file_seen = True
            continue
        if launch_file_seen and ":=" in token:
            keys.add(token.split(":=", 1)[0])
    return keys


def assert_command_args_declared(testcase: unittest.TestCase, command: str) -> None:
    launch_file = launch_file_from_command(command)
    declared = declared_launch_arguments(launch_file)
    generated = launch_argument_keys_from_command(command)
    testcase.assertFalse(
        generated - declared,
        f"{launch_file} is missing DeclareLaunchArgument for {sorted(generated - declared)}",
    )


def nav2_launch_node_parameters(yaml_parameters: dict, **launch_arguments) -> dict:
    """The parameters that nav2_lidar_localization.launch.py starts the node with."""
    import yaml
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.utilities import evaluate_parameters

    from launch import LaunchContext

    path = REPO_ROOT / "launch" / "nav2_lidar_localization.launch.py"
    spec = importlib.util.spec_from_file_location("nav2_localization_launch", path)
    launch_file = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(launch_file)
    launch_file.get_package_share_directory = lambda _package: str(REPO_ROOT)

    with tempfile.TemporaryDirectory() as directory:
        yaml_path = Path(directory) / "site.yaml"
        yaml_path.write_text(
            yaml.safe_dump({"/**": {"ros__parameters": yaml_parameters}}),
            encoding="utf-8",
        )
        context = LaunchContext()
        context.launch_configurations.update(
            localization_param_dir=str(yaml_path), **launch_arguments
        )
        nodes = {}
        for entity in launch_file.generate_launch_description().entities:
            if isinstance(entity, (DeclareLaunchArgument, OpaqueFunction)):
                for action in entity.execute(context) or []:
                    action.execute(context)
            else:
                nodes[entity._Node__node_name] = entity
        merged = {}
        for source in evaluate_parameters(
            context, nodes["lidar_localization"]._Node__parameters
        ):
            if not isinstance(source, dict):
                data = yaml.safe_load(Path(source).read_text(encoding="utf-8"))
                source = data["/**"]["ros__parameters"]
            merged.update(source)
        return merged


def vehicle_edge_node_parameters(**launch_arguments) -> dict:
    """The parameters vehicle_edge.launch.py starts each node with, by node name."""
    import yaml
    from launch_ros.actions import LifecycleNode, Node
    from launch_ros.utilities import evaluate_parameters

    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(launch_arguments)
    found = {}

    def visit(entity):
        condition = getattr(entity, "condition", None)
        if condition is not None and not condition.evaluate(context):
            return
        if isinstance(entity, (Node, LifecycleNode)):
            merged = {}
            for source in evaluate_parameters(context, entity._Node__parameters or []):
                if not isinstance(source, dict):
                    data = yaml.safe_load(Path(source).read_text(encoding="utf-8"))
                    source = data["/**"]["ros__parameters"]
                merged.update(source)
            found.setdefault(entity._Node__node_name, {}).update(merged)
            return
        if type(entity).__name__ in (
            "DeclareLaunchArgument",
            "GroupAction",
            "IncludeLaunchDescription",
            "LaunchDescription",
            "OpaqueFunction",
            "PopLaunchConfigurations",
            "PushLaunchConfigurations",
            "SetLaunchConfiguration",
        ):
            for child in entity.visit(context) or []:
                visit(child)

    path = REPO_ROOT / "launch" / "vehicle_edge.launch.py"
    spec = importlib.util.spec_from_file_location("vehicle_edge_launch", path)
    launch_file = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(launch_file)
    visit(launch_file.generate_launch_description())
    return found


class TestLaunchArgumentContract(unittest.TestCase):
    def test_user_facing_launches_enable_deskew_by_default(self):
        for launch_file in ("global_localization_recovery.launch.py",):
            source = (REPO_ROOT / "launch" / launch_file).read_text(encoding="utf-8")
            self.assertRegex(
                source,
                r"DeclareLaunchArgument\(\s*['\"]use_continuous_time_deskew['\"]"
                r"[^)]*default_value=['\"]true['\"]",
                launch_file,
            )

    def test_yaml_respecting_launches_enable_deskew_by_default(self):
        for launch_file in (
            "lidar_localization.launch.py",
            "mid360_legged_localization.launch.py",
            "nav2_lidar_localization.launch.py",
        ):
            source = (REPO_ROOT / "launch" / launch_file).read_text(encoding="utf-8")
            self.assertRegex(
                source, r"'use_continuous_time_deskew': \(bool, True\)", launch_file
            )

    def test_nav2_launch_keeps_the_parameter_yaml(self):
        wanted = {
            "map_path": "/maps/site.pcd",
            "use_sim_time": True,
            "global_frame_id": "site",
            "odom_frame_id": "wheel_odom",
            "base_frame_id": "base_footprint",
            "imu_preintegration_use_base_frame_transform": True,
            "use_continuous_time_deskew": False,
            "continuous_time_deskew_reference_time_sec": 0.05,
        }
        parameters = nav2_launch_node_parameters(wanted)
        self.assertEqual({key: parameters[key] for key in wanted}, wanted)

        # Given arguments win, and these two have a launch default that wins.
        parameters = nav2_launch_node_parameters(
            {**wanted, "enable_map_odom_tf": False, "use_imu_preintegration": True},
            map_path="/maps/other.pcd",
            use_sim_time="false",
        )
        self.assertEqual(parameters["map_path"], "/maps/other.pcd")
        self.assertIs(parameters["use_sim_time"], False)
        self.assertEqual(parameters["base_frame_id"], "base_footprint")
        self.assertIs(parameters["enable_map_odom_tf"], True)
        self.assertIs(parameters["use_imu_preintegration"], False)

    def test_vehicle_edge_launch_reaches_every_node(self):
        try:
            nodes = vehicle_edge_node_parameters(
                map_path="/maps/city.pcd",
                occupancy_yaml="/maps/city.yaml",
                supervisor_standdown_rearm_sec="7.0",
            )
        except LookupError as error:  # the package is not installed yet
            self.skipTest(str(error))
        localizer = nodes["lidar_localization"]
        self.assertEqual(localizer["map_path"], "/maps/city.pcd")
        self.assertIs(localizer["use_gtsam_smoother"], True)
        self.assertIs(localizer["reject_above_score_threshold"], True)
        # The recovery launch would turn these two on.
        self.assertIs(localizer["use_imu_preintegration"], False)
        self.assertIs(localizer["use_continuous_time_deskew"], False)
        g2 = nodes["global_localization_node"]
        self.assertEqual(g2["map_path"], "/maps/city.pcd")
        self.assertEqual(g2["occupancy_yaml"], "/maps/city.yaml")
        self.assertEqual(g2["bbs_num_threads"], 4)
        self.assertEqual(g2["near_search_radius_m"], 150.0)
        self.assertEqual(g2["near_search_retry_radius_m"], 40.0)
        self.assertEqual(g2["angular_resolution_deg"], 5.0)
        self.assertEqual(g2["registration_sensor_height_m"], 0.0)
        # Both match the same part of the scan: the parameter file's, or as given.
        self.assertEqual(localizer["scan_max_range"], 100.0)
        self.assertEqual(g2["max_range_m"], localizer["scan_max_range"])
        self.assertEqual(g2["ndt_scan_max_range"], localizer["scan_max_range"])
        self.assertEqual(g2["ndt_num_threads"], 4)
        self.assertEqual(g2["z_min_m"], 2.0)
        self.assertIs(g2["registration_seed_slope"], True)
        self.assertIs(g2["registration_restarts"], True)
        supervisor = nodes["reinitialization_supervisor_node"]
        self.assertIs(supervisor["seed_refined_pose"], True)
        self.assertEqual(supervisor["cross_check_ambiguous_retries"], 3)
        self.assertIs(supervisor["light_cross_check"], True)
        self.assertEqual(supervisor["twist_topic"], "/twist")
        self.assertEqual(supervisor["max_walk_answer_age_sec"], 25.0)
        self.assertEqual(supervisor["standdown_rearm_sec"], 7.0)  # as given
        gate = nodes["localization_safety_gate"]
        self.assertIs(gate["hold_until_reset_verified"], True)

    def test_quickstart_launch_passes_the_search_arguments_it_is_given(self):
        import launch_ros.utilities
        from launch.actions import DeclareLaunchArgument

        from launch import LaunchContext

        path = REPO_ROOT / "launch" / "quickstart.launch.py"
        spec = importlib.util.spec_from_file_location("quickstart_launch", path)
        launch_file = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(launch_file)
        launch_file.get_package_share_directory = lambda _package: str(REPO_ROOT)
        entities = launch_file.generate_launch_description().entities
        context = LaunchContext()
        context.launch_configurations.update(
            localization_param_dir="site.yaml",
            map_path="map.ply",
            pose_state_path="pose.json",
            g2_near_search_radius_m="100.0",
            g2_ndt_num_threads="4",
            supervisor_seed_refined_pose="true",
            supervisor_max_attempts="9",
        )
        declared = {a.name for a in entities if isinstance(a, DeclareLaunchArgument)}
        self.assertEqual(
            launch_file.ignored_arguments(context.launch_configurations, declared),
            ["supervisor_max_attempts"],  # max_global_attempts here
        )
        nodes = {}
        for entity in entities:
            if isinstance(entity, DeclareLaunchArgument):
                entity.execute(context)
            elif hasattr(entity, "_Node__node_name"):
                merged = {}
                for source in launch_ros.utilities.evaluate_parameters(
                    context, entity._Node__parameters
                ):
                    merged.update(source)
                nodes[entity._Node__node_name] = merged
        g2 = nodes["global_localization_node"]
        self.assertEqual(g2["near_search_radius_m"], 100.0)
        self.assertEqual(g2["ndt_num_threads"], 4)
        self.assertEqual(g2["max_range_m"], 0.0)
        supervisor = nodes["reinitialization_supervisor_node"]
        self.assertIs(supervisor["seed_refined_pose"], True)
        self.assertEqual(supervisor["twist_topic"], "/twist")

    def test_vehicle_edge_launch_receives_the_cloud_reliably_only_when_asked(self):
        key = "qos_overrides./lidar/points.subscription.reliability"
        for value, wanted in (("false", None), ("true", "reliable")):
            with self.subTest(cloud_reliable=value):
                try:
                    nodes = vehicle_edge_node_parameters(
                        map_path="/maps/city.pcd",
                        occupancy_yaml="/maps/city.yaml",
                        cloud_topic="/lidar/points",
                        cloud_reliable=value,
                        scan_max_range="60",
                        g2_ndt_scan_max_range="50",
                    )
                except LookupError as error:  # the package is not installed yet
                    self.skipTest(str(error))
                localizer = nodes["lidar_localization"]
                self.assertEqual(localizer.get(key), wanted)
                self.assertEqual(localizer["scan_max_range"], 60.0)
                g2 = nodes["global_localization_node"]
                self.assertEqual(g2["max_range_m"], 60.0)
                self.assertEqual(g2["ndt_scan_max_range"], 50.0)  # as given
                self.assertEqual(localizer["map_path"], "/maps/city.pcd")

    def test_presets_with_an_initial_pose_have_a_unit_quaternion(self):
        import yaml

        for preset in sorted((REPO_ROOT / "param").glob("*.yaml")):
            data = yaml.safe_load(preset.read_text(encoding="utf-8"))
            parameters = data.get("/**", {}).get("ros__parameters", {})
            if parameters.get("set_initial_pose"):
                norm = math.hypot(*(parameters[f"initial_pose_q{k}"] for k in "xyzw"))
                with self.subTest(preset=preset.name):
                    self.assertAlmostEqual(norm, 1.0, places=3)

    def test_documented_localization_launches_use_declared_arguments(self):
        for doc in (
            REPO_ROOT / "README.md",
            *sorted((REPO_ROOT / "docs").rglob("*.md")),
        ):
            text = doc.read_text(encoding="utf-8").replace("\\\n", " ")
            for launch_file, arguments in re.findall(
                r"ros2 launch lidar_localization_ros2 "
                r"(\S*lidar_localization\.launch\.py|mid360\S+\.launch\.py)([^\n`]*)",
                text,
            ):
                used = set(re.findall(r"(\w+):=", arguments))
                with self.subTest(doc=doc.name, launch_file=launch_file):
                    self.assertLessEqual(used, declared_launch_arguments(launch_file))

    def test_quickstart_rviz_shows_the_detected_scan_and_the_latched_map(self):
        spec = importlib.util.spec_from_file_location(
            "quickstart_launch_for_rviz", REPO_ROOT / "launch" / "quickstart.launch.py"
        )
        launch = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(launch)
        import yaml

        for rviz_file in ("localization.rviz", "localization_mid360.rviz"):
            text = (REPO_ROOT / "rviz" / rviz_file).read_text(encoding="utf-8")
            config = yaml.safe_load(
                launch.rviz_config_for(text, "/livox/lidar", "/localization/pose")
            )
            displays = {
                display["Name"]: display.get("Topic", {})
                for display in config["Visualization Manager"]["Displays"]
            }
            self.assertEqual(displays["Live Scan"]["Value"], "/livox/lidar", rviz_file)
            self.assertEqual(
                displays["Live Scan"]["Reliability Policy"], "Best Effort", rviz_file
            )
            self.assertEqual(
                displays["Local Map"]["Durability Policy"], "Transient Local", rviz_file
            )
            pose = [
                display["Topic"]["Value"]
                for display in config["Visualization Manager"]["Displays"]
                if display["Class"] == "rviz_default_plugins/PoseWithCovariance"
            ]
            self.assertEqual(pose, ["/localization/pose"], rviz_file)

    def test_quickstart_defaults_to_asset_gated_global_initialization(self):
        source = (REPO_ROOT / "launch" / "quickstart.launch.py").read_text(
            encoding="utf-8"
        )
        self.assertRegex(
            source,
            r"DeclareLaunchArgument\(\s*['\"]enable_global_initialization['\"]"
            r"[^)]*default_value=['\"]true['\"]",
        )
        self.assertIn("global_initialization_ready", source)

    def test_quickstart_command_uses_declared_launch_arguments(self):
        args = quickstart_tool.build_arg_parser().parse_args(
            [
                "--map",
                "/maps/site.pcd",
                "--occupancy-map",
                "/maps/site.yaml",
                "--profile",
                "mid360",
                "--no-discover-topics",
            ]
        )
        generated_config_args = quickstart_tool._config_args(
            args, "/livox/points", "/livox/imu"
        )
        command = shlex.join(
            quickstart_tool.launch_parts(
                args,
                generated_config_args,
                Path("/tmp/quickstart.yaml"),
                Path("/tmp/quickstart-pose.json"),
            )
        )

        assert_command_args_declared(self, command)

    def test_config_generator_commands_use_declared_launch_arguments(self):
        for profile in ("standalone", "nav2", "mid360"):
            with self.subTest(profile=profile):
                tool_args = config_args(
                    profile=profile,
                    output=f"/tmp/{profile}.yaml",
                    lidar_tf=[0.0, 0.1, 0.2, 0.0, 0.0, 0.3],
                    imu_tf=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0],
                    use_sim_time=True,
                    enable_continuous_time_deskew=(profile == "mid360"),
                )
                command = config_tool.launch_command(tool_args, Path(tool_args.output))

                assert_command_args_declared(self, command)

    def test_nav2_launch_declares_generated_imu_overrides(self):
        declared = declared_launch_arguments("nav2_lidar_localization.launch.py")

        self.assertIn("use_imu_preintegration", declared)
        self.assertIn("imu_preintegration_use_base_frame_transform", declared)
        self.assertIn("use_continuous_time_deskew", declared)
        self.assertIn("continuous_time_deskew_reference_time_sec", declared)

    def test_global_recovery_launch_passes_core_localization_overrides(self):
        declared = declared_launch_arguments("global_localization_recovery.launch.py")

        for key in (
            "imu_topic",
            "global_frame_id",
            "odom_frame_id",
            "base_frame_id",
            "publish_lidar_tf",
            "lidar_frame_id",
            "publish_imu_tf",
            "imu_frame_id",
            "use_imu_preintegration",
            "imu_preintegration_use_base_frame_transform",
            "use_continuous_time_deskew",
            "continuous_time_deskew_reference_time_sec",
            "supervisor_recovery_confirmation_samples",
            "start_localization",
            "supervisor_confirm_cross_check",
            "supervisor_cross_check_mismatch_m",
            "supervisor_cross_check_ambiguous_retries",
            "supervisor_light_cross_check",
            "supervisor_standdown_rearm_sec",
            "supervisor_max_seed_speed_mps",
            "supervisor_max_seed_latency_sec",
            "supervisor_max_walk_answer_age_sec",
            "supervisor_odometry_confirmation_mode",
            "g2_nms_radius_m",
            "g2_z_min_m",
            "g2_z_max_m",
            "g2_max_range_m",
            "g2_sparse_band_min_points",
            "g2_global_search_engine",
            "g2_bbs3d_top_k",
            "g2_bbs3d_timeout_sec",
            "g2_bbs3d_num_threads",
            "g2_bbs3d_min_level_res_m",
            "g2_ndt_local_map_radius",
            "g2_ndt_scan_max_range",
            "g2_ndt_num_threads",
            "g2_bbs_num_threads",
            "g2_near_search_radius_m",
            "g2_near_search_retry_radius_m",
            "g2_registration_seed_slope",
            "g2_registration_restarts",
            "g2_near_search_min_inlier_ratio",
            "supervisor_near_answer_max_fitness",
            "supervisor_seed_refined_pose",
            "g2_search_nice",
        ):
            with self.subTest(key=key):
                self.assertIn(key, declared)


if __name__ == "__main__":
    sys.exit(unittest.main())
