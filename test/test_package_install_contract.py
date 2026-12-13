#!/usr/bin/env python3

from __future__ import annotations

import os
import re
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]


ROS_RUN_SCRIPTS = {
    "scripts/check_lidar_localization_bringup.py",
    "scripts/create_lidar_localization_config.py",
    "scripts/quickstart.py",
    "scripts/startup_initialization_node.py",
    "scripts/watch_alignment.py",
    "scripts/watch_startup.py",
}
BOOTSTRAP_SCRIPT = "scripts/bootstrap_colcon_workspace.sh"


def cmake_script_groups(text: str) -> dict[str, list[str]]:
    groups = {}
    pattern = re.compile(
        r"set\((?P<name>LIDAR_LOCALIZATION_[A-Z_]+_SCRIPTS)\s+(?P<body>.*?)\)",
        re.DOTALL,
    )
    for match in pattern.finditer(text):
        groups[match.group("name")] = re.findall(
            r"scripts/[^\s)]+", match.group("body")
        )
    return groups


def cmake_install_programs() -> set[str]:
    text = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    groups = cmake_script_groups(text)
    match = re.search(
        r"install\(PROGRAMS(?P<body>.*?)DESTINATION\s+lib/\$\{PROJECT_NAME\}\)",
        text,
        re.DOTALL,
    )
    if match is None:
        raise AssertionError(
            "install(PROGRAMS ... DESTINATION lib/${PROJECT_NAME}) not found"
        )
    body = match.group("body")
    programs = set(re.findall(r"scripts/[^\s)]+", body))
    for variable in re.findall(r"\$\{([A-Z_]+)\}", body):
        if variable not in groups:
            raise AssertionError(f"unknown install(PROGRAMS) variable: {variable}")
        programs.update(groups[variable])
    return programs


class TestPackageInstallContract(unittest.TestCase):
    def test_user_facing_ros_run_scripts_are_installed(self):
        installed = cmake_install_programs()

        self.assertFalse(
            ROS_RUN_SCRIPTS - installed,
            f"missing install(PROGRAMS) entries: {sorted(ROS_RUN_SCRIPTS - installed)}",
        )

    def test_user_facing_ros_run_scripts_are_executable(self):
        for relative_path in sorted(ROS_RUN_SCRIPTS):
            with self.subTest(relative_path=relative_path):
                path = REPO_ROOT / relative_path

                self.assertTrue(path.exists())
                self.assertTrue(
                    os.access(path, os.X_OK), f"{relative_path} is not executable"
                )

    def test_grouped_install_scripts_exist_and_are_unique(self):
        cmake_text = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        groups = cmake_script_groups(cmake_text)
        grouped_scripts = [script for values in groups.values() for script in values]

        self.assertTrue(groups, "no grouped script lists found")
        self.assertEqual(len(grouped_scripts), len(set(grouped_scripts)))
        self.assertEqual(cmake_install_programs(), set(grouped_scripts))
        for relative_path in sorted(grouped_scripts):
            with self.subTest(relative_path=relative_path):
                self.assertTrue((REPO_ROOT / relative_path).is_file())

    def test_dynamic_obstacle_injector_is_installed_for_ros2_run(self):
        cmake_text = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        relative_path = "tools/benchmark/dynamic_obstacles.py"

        self.assertRegex(
            cmake_text,
            r"install\(PROGRAMS\s+" + re.escape(relative_path) + r"\s+"
            r"DESTINATION\s+lib/\$\{PROJECT_NAME\}\)",
        )
        self.assertTrue(os.access(REPO_ROOT / relative_path, os.X_OK))
        self.assertTrue(
            (REPO_ROOT / "launch" / "dynamic_obstacles.launch.py").is_file()
        )

    def test_map_change_detector_is_installed_with_its_launch_file(self):
        cmake_text = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        relative_path = "tools/perception/map_change_detector.py"

        self.assertRegex(
            cmake_text,
            r"install\(PROGRAMS\s+" + re.escape(relative_path) + r"\s+"
            r"DESTINATION\s+lib/\$\{PROJECT_NAME\}\)",
        )
        self.assertTrue(os.access(REPO_ROOT / relative_path, os.X_OK))
        self.assertTrue(
            (REPO_ROOT / "launch" / "map_change_detector.launch.py").is_file()
        )

    def test_localization_safety_gate_is_installed_with_its_launch_file(self):
        cmake_text = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        recovery = re.search(
            r"set\(LIDAR_LOCALIZATION_RECOVERY_SCRIPTS(.*?)\)", cmake_text, re.S
        )
        self.assertIsNotNone(recovery)
        for name in (
            "localization_safety_gate.py",
            "localization_safety_gate_policy.py",
        ):
            self.assertIn(f"scripts/{name}", recovery.group(1))
            self.assertTrue(os.access(REPO_ROOT / "scripts" / name, os.X_OK))
        self.assertTrue(
            (REPO_ROOT / "launch" / "localization_safety_gate.launch.py").is_file()
        )

    def test_safety_stack_launch_includes_its_parts_without_argument_clashes(self):
        launch_dir = REPO_ROOT / "launch"
        stack = (launch_dir / "localization_safety_stack.launch.py").read_text(
            encoding="utf-8"
        )
        for part in (
            "lidar_localization.launch.py",
            "global_localization_recovery.launch.py",
            "localization_safety_gate.launch.py",
        ):
            self.assertIn(f"'{part}'", stack)
            self.assertTrue((launch_dir / part).is_file())

        # The included files share one launch configuration: a gate argument that
        # a localizer launch also declares takes whichever default came first.
        def declared(name):
            text = (launch_dir / name).read_text(encoding="utf-8")
            names = set(re.findall(r"DeclareLaunchArgument\(\s*['\"]([^'\"]+)", text))
            names.update(re.findall(r"^    \('([a-z_]+)',", text, re.M))
            return names

        gate = declared("localization_safety_gate.launch.py")
        self.assertIn("cmd_vel_in", gate)
        localizer = declared("lidar_localization.launch.py") | declared(
            "global_localization_recovery.launch.py"
        )
        self.assertEqual(gate & localizer, {"use_sim_time"})
        self.assertFalse(
            declared("localization_safety_stack.launch.py") & (gate | localizer)
        )

    def test_map_diff_object_detector_is_installed_with_its_launch_file(self):
        cmake_text = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        relative_path = "tools/perception/map_diff_object_detector.py"

        self.assertRegex(
            cmake_text,
            r"install\(PROGRAMS\s+" + re.escape(relative_path) + r"\s+"
            r"DESTINATION\s+lib/\$\{PROJECT_NAME\}\)",
        )
        self.assertTrue(os.access(REPO_ROOT / relative_path, os.X_OK))
        self.assertTrue(
            (REPO_ROOT / "launch" / "map_diff_object_detector.launch.py").is_file()
        )
        # The detector imports its map reader from the injector, installed beside it.
        self.assertIn("tools/benchmark/dynamic_obstacles.py", cmake_text)
        package_text = (REPO_ROOT / "package.xml").read_text(encoding="utf-8")
        # A run-time dependency: <depend> (the localizer also builds against it)
        # covers it as well as <exec_depend>.
        self.assertRegex(
            package_text, r"<(?:exec_)?depend>vision_msgs</(?:exec_)?depend>"
        )

    def test_lidar_localization_mid360_helper_package_is_installed_as_directory(self):
        cmake_text = (REPO_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")

        self.assertIn("scripts/lidar_localization_mid360", cmake_text)
        self.assertTrue(
            (REPO_ROOT / "scripts/lidar_localization_mid360/__init__.py").exists()
        )
        self.assertTrue(
            (
                REPO_ROOT / "scripts/lidar_localization_mid360/validation_model.py"
            ).exists()
        )

    def test_colcon_bootstrap_script_is_executable(self):
        path = REPO_ROOT / BOOTSTRAP_SCRIPT

        self.assertTrue(path.exists())
        self.assertTrue(
            os.access(path, os.X_OK), f"{BOOTSTRAP_SCRIPT} is not executable"
        )

    def test_colcon_bootstrap_builds_optimized_release(self):
        script = (REPO_ROOT / BOOTSTRAP_SCRIPT).read_text(encoding="utf-8")
        joined = script.replace("\\\n", " ")
        build_commands = re.findall(r"colcon build --[^\n]*", joined)

        self.assertEqual(len(build_commands), 2)
        for command in build_commands:
            self.assertIn("-DCMAKE_BUILD_TYPE=Release", command)

    def test_dependencies_repos_lists_required_ndt_dependency(self):
        repos_text = (REPO_ROOT / "dependencies.repos").read_text(encoding="utf-8")

        self.assertIn("ndt_omp_ros2:", repos_text)
        self.assertIn("https://github.com/rsasaki0109/ndt_omp_ros2.git", repos_text)


if __name__ == "__main__":
    sys.exit(unittest.main())
