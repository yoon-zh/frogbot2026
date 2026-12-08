import importlib.util
import sys
import types
from datetime import datetime
from pathlib import Path

import yaml

from mapping_session_utils import validate_map_name


SURVEY_LAUNCH = Path("src/bringup/launch/system_survey.launch.py")
SURVEY_PARAMS = Path("src/survey/survey_mode/config/survey_mode.yaml")
SURVEY_NODE_PATH = Path("src/survey/survey_mode/survey_mode/survey_node.py")
PGO_FUSION_SLAM_PARAMS = Path("src/perception/pgo_gps_fusion/config/pgo_slam.yaml")
PGO_ORIG_SLAM_PARAMS = Path("src/perception/pgo/config/pgo_slam.yaml")


def _load_survey_node_module():
    module_name = "survey_node_under_test"
    if module_name in sys.modules:
        return sys.modules[module_name]

    stub_modules = {}
    for name in (
        "rclpy",
        "rclpy.node",
        "rclpy.action",
        "rclpy.qos",
        "geometry_msgs",
        "geometry_msgs.msg",
        "nav2_msgs",
        "nav2_msgs.action",
        "visualization_msgs",
        "visualization_msgs.msg",
        "nav_msgs",
        "nav_msgs.msg",
        "interface",
        "interface.srv",
        "action_msgs",
        "action_msgs.msg",
        "tf2_ros",
        "sklearn",
        "sklearn.cluster",
    ):
        if name not in sys.modules:
            mod = types.ModuleType(name)
            stub_modules[name] = mod
            sys.modules[name] = mod

    sys.modules["rclpy.node"].Node = object
    sys.modules["rclpy.action"].ActionClient = object
    sys.modules["rclpy.qos"].QoSProfile = object
    sys.modules["rclpy.qos"].DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL=1)
    sys.modules["rclpy.qos"].ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1)
    sys.modules["geometry_msgs.msg"].PoseStamped = object
    sys.modules["nav2_msgs.action"].NavigateToPose = object
    sys.modules["visualization_msgs.msg"].Marker = object
    sys.modules["nav_msgs.msg"].OccupancyGrid = object
    sys.modules["interface.srv"].GlobalRelocalize = object
    sys.modules["action_msgs.msg"].GoalStatus = types.SimpleNamespace(STATUS_SUCCEEDED=4)
    sys.modules["tf2_ros"].LookupException = Exception
    sys.modules["tf2_ros"].ConnectivityException = Exception
    sys.modules["tf2_ros"].ExtrapolationException = Exception
    sys.modules["sklearn.cluster"].DBSCAN = object

    try:
        spec = importlib.util.spec_from_file_location(module_name, SURVEY_NODE_PATH)
        module = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(module)
        return module
    finally:
        for name in stub_modules:
            sys.modules.pop(name, None)


def test_survey_launch_wires_2d_slam_and_non_tf_pgo():
    text = SURVEY_LAUNCH.read_text(encoding="utf-8")

    assert "pgo_slam.yaml" in text
    assert '"pgo_config": pgo_slam_config_path' in text
    assert '"config", "pointcloud_to_laserscan_mapping.yaml"' in text
    assert '("cloud_in", "/fastlio2/body_cloud")' in text
    assert '("scan", "/scan")' in text
    assert '"config", "slam_toolbox_mapping.yaml"' in text
    assert "slam_toolbox_node" in text
    assert "map_saver_server" in text
    assert "lifecycle_manager_mapping" in text
    assert "survey_node" in text


def test_pgo_slam_profiles_disable_tf_and_use_localization_cloud():
    for path in (PGO_FUSION_SLAM_PARAMS, PGO_ORIG_SLAM_PARAMS):
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        assert config["publish_tf"] is False
        assert config["gps"]["enable"] is False
        assert config["cloud_topic"] == "/fastlio2/body_cloud_localization"


def test_survey_mode_config_contains_map_saving_parameters():
    data = yaml.safe_load(SURVEY_PARAMS.read_text(encoding="utf-8"))
    params = data["/**"]["ros__parameters"]

    assert params["save_new_map"] is True
    assert params["save_map_on_match"] is False
    assert params["map_name_prefix"] == "survey"
    assert params["save_map_script"] == "~/frogbot2026/scripts/save_mapping_session.sh"
    assert params["pre_save_settle_delay"] > 0.0
    assert params["save_map_timeout"] > 0.0
    assert params["max_return_home_retries"] >= 1


def test_survey_node_map_saving_helpers(tmp_path):
    mod = _load_survey_node_module()

    runtime_root = mod.resolve_runtime_root_from_db(
        str(tmp_path / "custom-runtime" / "maps" / "indoor")
    )
    assert runtime_root == (tmp_path / "custom-runtime").resolve()

    fallback_root = mod.resolve_runtime_root_from_db(
        str(tmp_path / "other_maps"),
        env_runtime_root=str(tmp_path / "env-runtime"),
    )
    assert fallback_root == (tmp_path / "env-runtime").resolve()

    resolved_script = mod.resolve_save_script_path(
        "~/nonexistent_save_mapping_session.sh",
        module_file=str(SURVEY_NODE_PATH),
    )
    assert resolved_script == Path("scripts/save_mapping_session.sh").resolve()

    fixed_now = datetime(2026, 12, 8, 22, 30, 0)
    maps_dir = tmp_path / "maps" / "indoor"
    maps_dir.mkdir(parents=True)

    first_name = mod.build_unique_survey_map_name("___room/test!", maps_dir, now=fixed_now)
    assert validate_map_name(first_name) == first_name
    assert first_name.endswith("_20261208_223000")

    (maps_dir / first_name).mkdir()
    second_name = mod.build_unique_survey_map_name("___room/test!", maps_dir, now=fixed_now)
    assert second_name == f"{first_name}_1"
    assert validate_map_name(second_name) == second_name

    assert mod.should_save_survey_map(True, False, False) is True
    assert mod.should_save_survey_map(True, False, True) is False
    assert mod.should_save_survey_map(True, True, True) is True
    assert mod.should_save_survey_map(False, True, False) is False
