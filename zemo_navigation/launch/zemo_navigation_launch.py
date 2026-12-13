import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart


def generate_launch_description():

    package_dir = get_package_share_directory("zemo_navigation")

    params_file = os.path.join(
        package_dir,
        "config",
        "nav2_params.yaml"
    )

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key="",
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    map_file = os.path.join(
        package_dir,
        "map",
        "map.yaml"
    )

    container = ComposableNodeContainer(
        name="zemo_navigation_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        parameters=[configured_params],
        output="screen",
        respawn=True,
        respawn_delay=1.0,
    )

    load_nodes = LoadComposableNodes(
        target_container="zemo_navigation_container",
        composable_node_descriptions=[
            ComposableNode(
                package="zemo_navigation",
                plugin="zemo_navigation::MoveActionServer",
                name="move",
                parameters=[configured_params],
            ),

            ComposableNode(
                package="zemo_nav2",
                plugin="zemo_nav2::CostmapManager",
                name="costmap_manager",
                parameters=[configured_params, {"params_file": params_file}],
            ),

            ComposableNode(
                package="nav2_behaviors",
                plugin="behavior_server::BehaviorServer",
                name="behavior_server",
                parameters=[configured_params],
            ),

            ComposableNode(
            package="zemo_nav2",
            plugin="zemo_nav2::CollisionDetector",
            name="collision_detector",
            parameters=[configured_params],
            ),

            ComposableNode(
                package="nav2_lifecycle_manager",
                plugin="nav2_lifecycle_manager::LifecycleManager",
                name="lifecycle_manager_navigation",
                parameters=[
                    {
                        "autostart": True,
                        "bond_timeout": 0.0,      # 0.0 isključuje bondove
                        "node_names": [
                            "costmap/costmap",     # mora prvi: configure/activate idu redom, deactivate obrnutim
                            "controller_server",
                            "planner_server",
                            "behavior_server",
                            "collision_detector",
                        ],
                    }
                ],
            ),
        ],
    )

    return LaunchDescription([
        container,
        RegisterEventHandler(
        OnProcessStart(target_action=container, on_start=[load_nodes])),
    ])