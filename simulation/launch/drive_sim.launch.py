from launch.actions import OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch_util import SimpleLauncher, SomeSubstitutionsValueTypeDict


def generate_launch_description():
    sl = SimpleLauncher(mode="simulation", control="ros")

    sl.declare_arg(
        "controller_type",
        default_value="swerve_controller",
        description="Type of drive controller to spawn (matches config/<controller>.yaml)",
    )

    controller_type = sl.arg("controller_type")

    controllers = sl.params(package="drive_simulation", file=[controller_type, "_parameters.yaml"])

    mappings: SomeSubstitutionsValueTypeDict = {
            "mode": sl.mode_arg,
            "controller_type": controller_type,
            "controllers_file": controllers,
    }

    sl.robot_state_publisher(
        package="drive_simulation", 
        file="robot.urdf.xacro", 
        xacro_args=mappings, 
        strip_comments=True,
    )

    sl.gz_launch(package="drive_simulation", file="flat.sdf")

    sl.declare_gazebo_axes(z="0.5")

    gz_spawn_ceres = sl.spawn_gz_model(name="swervebot", spawn_args=sl.gazebo_axes_args())


    joint_state_broadcaster_spawner = sl.node(
        "controller_manager",
        "spawner",
        exec_name="jsp_spawner",
        arguments=["joint_state_broadcaster"],
        add=False,
    )

    def spawn_drive_controller(context):
        controller_names = {
            "swerve_controller": "swerve_controller",
            "diff_drive": "diff_drive_base_controller",
            "ackermann_drive": "ackermann_steering_controller",
        }
        selected_controller = controller_type.perform(context)
        try:
            controller_name = controller_names[selected_controller]
        except KeyError as error:
            raise RuntimeError(
                f"Unsupported controller_type '{selected_controller}'. "
                f"Expected one of: {', '.join(controller_names)}"
            ) from error

        return [
            sl.node(
                "controller_manager",
                "spawner",
                exec_name="drive_spawner",
                arguments=[controller_name, "--param-file", controllers],
                add=False,
            )
        ]

    sl.add_event(
        OnProcessExit(
            target_action=gz_spawn_ceres,
            on_exit=[joint_state_broadcaster_spawner],
        ),
    )

    sl.add_event(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[OpaqueFunction(function=spawn_drive_controller)],
        ),
    )

    with sl.gz_bridge() as bridge:
        bridge.add_clock()
        bridge.add_joint_states()
        bridge.add_tf()

    return sl.launch_description()
