from launch.event_handlers import OnProcessExit

from launch_util import SimpleLauncher, SomeSubstitutionsValueTypeDict


def generate_launch_description():
    sl = SimpleLauncher(mode="simulation", control="ros")

    controller = sl.declare_arg(
        "controller",
        default_value="swerve_controller",
        description="Name of the drive controller to spawn (matches config/<controller>.yaml)",
    )
    robot_urdf = sl.declare_arg(
        "urdf",
        default_value="swervebot.urdf",
        description="URDF file in drive_simulation/urdf/ to spawn",
    )
    world_file = sl.declare_arg(
        "world",
        default_value="flat.world",
        description="Gazebo world file in drive_simulation/worlds/",
    )

    controllers = sl.params(package="drive_simulation", file=[controller, ".yaml"])

    mappings: SomeSubstitutionsValueTypeDict = {
        "mode": sl.mode_arg,
        "control": sl.control_arg,
        "controllers_file": controllers,
    }

    sl.robot_state_publisher(package="drive_simulation", file=robot_urdf, xacro_args=mappings, strip_comments=True)

    sl.gz_launch(package="drive_simulation", file=world_file)

    sl.declare_gazebo_axes(z="0.5")

    gz_spawn_robot = sl.spawn_gz_model(name="robot", spawn_args=sl.gazebo_axes_args())

    controller_spawner = sl.node(
        "controller_manager",
        "spawner",
        exec_name="controller_spawner",
        arguments=[controller, "--param-file", controllers],
        add=False,
    )

    joint_state_broadcaster_spawner = sl.node(
        "controller_manager",
        "spawner",
        exec_name="jsp_spawner",
        arguments=["joint_state_broadcaster"],
        add=False,
    )

    sl.add_event(
        OnProcessExit(
            target_action=gz_spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        ),
    )

    sl.add_event(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[controller_spawner],
        ),
    )

    with sl.gz_bridge() as bridge:
        bridge.add_clock()
        bridge.add_joint_states()
        bridge.add_tf()

    return sl.launch_description()
