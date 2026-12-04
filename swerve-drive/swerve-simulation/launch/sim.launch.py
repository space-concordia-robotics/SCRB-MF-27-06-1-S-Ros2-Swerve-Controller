from launch.event_handlers import OnProcessExit

from launch_util import SimpleLauncher, SomeSubstitutionsValueTypeDict


def generate_launch_description():
    sl = SimpleLauncher(mode="simulation", control="ros")

    mappings: SomeSubstitutionsValueTypeDict = {
        "mode": sl.mode_arg,
        "control": sl.control_arg,
    }

    sl.robot_state_publisher(package="swerve_simulation", file="robot.urdf.xacro", xacro_args=mappings, strip_comments=True)

    sl.gz_launch(package="swerve_simulation", file="flat.world")

    sl.declare_gazebo_axes(z="0.5")

    gz_spawn_ceres = sl.spawn_gz_model(name="swervebot", spawn_args=sl.gazebo_axes_args())

    controllers = sl.params(package="swerve_simulation", file="diff_drive_parameters.yaml")

    # steering & wheel spawners are temporary
    diff_drive_spawner = sl.node(
        "controller_manager",
        "spawner",
        exec_name="diff_drive_spawner",
        arguments=["diff_drive_base_controller", "--param-file", controllers],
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
            target_action=gz_spawn_ceres,
            on_exit=[joint_state_broadcaster_spawner],
        ),
    )

    sl.add_event(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_spawner],
        ),
    )

    with sl.gz_bridge() as bridge:
        bridge.add_clock()
        bridge.add_joint_states()
        bridge.add_tf()

    return sl.launch_description()
