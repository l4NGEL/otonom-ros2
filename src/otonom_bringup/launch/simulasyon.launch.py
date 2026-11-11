"""Simülasyon yığını.

Araç ve hedef simülasyonu, takipçi ve navigasyon tek bir bileşen
konteynerinde süreç içi iletişimle çalışır. Görev yöneticisi ayrı süreçte bir
lifecycle düğümüdür: launch onu önce configure, inactive olunca da activate
eder. kopru:=true ile iha-takip UDP köprüsü de açılır.

    ros2 launch otonom_bringup simulasyon.launch.py
    ros2 service call /gorev/komut otonom_arayuz/srv/GorevKomutu "{komut: 1}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LifecycleNode, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    parametreler = LaunchConfiguration('parametreler')
    surec_ici = [{'use_intra_process_comms': True}]

    def bilesen(eklenti, ad):
        return ComposableNode(
            package='otonom_dugumler',
            plugin=eklenti,
            name=ad,
            parameters=[parametreler],
            extra_arguments=surec_ici,
        )

    konteyner = ComposableNodeContainer(
        name='otonom_konteyner',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            bilesen('otonom::AracSim', 'arac_sim'),
            bilesen('otonom::HedefSim', 'hedef_sim'),
            bilesen('otonom::Takip', 'takip'),
            bilesen('otonom::Navigasyon', 'navigasyon'),
        ],
        output='screen',
    )

    gorev = LifecycleNode(
        package='otonom_dugumler',
        executable='gorev_yonetici',
        name='gorev_yonetici',
        namespace='',
        parameters=[parametreler],
        output='screen',
    )

    yapilandir = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(gorev),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    etkinlestir = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=gorev,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(gorev),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    kopru = Node(
        package='otonom_dugumler',
        executable='hedef_kopru',
        name='hedef_kopru',
        parameters=[parametreler],
        output='screen',
        condition=IfCondition(LaunchConfiguration('kopru')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'parametreler',
            default_value=PathJoinSubstitution(
                [FindPackageShare('otonom_bringup'), 'config', 'simulasyon.yaml']
            ),
            description='Parametre dosyasi',
        ),
        DeclareLaunchArgument('kopru', default_value='false',
                              description='iha-takip UDP koprusunu de baslat'),
        konteyner,
        gorev,
        etkinlestir,
        yapilandir,
        kopru,
    ])
