from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('laser_tcp_tunnel')
    default_params_path = os.path.join(pkg, 'config', 'bridge_params.yaml')
    default_topics_path = os.path.join(pkg, 'config', 'bridge_topics.yaml')

    params_file = LaunchConfiguration('params_file').perform(context) or default_params_path
    topics_file = LaunchConfiguration('topics_file').perform(context) or default_topics_path
    assert os.path.exists(params_file), f"Config não encontrado: {params_file}"
    assert os.path.exists(topics_file), f"Config não encontrado: {topics_file}"
    overrides = {}

    tcp_port = LaunchConfiguration('tcp_port').perform(context)
    if tcp_port:
        overrides['tcp_port'] = int(tcp_port)

    discover_all = LaunchConfiguration('discover_all').perform(context)
    if discover_all:
        overrides['discover_all'] = discover_all.lower() in ('true', '1', 'yes')

    parameters = [params_file, topics_file]
    if overrides:
        parameters.append(overrides)

    return [
        Node(
            package='laser_tcp_tunnel',
            executable='tcp_bridge',
            name='tcp_bridge',
            parameters=parameters,
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value='',
            description=(
                'Caminho para um YAML de parâmetros alternativo. '
                'Vazio (padrão) = usa config/bridge_params.yaml do pacote.'
            ),
        ),
        DeclareLaunchArgument(
            'topics_file', default_value='',
            description=(
                'Caminho para um YAML de tópicos alternativo. '
                'Vazio (padrão) = usa config/bridge_topics.yaml do pacote.'
            ),
        ),
        DeclareLaunchArgument(
            'tcp_port', default_value='',
            description='Sobrescreve tcp_port do YAML. Vazio (padrão) = usa o valor do YAML.',
        ),
        DeclareLaunchArgument(
            'discover_all', default_value='',
            description='Sobrescreve discover_all do YAML. Vazio (padrão) = usa o valor do YAML.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
