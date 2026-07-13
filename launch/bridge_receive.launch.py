from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('laser_tcp_tunnel')
    default_params_path = os.path.join(pkg, 'config', 'receive_params.yaml')

    params_file = LaunchConfiguration('params_file').perform(context) or default_params_path
    assert os.path.exists(params_file), f"Config não encontrado: {params_file}"
    overrides = {}

    tcp_ip = LaunchConfiguration('tcp_ip').perform(context)
    if tcp_ip:
        overrides['tcp_ip'] = tcp_ip

    tcp_port = LaunchConfiguration('tcp_port').perform(context)
    if tcp_port:
        overrides['tcp_port'] = int(tcp_port)

    parameters = [params_file]
    if overrides:
        parameters.append(overrides)

    return [
        Node(
            package='laser_tcp_tunnel',
            executable='tcp_receive',
            name='tcp_receive',
            parameters=parameters,
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value='',
            description=(
                'Caminho para um YAML de parâmetros alternativo. '
                'Vazio (padrão) = usa config/receive_params.yaml do pacote.'
            ),
        ),
        DeclareLaunchArgument(
            'tcp_ip', default_value='',
            description='Sobrescreve tcp_ip do YAML. Vazio (padrão) = usa o valor do YAML.',
        ),
        DeclareLaunchArgument(
            'tcp_port', default_value='',
            description='Sobrescreve tcp_port do YAML. Vazio (padrão) = usa o valor do YAML.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
