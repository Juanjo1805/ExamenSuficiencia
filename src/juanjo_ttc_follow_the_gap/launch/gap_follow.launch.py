from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # -------- ARGUMENTOS --------
    args = [
        DeclareLaunchArgument('ttc_min',          default_value='0.7',   description='TTC mínimo (s)'),
        DeclareLaunchArgument('v_max',             default_value='1.0',   description='Velocidad máxima (m/s)'),
        DeclareLaunchArgument('v_min',             default_value='0.20',  description='Velocidad mínima garantizada (m/s)'),
        DeclareLaunchArgument('kp_steering',       default_value='1.15',  description='Ganancia proporcional de steering'),
        DeclareLaunchArgument('max_steering',      default_value='2.5',   description='Saturación de steering (rad/s)'),
        DeclareLaunchArgument('steering_slowdown', default_value='2.6',   description='Reducción de vel. en curva'),
        DeclareLaunchArgument('fov_deg',           default_value='105.0', description='Campo de visión LiDAR por lado (grados)'),
        DeclareLaunchArgument('bubble_base',       default_value='0.28',  description='Radio base de burbuja (m)'),
        DeclareLaunchArgument('bubble_vel_k',      default_value='0.32',  description='Ganancia de burbuja por velocidad'),
        DeclareLaunchArgument('min_clearance',     default_value='0.34',  description='Distancia mínima a paredes (m)'),
        DeclareLaunchArgument('smooth_alpha',      default_value='0.22',  description='Suavizado de ángulo (0=raw, 1=fijo)'),
        DeclareLaunchArgument('min_gap_width_deg', default_value='10.0',  description='Ancho mínimo de gap (grados)'),
        DeclareLaunchArgument('fallback_angle',    default_value='1.1',   description='Giro de búsqueda si no hay gap'),
        DeclareLaunchArgument('target_margin_deg', default_value='14.0',  description='Margen contra bordes del gap'),
        DeclareLaunchArgument('corner_front_dist', default_value='0.95',  description='Distancia frontal para modo esquina'),
        DeclareLaunchArgument('corner_side_dist',  default_value='0.66',  description='Distancia lateral para modo esquina'),
        DeclareLaunchArgument('corner_hold_scans', default_value='16',    description='Lecturas sosteniendo giro de esquina'),
        DeclareLaunchArgument('max_angle_step',    default_value='0.18',  description='Cambio máximo de /gap_angle por scan (rad)'),
        DeclareLaunchArgument('curve_side_weight', default_value='0.22',  description='Peso para favorecer el lado abierto en curva'),
        DeclareLaunchArgument('ttc_slowdown_gain', default_value='2.3',   description='Zona de desaceleración por TTC'),
        DeclareLaunchArgument('vehicle_width',     default_value='0.32',  description='Ancho aproximado del robot (m)'),
        DeclareLaunchArgument('safety_margin',     default_value='0.13',  description='Margen lateral extra (m)'),
        DeclareLaunchArgument('scan_smooth_window', default_value='5',    description='Ventana mediana impar para LiDAR'),
        DeclareLaunchArgument('disparity_threshold', default_value='0.28', description='Salto de rango para borde (m)'),
        DeclareLaunchArgument('max_target_angle',  default_value='1.25',  description='Angulo maximo de /gap_angle (rad)'),
        DeclareLaunchArgument('front_bias_weight', default_value='0.20',  description='Peso para preferir avance frontal'),
        DeclareLaunchArgument('hysteresis_weight', default_value='0.12',  description='Peso contra cambios bruscos'),
        DeclareLaunchArgument('max_steering_step', default_value='0.16',  description='Cambio maximo de steering por ciclo'),
        DeclareLaunchArgument('velocity_alpha',    default_value='0.40',  description='Suavizado de velocidad'),
    ]

    cfg = {k: LaunchConfiguration(k) for k in [
        'ttc_min', 'v_max', 'v_min', 'kp_steering', 'max_steering',
        'steering_slowdown', 'fov_deg', 'bubble_base', 'bubble_vel_k',
        'min_clearance', 'smooth_alpha', 'min_gap_width_deg',
        'fallback_angle', 'target_margin_deg', 'corner_front_dist',
        'corner_side_dist', 'corner_hold_scans', 'max_angle_step',
        'curve_side_weight', 'ttc_slowdown_gain', 'vehicle_width',
        'safety_margin', 'scan_smooth_window', 'disparity_threshold',
        'max_target_angle', 'front_bias_weight', 'hysteresis_weight',
        'max_steering_step', 'velocity_alpha',
    ]}

    # -------- NODOS --------
    gap_finder_node = Node(
        package    = 'juanjo_ttc_follow_the_gap',
        executable = 'ttc_gap_finder',
        name       = 'ttc_gap_finder',
        output     = 'screen',
        parameters = [{
            'ttc_min':       cfg['ttc_min'],
            'fov_deg':       cfg['fov_deg'],
            'bubble_base':   cfg['bubble_base'],
            'bubble_vel_k':  cfg['bubble_vel_k'],
            'min_clearance': cfg['min_clearance'],
            'smooth_alpha':  cfg['smooth_alpha'],
            'min_gap_width_deg': cfg['min_gap_width_deg'],
            'fallback_angle': cfg['fallback_angle'],
            'target_margin_deg': cfg['target_margin_deg'],
            'corner_front_dist': cfg['corner_front_dist'],
            'corner_side_dist': cfg['corner_side_dist'],
            'corner_hold_scans': cfg['corner_hold_scans'],
            'max_angle_step': cfg['max_angle_step'],
            'curve_side_weight': cfg['curve_side_weight'],
            'vehicle_width': cfg['vehicle_width'],
            'safety_margin': cfg['safety_margin'],
            'scan_smooth_window': cfg['scan_smooth_window'],
            'disparity_threshold': cfg['disparity_threshold'],
            'max_target_angle': cfg['max_target_angle'],
            'front_bias_weight': cfg['front_bias_weight'],
            'hysteresis_weight': cfg['hysteresis_weight'],
        }]
    )

    control_node = Node(
        package    = 'juanjo_ttc_follow_the_gap',
        executable = 'ttc_control',
        name       = 'ttc_control',
        output     = 'screen',
        parameters = [{
            'ttc_min':          cfg['ttc_min'],
            'v_max':            cfg['v_max'],
            'v_min':            cfg['v_min'],
            'kp_steering':      cfg['kp_steering'],
            'max_steering':     cfg['max_steering'],
            'steering_slowdown':cfg['steering_slowdown'],
            'ttc_slowdown_gain':cfg['ttc_slowdown_gain'],
            'max_steering_step':cfg['max_steering_step'],
            'velocity_alpha':   cfg['velocity_alpha'],
        }]
    )

    return LaunchDescription(args + [gap_finder_node, control_node])
