# RespuestaJuanjo

Workspace ROS 2 Jazzy para el examen de suficiencia de Mobile Robotics Autonomous Driving. La solucion usa el carro Ackermann 4WD pedido en el PDF, Gazebo Harmonic, `ros2_control`, joystick, teclado, `twist_mux`, AEB, SLAM/localizacion, navegacion reactiva TTC Follow-the-Gap, planificacion global y seguimiento de trayectoria.

La carpeta `src/` fue regenerada desde la version funcional actual de `mrad_ws_2609_echo/src` y renombrada de `echo_*` a `juanjo_*`. El respaldo anterior quedo en `src_backup_antes_sync/`.

## Estructura

```text
RespuestaJuanjo/
├── README.md
├── .gitignore
├── src/
│   ├── juanjo_bringup
│   ├── juanjo_ackermann_controller
│   ├── juanjo_control
│   ├── juanjo_description
│   ├── juanjo_ekf
│   ├── juanjo_esc
│   ├── juanjo_gazebo
│   ├── juanjo_line_extractor
│   ├── juanjo_path_planner
│   ├── juanjo_path_tracking
│   ├── juanjo_ttc_follow_the_gap
│   ├── juanjo_wall_following
│   └── vicon_v2
└── src_backup_antes_sync/
```

## Compilacion

Ejecuta esto una vez antes de correr cualquier launch:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
colcon build --symlink-install --base-paths src
source install/setup.bash
```

Que hace cada comando:

- `cd .../RespuestaJuanjo`: entra al workspace de la respuesta.
- `colcon build --symlink-install --base-paths src`: compila solo los paquetes de `src/`; se usa `--base-paths src` para que el respaldo no sea tratado como otro workspace.
- `source install/setup.bash`: carga los paquetes `juanjo_*` en la terminal actual.

En cada terminal nueva:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
```

Verificacion rapida:

```bash
ros2 pkg list | grep juanjo
colcon list --base-paths src
```

## Simulador Ackermann

Terminal 1:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=True
```

Que hace:

- Lanza Gazebo Harmonic con `RaceTrack.sdf`.
- Carga `juanjo_description/ackerman_urdf/ackerman_urdf.xacro`.
- Spawnea el robot como `juanjo_ackermann`.
- Activa `ackermann_steering_controller` y `joint_state_broadcaster`.
- El controlador `ackermann_steering_controller` usa el plugin local `juanjo_ackermann_controller/JuanjoAckermannController`, incluido en este workspace. Esto evita depender de un paquete Ackermann externo que puede no estar instalado en ROS 2 Jazzy.
- Lanza bridge Gazebo-ROS, joystick, `teleop_twist_joy`, `twist_mux`, `lidar_data` y `aeb_node`.

Cadena de control:

```text
joystick / teclado / autonomia -> twist_mux -> /cmd_vel_mux -> AEB -> /ackermann_steering_controller/reference
```

Verificar controladores cargados sin `ros2 control`:

```bash
ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers {}
```

Debe aparecer `joint_state_broadcaster` en `active` y `ackermann_steering_controller` en `active`. Si lanzaste Gazebo antes de compilar esta version, cierra esa simulacion y lanzala de nuevo para que `controller_manager` vea el plugin local.

Modo sin interfaz grafica:

```bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=False
```

## Joystick

El joystick queda incluido en `ackermann.launch.py`, por eso normalmente no necesitas lanzar otro nodo si ya arrancaste el simulador completo.

Comando recomendado, simulador completo con joystick incluido:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=True
```


Comando alternativo, solo cadena de joystick sin abrir Gazebo:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup juanjo_joy.launch.py
```

El launch alternativo arranca `joy_node`, `teleop_twist_joy`, `twist_mux`, `lidar_data` y `aeb_node`. Usalo solo si el robot/controlador ya esta corriendo en otra terminal; si no hay simulador y `ackermann_steering_controller` activo, el mando publicara comandos pero el carro no se movera.

Uso:

1. Conecta el control antes de lanzar el simulador.
2. Mantén presionado el boton configurado como `enable_button: 4` en `src/juanjo_bringup/config/joystick.yaml`. En muchos controles corresponde a `LB`.
3. Usa el eje izquierdo vertical para acelerar/frenar.
4. Usa el eje derecho horizontal para girar.

Verificaciones:

```bash
ls /dev/input/js*
ros2 topic echo /joy
ros2 topic echo /cmd_vel_joy
ros2 topic echo /cmd_vel_mux
ros2 topic echo /ackermann_steering_controller/reference
```

Interpretacion:

- Si `/joy` no aparece, Linux no detecta el control.
- Si `/joy` cambia pero `/cmd_vel_joy` no, falta presionar `enable_button: 4` o revisar ejes/botones.
- Si `/cmd_vel_joy` cambia pero `/cmd_vel_mux` no, revisa `twist_mux.yaml`.
- Si `/cmd_vel_mux` cambia pero el carro no se mueve, revisa AEB, `/ackermann_steering_controller/reference` y que `ackermann_steering_controller` este `active`.

## Teclado

El teclado se ejecuta en terminal aparte porque `teleop_twist_keyboard` necesita entrada interactiva.

Terminal 2, adaptador de `Twist` a `TwistStamped`:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_bringup twist_key_to_stamped
```

Que hace:

- Escucha `/cmd_vel` con tipo `geometry_msgs/Twist`.
- Publica `/cmd_vel_key` con tipo `geometry_msgs/TwistStamped`.
- Es obligatorio porque `twist_mux` esta configurado con `use_stamped: true`.

Terminal 3, teleoperacion:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Que hace:

- Abre el nodo interactivo de teclado.
- Publica comandos tipo `Twist` en `/cmd_vel`.
- El adaptador convierte ese comando para `twist_mux`.

Verificaciones:

```bash
ros2 topic echo /cmd_vel_key
ros2 topic echo /cmd_vel_mux
ros2 topic echo /ackermann_steering_controller/reference
```

Tambien existe un launch auxiliar:

```bash
ros2 launch juanjo_bringup keyboard.launch.py
```

Ese launch abre `/dev/tty` para que `teleop_twist_keyboard` pueda leer teclas. Si ves el error `termios.error: (25, 'Inappropriate ioctl for device')`, ejecuta el metodo manual de Terminal 2 y Terminal 3 mostrado arriba; ese metodo es el mas confiable porque `teleop_twist_keyboard` necesita una terminal interactiva real.

## Navegacion Reactiva TTC Follow-The-Gap

Terminal 1, simulador:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=True
```

Terminal 2, controlador reactivo:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_ttc_follow_the_gap gap_follow.launch.py
```

Que hace:

- `ttc_gap_finder` lee `/scan` y `/lidar/vctrl`.
- Calcula gaps seguros usando TTC.
- Publica `/gap_angle` y `/min_ttc`.
- `ttc_control` publica `/cmd_vel_ctrl`.
- `twist_mux` toma `/cmd_vel_ctrl` y lo manda hacia AEB/controlador.

Verificacion:

```bash
ros2 topic echo /gap_angle
ros2 topic echo /min_ttc
ros2 topic echo /cmd_vel_ctrl
ros2 topic echo /cmd_vel_mux
```

Nota: `ttc_control` usa RB del joystick como hombre muerto para movimiento reactivo.
Si no mantienes presionado RB, el nodo publica cero aunque `ttc_gap_finder` este calculando gaps correctamente.

## SLAM

Terminal 1, simulador:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=True
```

Terminal 2, SLAM Toolbox:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup online_async_launch.py
```

Terminal 3, RViz:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/maps.rviz
```

Guardar mapa:

```bash
ros2 run nav2_map_server map_saver_cli -f src/juanjo_gazebo/maps/map_juanjo
```

## Localizacion AMCL

Terminal 1, simulador:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=True
```

Terminal 2, EKF:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_ekf ekf.launch.py
```

Terminal 3, AMCL:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup amcl_localization.launch.py map:=src/juanjo_gazebo/maps/map2.yaml
```

Terminal 4, RViz:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/bitstar.rviz
```

## Planificacion Global

Con simulador, EKF, AMCL y RViz activos, ejecuta un planificador:

```bash
ros2 run juanjo_path_planner dijkstra_node
ros2 run juanjo_path_planner dijkstra_path_planner
ros2 run juanjo_path_planner ara_path_planner
ros2 run juanjo_path_planner bitstar_planner_node
```

Waypoints:

```bash
ros2 run juanjo_path_planner editable_waypoint_manager
ros2 run juanjo_path_planner map_waypoint_mission
```

Archivo fijo:

```text
src/juanjo_path_planner/config/fixed_waypoints.yaml
```

## Seguimiento De Trayectoria

Pure Pursuit adaptativo:

```bash
ros2 run juanjo_path_tracking pure_pursuit_node
```

Que hace:

- Lee `/planned_path`.
- Transforma la ruta a `base_link`.
- Calcula lookahead adaptativo.
- Publica `/cmd_vel_nav`.
- `twist_mux` toma `/cmd_vel_nav` con menor prioridad que joystick/teclado.

Otros trackers:

```bash
ros2 run juanjo_path_tracking dwb_path_tracker
ros2 run juanjo_path_tracking stanley_node
```

## Paquetes

- `juanjo_description`: modelo Ackermann, sensores, Xacro y configuracion de controladores.
- `juanjo_ackermann_controller`: plugin local de `ros2_control`; convierte `TwistStamped` en posicion de direccion delantera y velocidad de ruedas traseras.
- `juanjo_gazebo`: mundos, mapas, RViz y bridges Gazebo-ROS.
- `juanjo_bringup`: launches, joystick, teclado, mux, AEB y datos LiDAR.
- `juanjo_ekf`: fusion de estado.
- `juanjo_ttc_follow_the_gap`: navegacion reactiva TTC Follow-the-Gap.
- `juanjo_wall_following`: seguimiento de pared alternativo.
- `juanjo_line_extractor`: extraccion de lineas desde LiDAR.
- `juanjo_path_planner`: Dijkstra, ARA*, BIT* y waypoints.
- `juanjo_path_tracking`: Pure Pursuit, DWB y Stanley.
- `juanjo_control`: paquete CMake para extensiones de control.
- `juanjo_esc`: datos y scripts de identificacion ESC.
- `vicon_v2`: publicadores Vicon en C++.

## Topicos Importantes

```text
/joy                                      joystick crudo
/cmd_vel_joy                              comando de joystick TwistStamped
/cmd_vel_key                              comando teclado TwistStamped
/cmd_vel_ctrl                             comando reactivo TTC o wall following
/cmd_vel_nav                              comando Pure Pursuit/Stanley
/cmd_vel_mux                              salida de twist_mux hacia AEB
/ackermann_steering_controller/reference  referencia final del controlador
/scan                                     LiDAR
/imu                                      IMU
/map                                      mapa
/planned_path                             ruta global
```

## Relacion Con El PDF

- Simulador Ackermann 4WD: `juanjo_description`, `juanjo_gazebo`, `juanjo_bringup`.
- Sensores IMU, LiDAR y camaras: definidos en Xacro y bridgeados desde Gazebo.
- ROS 2 Control: `juanjo_ackermann_controller/JuanjoAckermannController` cargado como `ackermann_steering_controller`, mas `joint_state_broadcaster`.
- Joystick, teclado y nodo autonomo: arbitrados por `twist_mux`.
- Follow-the-Gap con TTC: `juanjo_ttc_follow_the_gap`.
- SLAM: `online_async_launch.py`.
- AMCL: `amcl_localization.launch.py`.
- Planificadores: Dijkstra, ARA* y BIT* en `juanjo_path_planner`.
- Waypoints: `fixed_waypoints.yaml`, `editable_waypoint_manager.py`, `map_waypoint_mission.py`.
- Seguimiento Adaptive Pure Pursuit: `pure_pursuit_node.py`.

## Nota Sobre IA

La organizacion de la carpeta de respuesta, el renombrado a `juanjo_*`, la verificacion de launches y esta documentacion fueron preparados con asistencia de IA. El codigo funcional de base proviene de `mrad_ws_2609_echo/src`.
