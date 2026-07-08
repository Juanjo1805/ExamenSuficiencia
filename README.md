# RespuestaJuanjo

Workspace ROS 2 Jazzy para el examen de suficiencia de Mobile Robotics Autonomous Driving. La solucion usa un carro Ackermann 4WD en Gazebo Harmonic con `ros2_control`, joystick, teclado, `twist_mux`, AEB, SLAM/localizacion, navegacion reactiva TTC Follow-the-Gap, planificacion global y seguimiento de trayectoria.

La carpeta `src/` fue regenerada desde la version funcional actual de `mrad_ws_2609_echo/src` y renombrada de `echo_*` a `juanjo_*`.

## Estructura

```text
RespuestaJuanjo/
├── README.md
├── .gitignore
├── src/
│   ├── juanjo_bringup
│   ├── juanjo_ackermann_controller
│   ├── juanjo_description
│   ├── juanjo_ekf
│   ├── juanjo_gazebo
│   ├── juanjo_path_planner
│   ├── juanjo_path_tracking
│   └── juanjo_ttc_follow_the_gap
```

## Preparacion

Ejecuta esto una vez antes de correr cualquier launch. Compila los paquetes de `src/` y deja disponible el entorno ROS 2 del workspace.

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
colcon build --symlink-install --base-paths src
source install/setup.bash
```

En cada terminal nueva debes cargar el entorno:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
```

Verificacion rapida:

```bash
ros2 pkg list | grep juanjo
colcon list --base-paths src
```

## 1. Simulador Ackermann

Este paso abre Gazebo con el mundo `RaceTrack.sdf`, spawnea el robot `juanjo_ackermann`, carga el modelo Xacro, activa `ros2_control`, prende el bridge Gazebo-ROS, el joystick, `twist_mux`, AEB y el procesamiento de LiDAR.

Terminal 1:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=true
```

Lo que debes ver:

- Gazebo Harmonic abierto con la pista.
- El carro Ackermann dentro del mundo.
- Los controladores `joint_state_broadcaster` y `ackermann_steering_controller` activos.
- Topicos de sensores como `/scan`, `/imu`, `/camera/image` y `/rear_camera/image`.

Modo sin interfaz grafica:

```bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=false
```

Verifica los controladores:

```bash
ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers {}
```

Debe aparecer `joint_state_broadcaster` en `active` y `ackermann_steering_controller` en `active`.

Cadena de control:

```text
joystick / teclado / autonomia -> twist_mux -> /cmd_vel_mux -> AEB -> /ackermann_steering_controller/reference
```

## 2. Manejo con joystick

El joystick ya viene incluido en `ackermann.launch.py`. Si el simulador del paso 1 esta corriendo, no lances otro nodo de joystick.

Uso:

1. Conecta el control antes de lanzar el simulador.
2. Manten presionado el boton configurado como `enable_button: 4` en `src/juanjo_bringup/config/joystick.yaml`. En muchos controles corresponde a `LB`.
3. Usa el eje izquierdo vertical para acelerar/frenar.
4. Usa el eje derecho horizontal para girar.

Lo que debes ver:

- El carro se mueve en Gazebo mientras mantienes presionado el boton de habilitacion.
- `/joy` cambia al mover el control.
- `/cmd_vel_joy`, `/cmd_vel_mux` y `/ackermann_steering_controller/reference` reciben comandos.

Verificaciones:

```bash
ls /dev/input/js*
ros2 topic echo /joy
ros2 topic echo /cmd_vel_joy
ros2 topic echo /cmd_vel_mux
ros2 topic echo /ackermann_steering_controller/reference
```

Si solo quieres lanzar la cadena de joystick sin abrir Gazebo, usa esto con el robot/controlador ya corriendo en otra terminal:

```bash
ros2 launch juanjo_bringup juanjo_joy.launch.py
```

## 3. Manejo con teclado

El teclado se corre en terminal aparte porque `teleop_twist_keyboard` necesita una terminal interactiva. Este flujo muestra el carro moviendose en Gazebo usando teclas.

Primero deja corriendo el simulador del paso 1.

Terminal 2, adaptador de `Twist` a `TwistStamped`:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_bringup twist_key_to_stamped
```

Terminal 3, teleoperacion:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Lo que debes ver:

- La terminal de `teleop_twist_keyboard` muestra las teclas de manejo.
- El nodo publica `Twist` en `/cmd_vel`.
- `twist_key_to_stamped` convierte a `/cmd_vel_key`.
- `twist_mux` envia el comando final por `/cmd_vel_mux`.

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

Si aparece `termios.error: (25, 'Inappropriate ioctl for device')`, usa el metodo manual de Terminal 2 y Terminal 3.

## 4. Navegacion reactiva TTC Follow-the-Gap

Este paso muestra navegacion reactiva con LiDAR. El nodo busca el mejor gap libre, calcula TTC y publica comandos autonomos hacia `twist_mux`.

Primero deja corriendo el simulador del paso 1.

Terminal 2:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_ttc_follow_the_gap gap_follow.launch.py
```

Lo que debes ver:

- `ttc_gap_finder` leyendo `/scan` y `/lidar/vctrl`.
- `/gap_angle` con el angulo del espacio libre elegido.
- `/min_ttc` con el tiempo minimo a colision.
- `/cmd_vel_ctrl` entrando a `twist_mux`.
- El carro avanzando si mantienes RB como hombre muerto.

Verificacion:

```bash
ros2 topic echo /gap_angle
ros2 topic echo /min_ttc
ros2 topic echo /cmd_vel_ctrl
ros2 topic echo /cmd_vel_mux
```

Nota: `ttc_control` usa RB del joystick como hombre muerto para movimiento reactivo. Si no mantienes presionado RB, el nodo publica cero aunque `ttc_gap_finder` calcule gaps.

## 5. SLAM para crear o revisar mapa

Este flujo muestra el mapa construido en vivo por SLAM Toolbox. RViz no carga un archivo de mapa en este paso: RViz solo muestra el topico `/map` que publica `online_async_launch.py`.

Primero deja corriendo el simulador del paso 1 y mueve el carro con joystick o teclado.

Terminal 2, SLAM Toolbox en modo mapping:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup online_async_launch.py
```

Terminal 3, RViz para ver el mapa vivo:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/maps.rviz
```

Lo que debes ver:

- En RViz, el frame fijo `map`.
- El mapa creciendo en el display `Map` desde el topico `/map`.
- El LiDAR y el modelo del robot alineados con el mapa.

Si quieres guardar un nuevo mapa, usa un nombre nuevo para no pisar el mapa final actual:

```bash
ros2 run nav2_map_server map_saver_cli -f src/juanjo_gazebo/maps/map_nuevo
```

El mapa final que se debe usar para localizacion en esta entrega es:

```text
src/juanjo_gazebo/maps/map3.yaml
src/juanjo_gazebo/maps/map3.pgm
src/juanjo_gazebo/maps/map3.posegraph
src/juanjo_gazebo/maps/map3.data
```

## 6. Localizacion con el ultimo mapa mapeado

Usa `map3`, que es el ultimo mapa mapeado guardado en el workspace. No uses `map_obs.yaml` para la corrida final porque corresponde a otro mapa.

Hay dos formas validas de localizar:

### Opcion A: SLAM Toolbox localization

Esta opcion usa el mapa serializado de SLAM Toolbox: `map3.posegraph` y `map3.data`. Sirve para revisar el mapa de SLAM directamente.

Primero deja corriendo el simulador del paso 1.

Terminal 2:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup slam_localization.launch.py map_file:=src/juanjo_gazebo/maps/map3
```

Terminal 3:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz
```

Lo que debes ver:

- RViz mostrando `/map` desde el mapa serializado `map3`.
- El robot localizado sobre el mapa final.
- TF disponible entre `map`, `odom` y `base_link`.

### Opcion B: AMCL con mapa occupancy

Esta opcion usa `map3.yaml` y `map3.pgm` con `nav2_map_server` y AMCL.

Primero deja corriendo el simulador del paso 1.

Terminal 2, EKF:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_ekf ekf.launch.py
```

Terminal 3, AMCL usando el mapa final `map3.yaml`:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup amcl_localization.launch.py map:=src/juanjo_gazebo/maps/map3.yaml
```

Terminal 4, RViz:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz
```

Lo que debes ver:

- RViz mostrando el mapa final `map3` publicado en `/map`.
- El robot sobre el mapa.
- La nube del LiDAR coincidiendo con las paredes de la pista.

## 7. Planificacion global

Este paso calcula una ruta global sobre el mapa. Correlo despues de tener activo el simulador, EKF, localizacion con `map3` y RViz.

Terminal nueva, planificador Dijkstra:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_planner dijkstra_node
```

Alternativa ARA*:

```bash
ros2 run juanjo_path_planner ara_path_planner
```

Waypoints:

```bash
ros2 run juanjo_path_planner editable_waypoint_manager
ros2 run juanjo_path_planner map_waypoint_mission
```

Archivo de waypoints fijos:

```text
src/juanjo_path_planner/config/fixed_waypoints.yaml
```

Lo que debes ver:

- Una ruta publicada en `/planned_path`.
- En `path_tracking.rviz`, el display de `Path` dibujando la ruta sobre el mapa.

## 8. Seguimiento de trayectoria

Este paso toma `/planned_path`, calcula Pure Pursuit adaptativo y publica comandos de navegacion en `/cmd_vel_nav`.

Correlo despues del paso 7:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_tracking pure_pursuit_node
```

Lo que debes ver:

- `/planned_path` llegando desde el planificador.
- `/cmd_vel_nav` con comandos de seguimiento.
- `twist_mux` tomando `/cmd_vel_nav` si joystick/teclado no tienen prioridad.
- El carro siguiendo la ruta en Gazebo.

## Topicos importantes

```text
/joy                                      joystick crudo
/cmd_vel_joy                              comando de joystick TwistStamped
/cmd_vel_key                              comando teclado TwistStamped
/cmd_vel_ctrl                             comando reactivo TTC
/cmd_vel_nav                              comando Adaptive Pure Pursuit
/cmd_vel_mux                              salida de twist_mux hacia AEB
/ackermann_steering_controller/reference  referencia final del controlador
/scan                                     LiDAR
/imu                                      IMU
/camera/image                             camara frontal
/rear_camera/image                        camara trasera
/map                                      mapa publicado por SLAM Toolbox o map_server
/planned_path                             ruta global
```

## Paquetes

- `juanjo_description`: modelo Ackermann, sensores, Xacro y configuracion de controladores.
- `juanjo_ackermann_controller`: plugin local de `ros2_control`; convierte `TwistStamped` en posicion de direccion delantera y velocidad de ruedas traseras.
- `juanjo_gazebo`: mundos, mapas, RViz y bridges Gazebo-ROS.
- `juanjo_bringup`: launches, joystick, teclado, mux, AEB y datos LiDAR.
- `juanjo_ekf`: fusion de estado.
- `juanjo_ttc_follow_the_gap`: navegacion reactiva TTC Follow-the-Gap.
- `juanjo_path_planner`: Dijkstra, ARA* y waypoints.
- `juanjo_path_tracking`: Adaptive Pure Pursuit.

## Relacion con el PDF

- Simulador Ackermann 4WD: `juanjo_description`, `juanjo_gazebo`, `juanjo_bringup`.
- Sensores IMU, LiDAR, camara frontal y camara trasera: definidos en Xacro y bridgeados desde Gazebo.
- ROS 2 Control: `juanjo_ackermann_controller/JuanjoAckermannController` cargado como `ackermann_steering_controller`, mas `joint_state_broadcaster`.
- Joystick, teclado y nodo autonomo: arbitrados por `twist_mux`.
- Follow-the-Gap con TTC: `juanjo_ttc_follow_the_gap`.
- SLAM mapping: `online_async_launch.py`.
- Localizacion con mapa final: `slam_localization.launch.py` con `map3` o `amcl_localization.launch.py` con `map3.yaml`.
- Planificadores: Dijkstra y ARA* en `juanjo_path_planner`.
- Waypoints: `fixed_waypoints.yaml`, `editable_waypoint_manager.py`, `map_waypoint_mission.py`.
- Seguimiento Adaptive Pure Pursuit: `pure_pursuit_node.py`.

## Nota sobre IA

La organizacion de la carpeta de respuesta, el renombrado a `juanjo_*`, la verificacion de launches y esta documentacion fueron preparados con asistencia de IA. El codigo funcional de base proviene de `mrad_ws_2609_echo/src`.
