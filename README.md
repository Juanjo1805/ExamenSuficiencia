# RespuestaJuanjo

Workspace ROS 2 Jazzy para el examen de suficiencia de Mobile Robotics
Autonomous Driving. La solucion usa un carro Ackermann 4WD en Gazebo Harmonic
con `ros2_control`, joystick, teclado, `twist_mux`, AEB, SLAM/localizacion,
navegacion reactiva TTC Follow-the-Gap, planificacion global y seguimiento de
trayectoria con Pure Pursuit.

## 0. Preparacion

Ejecuta esto una vez despues de clonar o modificar codigo:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
colcon build --symlink-install --base-paths src
source install/setup.bash
```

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

Deberias ver paquetes como `juanjo_bringup`, `juanjo_description`,
`juanjo_path_planner`, `juanjo_path_tracking`, `juanjo_gazebo` y
`juanjo_ttc_follow_the_gap`.

## 1. Simulador Ackermann

Contiene principalmente:

- Mundo Gazebo `RaceTrack.sdf`.
- Robot `juanjo_ackermann` generado desde Xacro.
- Sensores LiDAR, IMU, camara frontal y camara trasera.
- Bridge Gazebo-ROS.
- `ros2_control` con `joint_state_broadcaster` y
  `ackermann_steering_controller`.
- `twist_mux`, AEB, joystick y nodos auxiliares.

Terminal 1:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=true
```

Deberias ver:

- Gazebo abierto con la pista.
- El carro Ackermann dentro del mundo.
- En la terminal, carga del robot, bridge y spawners de controladores.
- Despues de unos segundos, los controladores quedan activos.

Modo sin interfaz de Gazebo:

```bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=false
```

Verificar controladores:

```bash
ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers "{}"
```

Deberias ver `joint_state_broadcaster` y `ackermann_steering_controller` en
estado `active`.

Topicos importantes:

```text
/scan                                      LiDAR 2D
/imu                                       IMU
/camera/image                              camara frontal
/rear_camera/image                         camara trasera
/odom                                      odometria del controlador
/tf                                        transformaciones dinamicas
/joint_states                              estados de articulaciones
/cmd_vel_mux                               salida del multiplexor
/ackermann_steering_controller/reference   comando final al controlador
```

Cadena de control:

```text
joystick / teclado / autonomia
  -> twist_mux
  -> /cmd_vel_mux
  -> AEB
  -> /ackermann_steering_controller/reference
  -> ackermann_steering_controller
```

## 2. RViz Basico

Usa RViz para revisar TF, robot, LiDAR, mapa y paths. Primero deja corriendo el
simulador del paso 1.

Terminal 2:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz
```

Deberias ver:

- El robot en el display `RobotModel`.
- El LiDAR en el display de `LaserScan`.
- El arbol TF con `odom` y `base_link`.
- Cuando haya mapa, `/map`.
- Cuando haya planner, `/planned_path` y `/mission_full_path`.

Si RViz no muestra nada:

1. En `Fixed Frame`, usa `map` cuando estes con SLAM/localizacion.
2. Usa `odom` si solo estas probando el simulador sin mapa.
3. Revisa que existan TF:

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

## 3. Manejo con Joystick

El joystick ya se lanza dentro de `ackermann.launch.py`. Si el simulador esta
corriendo, no lances otro joystick.

Pasos:

1. Conecta el control antes de lanzar el simulador.
2. Mantiene presionado el boton de habilitacion configurado en
   `src/juanjo_bringup/config/joystick.yaml`.
3. Usa el eje de avance para acelerar/frenar.
4. Usa el eje de giro para direccion.

Deberias ver:

- El carro moviendose en Gazebo.
- `/joy` cambiando al mover el control.
- `/cmd_vel_joy` publicando `TwistStamped`.
- `/cmd_vel_mux` pasando el comando hacia AEB.

Verificaciones:

```bash
ls /dev/input/js*
ros2 topic echo /joy
ros2 topic echo /cmd_vel_joy
ros2 topic echo /cmd_vel_mux
ros2 topic echo /ackermann_steering_controller/reference
```

Si solo quieres lanzar la cadena de joystick con el robot ya corriendo:

```bash
ros2 launch juanjo_bringup juanjo_joy.launch.py
```

## 4. Manejo con Teclado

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

Deberias ver:

- `teleop_twist_keyboard` mostrando instrucciones en terminal.
- `/cmd_vel` publicado por teclado.
- `/cmd_vel_key` publicado por `twist_key_to_stamped`.
- `/cmd_vel_mux` enviando el comando final.

Verificaciones:

```bash
ros2 topic echo /cmd_vel
ros2 topic echo /cmd_vel_key
ros2 topic echo /cmd_vel_mux
```

Tambien existe un launch auxiliar:

```bash
ros2 launch juanjo_bringup keyboard.launch.py
```

Si sale `termios.error`, usa el metodo manual con dos terminales.

## 5. Navegacion Reactiva TTC Follow-the-Gap

Contiene principalmente:

- `ttc_gap_finder`: lee LiDAR, calcula burbuja de seguridad, gaps y TTC.
- `ttc_control`: convierte el gap elegido en velocidad y giro.
- Publicacion de comando autonomo en `/cmd_vel_ctrl`.

Primero deja corriendo el simulador del paso 1.

Terminal 2:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_ttc_follow_the_gap gap_follow.launch.py
```

Deberias ver:

- Mensajes de `ttc_gap_finder` y `ttc_control`.
- `/gap_angle` con el angulo elegido.
- `/min_ttc` con el tiempo minimo a colision.
- `/cmd_vel_ctrl` entrando a `twist_mux`.
- El carro moviendose si el control reactivo esta habilitado.

Topicos importantes:

```text
/scan           entrada LiDAR
/gap_angle      angulo del gap elegido
/min_ttc        TTC minimo calculado
/cmd_vel_ctrl   comando autonomo reactivo
/cmd_vel_mux    salida luego de prioridades
```

Verificaciones:

```bash
ros2 topic echo /gap_angle
ros2 topic echo /min_ttc
ros2 topic echo /cmd_vel_ctrl
ros2 topic echo /cmd_vel_mux
```

En RViz:

- Abre `rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz`.
- Activa o agrega `LaserScan` con topic `/scan`.
- Revisa que el scan coincida con las paredes del mundo.

Nota: `twist_mux` da prioridad mayor a joystick/teclado. Si estas moviendo el
joystick o teclado, puede bloquear temporalmente `/cmd_vel_ctrl`.

## 6. SLAM para Crear o Revisar Mapa

Contiene principalmente:

- `slam_toolbox` en modo online async.
- Publicacion de mapa vivo en `/map`.
- TF `map -> odom` generado por SLAM.

Primero deja corriendo el simulador del paso 1. Mueve el carro con joystick o
teclado para explorar.

Terminal 2:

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

Deberias ver:

- En RViz, `Fixed Frame: map`.
- El display `Map` mostrando `/map`.
- El mapa creciendo mientras mueves el carro.
- El LiDAR alineado con las paredes.

Topicos importantes:

```text
/map       OccupancyGrid generado por SLAM
/scan      LiDAR usado por SLAM
/tf        transformaciones map, odom, base_link
/odom      odometria usada como base
```

Guardar un mapa nuevo sin pisar el mapa final:

```bash
ros2 run nav2_map_server map_saver_cli -f src/juanjo_gazebo/maps/map_nuevo
```

Mapa final incluido en esta entrega:

```text
src/juanjo_gazebo/maps/map3.yaml
src/juanjo_gazebo/maps/map3.pgm
src/juanjo_gazebo/maps/map3.posegraph
src/juanjo_gazebo/maps/map3.data
```

## 7. Localizacion con Mapa Guardado

Hay dos opciones. Para correr path planning y tracking se recomienda tener una
localizacion estable con frame `map`.

### Opcion A: SLAM Toolbox Localization

Usa el mapa serializado de SLAM Toolbox: `map3.posegraph` y `map3.data`.

Primero deja corriendo el simulador del paso 1.

Terminal 2:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup slam_localization.launch.py map_file:=src/juanjo_gazebo/maps/map3
```

Terminal 3, RViz:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz
```

Deberias ver:

- `/map` publicado desde el mapa guardado.
- Robot ubicado sobre la pista.
- TF disponible entre `map`, `odom` y `base_link`.

Verificacion:

```bash
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map base_link
```

### Opcion B: AMCL con Occupancy Map

Usa `map3.yaml` y `map3.pgm` con `nav2_map_server` y AMCL.

Primero deja corriendo el simulador del paso 1.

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
ros2 launch juanjo_bringup amcl_localization.launch.py map:=src/juanjo_gazebo/maps/map3.yaml
```

Terminal 4, RViz:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz
```

Deberias ver:

- `map_server` publicando `/map`.
- `amcl` publicando localizacion.
- En RViz, particulas de AMCL si agregas display `PoseArray` en
  `/particle_cloud`.
- LiDAR alineado con las paredes del mapa.

Topicos importantes:

```text
/map             mapa guardado
/amcl_pose       pose estimada por AMCL
/particle_cloud  particulas de AMCL
/tf              map -> odom -> base_link
```

## 8. Planificacion Global con Goal Manual en RViz

Esta seccion calcula una ruta desde la posicion actual del robot hasta un goal
seleccionado en RViz.

Requisitos:

- Simulador corriendo.
- Localizacion corriendo, preferiblemente paso 7.
- RViz abierto con `Fixed Frame: map`.

Terminal nueva, Dijkstra:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_planner dijkstra_node
```

En RViz:

1. Abre `rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz`.
2. Usa la herramienta `2D Goal Pose`.
3. Haz click sobre un punto libre del mapa.

Deberias ver:

- En la terminal: `Path published with ... poses`.
- En RViz: una linea de path sobre el mapa.
- En `/planned_path`: un `nav_msgs/Path`.

Topicos importantes:

```text
/map           mapa de entrada
/goal_pose     goal enviado desde RViz
/planned_path  path calculado por Dijkstra
/tf            pose actual del robot
```

Verificaciones:

```bash
ros2 topic echo /goal_pose
ros2 topic echo /planned_path --once
```

Alternativa ARA* para goal manual:

```bash
ros2 run juanjo_path_planner ara_path_planner --ros-args -p goal_source:=rviz -p topics.path_topic:=/planned_path
```

## 9. Waypoints Fijos y Edicion en RViz

Contiene principalmente:

- Archivo `src/juanjo_path_planner/config/fixed_waypoints.yaml`.
- Visualizacion de puntos fijos como marcadores.
- Interactive markers para mover waypoints desde RViz.
- Guardado automatico del YAML cuando se mueven los puntos.

Primero deja corriendo simulador, localizacion y RViz.

Terminal nueva:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_planner editable_waypoint_manager
```

Deberias ver:

- En terminal: cantidad de waypoints cargados.
- En RViz: marcadores de waypoints si agregas los displays.
- El archivo YAML se actualiza si mueves waypoints.

Agregar visualizacion en RViz:

1. `Add` -> `MarkerArray`.
2. Topic: `/fixed_waypoints/markers`.
3. `Add` -> `Path`.
4. Topic: `/fixed_waypoints/path`.
5. `Add` -> `PoseArray`.
6. Topic: `/fixed_waypoints/poses`.
7. Para mover puntos: `Add` -> `InteractiveMarkers`.
8. Update Topic: `/fixed_waypoints/update`.

Topicos importantes:

```text
/fixed_waypoints/markers   esferas y textos de waypoints
/fixed_waypoints/path      linea que une waypoints
/fixed_waypoints/poses     poses de los waypoints
/fixed_waypoints/update    interactive markers para moverlos
```

Archivo que queda guardado:

```text
src/juanjo_path_planner/config/fixed_waypoints.yaml
```

## 10. Mision por Waypoints y Path Completo

Esta seccion usa los waypoints fijos, llama al servicio `/get_plan` para cada
segmento y publica una ruta completa en `/planned_path`.

Requisitos:

- Simulador corriendo.
- Localizacion con `map`.
- RViz abierto si quieres visualizar.
- Planner ARA* corriendo porque expone el servicio `/get_plan`.

Terminal nueva, planner ARA* como servicio:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_planner ara_path_planner
```

Deberias ver:

- `ARA* Planner listo, esperando mapa...`
- `Servicio activo en: /get_plan`
- Cuando llegue `/map`, una linea indicando dimensiones del mapa.

Terminal nueva, mission manager:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_planner map_waypoint_mission
```

En esa misma terminal escribe:

```text
start_fixed
```

Luego escribe el numero de vueltas cuando pregunte:

```text
1
```

Deberias ver:

- `Cargados ... waypoints`.
- Mensajes `Seg 1/...`, `Seg 2/...` para cada tramo.
- `/planned_path: ... poses`.
- En RViz, la ruta completa sobre el mapa.

Topicos y servicios importantes:

```text
/get_plan           servicio nav_msgs/srv/GetPlan usado por la mision
/planned_path       path final que consume Pure Pursuit
/mission_full_path  path completo para visualizacion persistente
/map                mapa usado por ARA*
/tf                 pose actual del robot
```

En RViz:

- Display `Path` con topic `/planned_path`.
- Display `Path` con topic `/mission_full_path`.
- `Fixed Frame: map`.

Verificaciones:

```bash
ros2 service list | grep get_plan
ros2 topic echo /planned_path --once
ros2 topic echo /mission_full_path --once
```

Comandos de consola del mission manager:

```text
load_fixed   carga fixed_waypoints.yaml
start_fixed  carga fixed_waypoints.yaml y empieza mision
start        usa goals recibidos por /goal_pose
list         lista goals cargados
clear        borra goals cargados
stop         publica path vacio y detiene mision
```

## 11. Seguimiento de Trayectoria con Pure Pursuit

Contiene principalmente:

- Nodo `pure_pursuit_node`.
- Entrada: `/planned_path`.
- Salida: `/cmd_vel_nav`.
- Transformacion del path desde `map` al frame `base_link`.
- Seleccion de objetivo lookahead hacia adelante.

Requisitos:

- Simulador corriendo.
- Localizacion corriendo.
- `/planned_path` publicado desde Dijkstra o desde mission manager.
- `twist_mux` corriendo desde `ackermann.launch.py`.

Terminal nueva:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_tracking pure_pursuit_node
```

Deberias ver:

- En terminal: `Stable Pure Pursuit controller started`.
- Cuando llegue path: `Received path with ... poses`.
- `/cmd_vel_nav` publicando comandos.
- El carro siguiendo la ruta si no hay joystick/teclado con prioridad.

Topicos importantes:

```text
/planned_path  ruta global de entrada
/cmd_vel_nav   comando de navegacion
/cmd_vel_mux   salida de twist_mux
/tf            transformacion map -> odom -> base_link
```

Verificaciones:

```bash
ros2 topic echo /planned_path --once
ros2 topic echo /cmd_vel_nav
ros2 topic echo /cmd_vel_mux
```

Si el path se ve en RViz pero el carro no se mueve:

1. Revisa que `/cmd_vel_nav` publique.
2. Revisa que `/cmd_vel_mux` cambie.
3. Suelta joystick/teclado, porque tienen prioridad mayor.
4. Revisa TF:

```bash
ros2 run tf2_ros tf2_echo map base_link
```

## 12. Flujo Completo Recomendado para Path Planning + Tracking

Este es el flujo completo para correr la vuelta por waypoints.

Terminal 1, simulador:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup ackermann.launch.py gz_mode:=true
```

Terminal 2, localizacion con mapa guardado:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 launch juanjo_bringup slam_localization.launch.py map_file:=src/juanjo_gazebo/maps/map3
```

Terminal 3, RViz:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
rviz2 -d src/juanjo_gazebo/worlds/path_tracking.rviz
```

Terminal 4, planner ARA*:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_planner ara_path_planner
```

Terminal 5, mission manager:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_planner map_waypoint_mission
```

En Terminal 5:

```text
start_fixed
1
```

Terminal 6, tracker:

```bash
cd /home/lenovo/ExamenSuficiencia/RespuestaJuanjo
source install/setup.bash
ros2 run juanjo_path_tracking pure_pursuit_node
```

Resultado esperado:

- RViz muestra mapa, robot, LiDAR y `/planned_path`.
- `/cmd_vel_nav` publica comandos.
- `/cmd_vel_mux` toma la navegacion si no hay joystick/teclado activos.
- El carro sigue los waypoints.

## 13. Topicos Principales del Proyecto

Control:

```text
/joy                                      joystick crudo
/cmd_vel                                  teclado en Twist
/cmd_vel_joy                              joystick en TwistStamped
/cmd_vel_key                              teclado convertido a TwistStamped
/cmd_vel_ctrl                             comando reactivo TTC
/cmd_vel_nav                              comando Pure Pursuit
/cmd_vel_mux                              salida de twist_mux
/ackermann_steering_controller/reference  referencia final al controlador
```

Sensores y estado:

```text
/scan              LiDAR
/imu               IMU
/camera/image      camara frontal
/rear_camera/image camara trasera
/odom              odometria
/tf                transformaciones
/joint_states      articulaciones
```

Mapa, localizacion y planning:

```text
/map                mapa
/amcl_pose          pose AMCL
/particle_cloud     particulas AMCL
/goal_pose          goal desde RViz
/get_plan           servicio de planificacion por segmentos
/planned_path       path que sigue el tracker
/mission_full_path  path completo para RViz
```

Waypoints:

```text
/fixed_waypoints/markers
/fixed_waypoints/path
/fixed_waypoints/poses
/fixed_waypoints/update
```

## 14. Paquetes

```text
juanjo_description          modelo Ackermann, sensores, Xacro y control YAML
juanjo_ackermann_controller plugin ros2_control local para Ackermann
juanjo_gazebo              mundos, mapas, RViz y bridges Gazebo-ROS
juanjo_bringup             launches, joystick, teclado, mux, AEB
juanjo_ekf                 fusion simple de odometria/IMU
juanjo_ttc_follow_the_gap  navegacion reactiva con TTC
juanjo_path_planner        Dijkstra, ARA*, waypoints y mission manager
juanjo_path_tracking       Pure Pursuit
```

## 15. Diagnostico Rapido

Ver todos los topicos:

```bash
ros2 topic list
```

Ver TF principal:

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo odom base_link
```

Ver frecuencia de LiDAR y comandos:

```bash
ros2 topic hz /scan
ros2 topic hz /cmd_vel_mux
ros2 topic hz /cmd_vel_nav
```

Ver si existe mapa:

```bash
ros2 topic echo /map --once
```

Ver si existe path:

```bash
ros2 topic echo /planned_path --once
```

Problemas comunes:

- No se mueve: revisar `/cmd_vel_nav`, `/cmd_vel_mux` y prioridad de joystick.
- No aparece path: revisar `/map`, `/tf` y que ARA* tenga `/get_plan`.
- RViz no muestra mapa: usar `Fixed Frame: map` y revisar `/map`.
- RViz no muestra robot: revisar `robot_state_publisher`, `/joint_states` y TF.
- Planner falla: revisar que start/goal esten dentro del mapa y en espacio libre.

## 16. Referencias

Material base del curso:

- Mobile Robotics Autonomous Driving Course 2026-01:
  https://carnelian-coat-225.notion.site/Mobile-Robotics-Autonomous-Driving-Course-2026-01-2edcfa7b6cf280d39730ddb99778dc59

Repositorios consultados como referencia tecnica:

- zhm-real/PathPlanning. Referencia para algoritmos de path planning como
  Dijkstra, A*, ARA* y otros metodos de busqueda:
  https://github.com/zhm-real/PathPlanning.git
- zhm-real/MotionPlanning. Referencia para conceptos y estructuras de motion
  planning:
  https://github.com/zhm-real/MotionPlanning.git
- rosado-carlos/Ros2-jazzy-DDR-Simulator. Referencia para estructura de
  simulador ROS 2 Jazzy con Gazebo y paquetes de robotica movil:
  https://github.com/rosado-carlos/Ros2-jazzy-DDR-Simulator.git
