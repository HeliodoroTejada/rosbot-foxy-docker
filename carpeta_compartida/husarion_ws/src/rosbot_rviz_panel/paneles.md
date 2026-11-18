# Interfaz de Control y Supervisión en RViz2 (`rosbot_rviz_panel`)

Plugin nativo desarrollado en **C++ y Qt5 (`rviz_common::Panel`)** para la estación de control del **ROSbot 2 PRO** en **ROS 2 Foxy**. Centraliza la parada de emergencia, la supervisión de hardware, el control táctico de SLAM y el diagnóstico de red/DWB dentro de la propia ventana de RViz2, utilizando suscripciones ligeras (`SensorDataQoS`) para no añadir sobrecarga sobre el enlace Wi-Fi.

- **Ubicación en el workspace:** `~/carpeta_compartida/husarion_ws/src/rosbot_rviz_panel`
- **Entornos de ejecución:**
  - **Simulación (Gazebo):** `./simulacion.sh` (carga `rviz_config.rviz` con `use_sim_time:=true`).
  - **Robot físico:** `./launch_rosbot.sh` ejecutándose en el ROSbot 2 PRO y RViz2 en el contenedor del portátil (`use_sim_time:=false`, `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`). *(Los scripts distribuidos `real_onboard.sh` / `real_offboard.sh` están en desuso).*

---

## Arquitectura General y Watchdogs (`No Data`)

La interfaz (`RosbotPanel`) se organiza en tres bloques verticales:
1. **Zona superior fija (`ControlSafetyWidget`):** Siempre visible independientemente de la pestaña activa.
2. **Contenedor central por pestañas (`QTabWidget`):** Agrupa *Bateria y Base*, *SLAM y Mapa* y *Diagnostico y DWB*.
3. **Barra inferior de estado:** Muestra el nombre del nodo ROS activo y el modo de reloj (`Simulado (Gazebo)` o `Real (Hardware)`).

Para evitar que el operador tome decisiones sobre datos congelados o nodos caídos, cada módulo implementa **watchdogs por software (`QTimer`)**:
- **Detección de pérdida de telemetría:** Si un tópico o servidor no responde dentro de su ventana máxima permitida, pasa automáticamente a estado de fallo.
- **Degradación visual (`No Data`):** Los indicadores, tablas, barras y controles asociados cambian a **gris apagado** mostrando explícitamente **`No Data`** junto al tópico afectado.
- **Prioridad de seguridad:** El botón **E-Stop** nunca se bloquea ni se deshabilita; permanece siempre disponible para forzar velocidad nula en `/cmd_vel`.

---

## Descripción de los Módulos

### 1. Zona Superior Fija: Parada de Emergencia (E-Stop) y Limitador de Velocidad (`ControlSafetyWidget`)
Garantiza la detención inmediata del robot en cualquier pestaña y ofrece control sobre los límites cinemáticos de `controller_server`.

- **Elementos Qt5:**
  - **Botón E-Stop de enclavamiento (`QPushButton` checkable):** Verde en operación normal (`SISTEMA OPERATIVO`) y rojo intenso al activarse (`¡E-STOP ACTIVADO!`).
  - **Indicador de velocidad real:** Etiqueta de estado con velocidades lineal (`m/s`), angular (`rad/s`) y estado (`DETENIDO` / `EN MOVIMIENTO`).
  - **Limitador de velocidad Nav2 DWB:** Deslizadores (`QSlider`) y cajas numéricas (`QDoubleSpinBox`) sincronizados para velocidad lineal (`0.10`–`0.80 m/s`) y angular (`0.30`–`2.00 rad/s`), acompañados de tres perfiles rápidos (*Lento `0.15 m/s`*, *Normal `0.30 m/s`*, *Máximo `0.50 m/s`*).
- **Conexiones ROS 2:**
  - Publicador en `/cmd_vel` (`geometry_msgs/msg/Twist`).
  - Cliente de acción hacia `/navigate_to_pose/_action/cancel_goal` (`action_msgs/srv/CancelGoal`).
  - Suscriptor a `/odom` (`nav_msgs/msg/Odometry`, `SensorDataQoS`).
  - Cliente de parámetros (`rclcpp::AsyncParametersClient`) hacia `/controller_server` (`FollowPath.max_vel_x`, `FollowPath.max_speed_xy`, `FollowPath.max_vel_theta`).
- **Funcionalidad y Watchdogs:**
  - Al pulsar **E-Stop**, se cancela la meta activa de Nav2 y un temporizador a `20 Hz` (`50 ms`) publica continuamente velocidades nulas (`0.0`) en `/cmd_vel` hasta su rearme manual.
  - **Watchdog de Odometría (`/odom` > `1000 ms`):** Si se interrumpe `/odom`, la etiqueta de velocidad pasa a gris apagado con `Odometria: No Data (/odom)`.
  - **Watchdog de Controlador (`/controller_server` > `2000 ms`):** Si Nav2 no está activo o no responde, los deslizadores y botones de perfil se bloquean en gris con `No Data (/controller_server)`. *(Nota: para no interferir con la rama de navegación del equipo, no se modifica `dwb_plugins` en el workspace, por lo que los parámetros cinemáticos dependen del soporte del controlador activo).*

---

### 2. Pestaña 1 (`Bateria y Base`): Salud Energética y Sensores de Chasis (`BatteryChassisWidget`)
Supervisa el estado de la batería Li-Ion 3S del ROSbot 2 PRO, el sensor frontal de distancia y la orientación del chasis.

- **Elementos Qt5:**
  - Barra de progreso (`QProgressBar`) con código de color dinámico (verde normal, ámbar aviso `< 11.1 V`, rojo crítico `< 10.2 V`), lectura de voltaje (`V`) y estado de carga.
  - Indicador de distancia frontal (`/range`) con alerta visual ante obstáculos cercanos (`< 0.25 m`).
  - Indicador de actitud (`Roll` y `Pitch` en grados, con aviso si supera `±15°`) y velocidad angular en Z (`/imu`).
- **Conexiones ROS 2:**
  - Suscriptores con `SensorDataQoS` a `/battery` (`sensor_msgs/msg/BatteryState`), `/range` (`sensor_msgs/msg/Range`) e `/imu` (`sensor_msgs/msg/Imu`).
- **Funcionalidad y Watchdogs:**
  - Calcula el porcentaje útil entre `9.6 V` (vacía) y `12.6 V` (llena) si el mensaje no incluye porcentaje directo.
  - **Watchdog de Batería (`/battery` > `3000 ms`):** En `./simulacion.sh` (donde Gazebo no publica batería) o ante caída del puente serie `/dev/ttyS4`, la barra se muestra en gris con `No Data (/battery)`.
  - **Watchdog de Proximidad e IMU (`/range` e `/imu` > `1500 ms`):** Cada bloque cambia de forma independiente a gris `No Data` si deja de recibir muestras.

---

### 3. Pestaña 2 (`SLAM y Mapa`): Minimapa Táctico 2D y Persistencia (`SlamMapWidget`)
Proporciona una vista cenital interactiva independiente de la cámara 3D de RViz y permite comandar metas 2D y guardar mapas de `slam_toolbox` / Nav2.

- **Elementos Qt5:**
  - Lienzo táctico 2D (`TacticalMapCanvas` con `QPainter` y `QImage`) con cuadrícula métrica (`1 m`), estela de recorrido (hasta `300` puntos), ruta global planificada y marcador de meta activa.
  - Barra superior con casilla **"Seguir robot"** y botones de zoom (`+`, `-`, `Encajar`).
  - Etiquetas de telemetría con dimensiones del mapa (`m` y `m/px`) y pose actual (`X`, `Y`, `Yaw` en grados).
  - Bloque de persistencia con campo de nombre (`QLineEdit`, por defecto `rosbot_map`) y botón **"Guardar Mapa"** *(sin opción de borrado de mapas desde la interfaz para evitar pérdidas accidentales)*.
- **Conexiones ROS 2:**
  - Suscriptor a `/map` (`nav_msgs/msg/OccupancyGrid`, QoS *Transient Local* + *Reliable*).
  - Suscriptor a `/transformed_global_plan` (`nav_msgs/msg/Path`).
  - Consulta de transformaciones mediante `tf2_ros::Buffer` (`map` $\rightarrow$ `base_link`).
  - Publicador en `/goal_pose` (`geometry_msgs/msg/PoseStamped`).
- **Funcionalidad y Watchdogs:**
  - **Interacción con ratón:** Arrastrar con **clic izquierdo** desplaza el plano; la **rueda** ajusta el zoom; hacer **clic derecho o arrastrar** fija posición y orientación de destino y publica directamente en `/goal_pose`.
  - **Guardado estructurado:** Al pulsar **Guardar Mapa**, crea automáticamente `~/carpeta_compartida/husarion_ws/maps/<nombre>/<nombre>` (añadiendo sufijo `_1`, `_2`... si ya existe) y ejecuta en segundo plano `nav2_map_server map_saver_cli` (`.yaml` / `.pgm`) junto con `/slam_toolbox/serialize_map` (`.posegraph`).
  - **Watchdog de Mapa y TF (`/map` > `6000 ms` o sin `TF map->base_link`):** El lienzo muestra `No Data (/map)` y deshabilita el botón de guardado hasta recuperar el mapa.

---

### 4. Pestaña 3 (`Diagnostico y DWB`): Watchdog de Red, Caudal 3D y Telemetría DWB (`DiagnosticsDwbWidget`)
Monitoriza en tiempo real la estabilidad temporal de los tópicos críticos, el ancho de banda de la cámara Astra y el estado de publicación del controlador local DWB.

- **Elementos Qt5:**
  - **Tabla de latencias y caudal (`QTableWidget`):** Supervisa `/pose`, `/odom`, `/scan` y `/camera/points` mostrando frecuencia (`Hz`), desfase respecto a `header.stamp` (`ms`) con detección de tendencia (`Estable`, `Subiendo ↑`, `Desfase alto > 150 ms`) y tráfico/resolución (`KB/s`, número de haces o `MB/s`).
  - **Indicador de presupuesto 3D Astra:** Muestra puntos por nube y caudal en `MB/s` frente al límite de `6.5 MB/s` (diseñado para ~`6.14 MB/s` con `pixel_stride=2` a `5 Hz`).
  - **Bloque Controlador Local DWB Parcheado (`/marker`):** Indicador de estado (verde activo con `Hz` y número de trayectorias candidatas, ámbar si navega sin `/marker`, gris `No Data` en reposo) y telemetría de `/local_plan` (número de puntos y horizonte en metros).
- **Conexiones ROS 2:**
  - Suscriptores ligeros (`SensorDataQoS`) a `/pose` (`PoseStamped`), `/odom` (`Odometry`), `/scan` (`LaserScan`) y `/camera/points` (`PointCloud2`).
  - Suscriptores pasivos a `/marker` (`visualization_msgs/msg/MarkerArray`) y `/local_plan` (`nav_msgs/msg/Path`).
- **Funcionalidad y Watchdogs:**
  - En modo simulación (`use_sim_time:=true`), `/pose` se marca automáticamente como `N/A (Sim)` al ser exclusivo del puente serie del robot real.
  - **Supervisión pasiva de DWB:** El panel observa `/marker` sin modificar parámetros de Nav2. En `rviz_config.rviz` se puede mantener desmarcado el display `MarkerArray` en la vista 3D para visualizar únicamente la trayectoria elegida (`/local_plan` / `/transformed_global_plan`) mientras este widget sigue validando la frecuencia de `/marker`.
  - **Timeouts por tópico:** `2500 ms` para `/pose`, `/odom`, `/scan`, `/marker` y `/local_plan`; `3500 ms` para `/camera/points`.

---

## Resumen de Watchdogs

| Módulo | Fuente Vigilada | Timeout | Comportamiento ante Fallo (`No Data`) |
| :--- | :--- | :--- | :--- |
| **Control y Velocidad** | `/odom` | `1000 ms` | Etiqueta de velocidad en gris + `No Data (/odom)` |
| **Control y Velocidad** | `/controller_server` | `2000 ms` | Deslizadores y perfiles bloqueados en gris + `No Data` |
| **Batería y Base** | `/battery` | `3000 ms` | Barra de batería en gris + `No Data (/battery)` |
| **Batería y Base** | `/range`, `/imu` | `1500 ms` | Indicador correspondiente en gris + `No Data` |
| **SLAM y Minimapa** | `/map` y `TF (map->base_link)` | `6000 ms` | Lienzo en gris `No Data (/map)` y bloqueo de guardado |
| **Diagnóstico y DWB** | `/pose`, `/odom`, `/scan`, `/marker`, `/local_plan` | `2500 ms` | Fila/indicador en gris + `No Data` (`N/A` en `/pose` en Sim) |
| **Diagnóstico y DWB** | `/camera/points` | `3500 ms` | Fila y etiqueta de caudal 3D en gris + `No Data` |

---

## Compilación Rápida

```bash
cd ~/carpeta_compartida/husarion_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select rosbot_rviz_panel --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash