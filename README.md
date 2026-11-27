# sura_task_priority_actions

Acciones ROS 2 Humble para enviar objetivos de percepción a tareas de control
cartesiano de task priority, abrir/cerrar los grippers mediante velocidad y
retirar la base con compensación de wrench mediante `PullNet` y regular
el esfuerzo de la red mediante `NetPullAdmittance` y estimarlo mediante
`EstimateNetWrench` a partir de TF y un modelo físico reducido independiente.
Paquete independiente de las acciones de planificación: no modifica
`sura_manipulation_actions` ni planifica trayectorias. Cada servidor C++ es un
nodo lifecycle. `Grasp` sigue siendo únicamente seguimiento cartesiano;
`GripperCommand` acciona la pinza por separado.

## Compilación (usuario)

Desde la raíz del workspace indicada en las instrucciones:

```bash
cd /home/salva/sura_ws_meta
source /opt/ros/humble/setup.bash
colcon build --packages-select sura_task_priority_actions
source install/setup.bash
```

En el equipo CIRTESU actual la raíz es `/home/cirtesu/sura_new_ws`; sustituir el
`cd` anterior por esa ruta. Las dependencias del workspace deben estar compiladas
y disponibles en el entorno, especialmente los mensajes de
`task_priority_kinematic_control`. Si faltan, el usuario puede compilar las
dependencias mediante `colcon build --packages-up-to sura_task_priority_actions`.
El nuevo servidor enlaza únicamente el soporte de mensajes del controlador;
el lanzamiento no carga MoveIt ni inicia el controlador. El paquete del
controlador conserva sus propias dependencias transitivas de compilación.

## Lanzamiento

Para iniciar los cinco servidores (`Grasp`, `GripperCommand`, `PullNet`,
`NetPullAdmittance` y `EstimateNetWrench`),
configurados y activados automáticamente:

```bash
ros2 launch sura_task_priority_actions all_actions.launch.py robot_namespace:=cirtesub
```

Los argumentos comunes son `robot_namespace`, `use_sim_time` y `autostart`.
Cada servidor admite su propio YAML y nombre de acción mediante
`grasp_params_file` / `grasp_action_name`, `gripper_params_file` /
`gripper_action_name`, `pull_net_params_file` / `pull_net_action_name` y
`net_pull_admittance_params_file` / `net_pull_admittance_action_name` y
`estimate_net_wrench_params_file` / `estimate_net_wrench_action_name`.
Por ejemplo, para cargar la calibración de fuerza:

```bash
ros2 launch sura_task_priority_actions all_actions.launch.py \
  pull_net_params_file:=/ruta/pull_net_calibrado.yaml
```

Este launch inicia los servidores; las maniobras comienzan al enviar objetivos.
Los controladores deben estar activos previamente. `PullNet` exige límites
positivos de fuerza y momento; admite ganancias cero para seguir el target
sin compensación de fuerza.

Con el controlador y las tareas de pose ya activos:

```bash
ros2 launch sura_task_priority_actions grasp.launch.py
```

Este lanzamiento configura y activa `/grasp_action_server` automáticamente.
`use_sim_time` es `false` por defecto. Usar `true` únicamente si existe `/clock`
y los timestamps de percepción y TF usan ese reloj.

Opciones: `robot_namespace:=cirtesub`, `action_name:=/mi/grasp`,
`params_file:=/ruta/grasp.yaml`, `autostart:=false` y `use_sim_time:=false`.
Con gestión manual:

```bash
ros2 launch sura_task_priority_actions grasp.launch.py autostart:=false
ros2 lifecycle set /grasp_action_server configure
ros2 lifecycle set /grasp_action_server activate
```

Los parámetros se leen al configurar. Para cambiarlos, desactivar, limpiar,
ajustar los parámetros y volver a configurar y activar el nodo.

## Acción Grasp

Tipo `sura_task_priority_actions/action/Grasp`, endpoint predeterminado
`/cirtesub/manipulation/grasp`. Ejemplo para la pose del agujero:

```bash
ros2 action send_goal /cirtesub/manipulation/grasp \
  sura_task_priority_actions/action/Grasp \
  '{object_pose_topic: /cirtesub/net_hole_detector/selected_pose, arm: right, position_threshold: 0.02, orientation_threshold: 0.10, timeout_sec: 30.0}' \
  --feedback
```

| Campo del goal | Significado |
| --- | --- |
| `object_pose_topic` | Topic `geometry_msgs/PoseStamped`; debe llegar una nueva observación después de aceptar el goal |
| `arm` | `left` o `right` |
| `position_threshold` | Distancia euclídea máxima en metros |
| `orientation_threshold` | Ángulo mínimo entre orientaciones en radianes, equivalente para `q` y `−q` |
| `timeout_sec` | Tiempo máximo total desde la aceptación, incluida la espera inicial |

Todos los números deben ser finitos y positivos. Los topics inválidos, el topic
de objeto igual a un target, el servidor inactivo, una task desactivada/sin
estado reciente o un target sin suscriptor provocan rechazo del goal. El motivo
se escribe en el log (ROS no incluye un mensaje de resultado en un goal rechazado).
Solo se admite un goal simultáneo en este servidor, incluso para brazos distintos.

El feedback contiene `phase` (`WAITING_FOR_OBJECT`, `TRACKING`, `SETTLING`,
`STOPPING`), `target_pose`, `measured_pose`, `position_error`,
`orientation_error` y `elapsed_sec`. Antes de disponer de un objetivo los errores
son NaN. La pose objetivo aún no existe y el consumidor debe comprobar `phase`.
El resultado contiene `success`, `message`, `final_position_error` y
`final_orientation_error`; los errores son NaN si nunca se pudo compararlos.

## Topics del controlador

Con `robot_namespace:=cirtesub` y la configuración incluida:

| Brazo | Task | Target | Estado |
| --- | --- | --- | --- |
| `left` | `left_pose` | `/cirtesub/alpha/controller/task_priority/tasks/left_pose/target` | `/cirtesub/alpha/controller/task_priority/tasks/left_pose/state` |
| `right` | `right_pose` | `/cirtesub/alpha/controller/task_priority/tasks/right_pose/target` | `/cirtesub/alpha/controller/task_priority/tasks/right_pose/state` |

Los targets son `PoseStamped`; el estado es
`task_priority_kinematic_control/msg/TaskState`. El archivo `config/grasp.yaml`
permite sobrescribir `arms.left/right.target_topic`, `state_topic` y `task_id`.
Los topics vacíos se derivan del namespace y del task ID. Los nombres relativos
se resuelven respecto al namespace del nodo.

`TaskState.frame_id` identifica el enlace controlado, no la referencia de
`frame_pose`. En las tareas actuales, `frame_pose` y el vector `target` están
en el frame mundial del controlador: `world_frame` debe coincidir con él
(`world_ned` por defecto). Como `TaskState` no lleva timestamp, se mide su edad
por recepción. El feedback de pose medida lleva el instante de lectura local.

El servidor usa QoS reliable/volatile para targets y estados, y QoS de sensor
best-effort/volatile para la percepción. Acepta imágenes de percepción convertidas
a `PoseStamped` tanto de publicadores reliable como best effort; no procesa imágenes.

## Seguimiento y finalización

- Cada nueva pose válida se transforma a `world_frame` mediante TF al timestamp
  de la observación. Se transforma también su orientación; no se impone una
  orientación nueva. El cuaternión se normaliza.
- Se ignoran quaternions nulos, valores no finitos, frame vacío, timestamp cero,
  poses antiguas, repetidas o fuera de orden y poses sin TF. Se toleran hasta
  0.1 s de desfase futuro entre relojes. Las poses idénticas no reenvían targets
  innecesarios. Las observaciones con TF pendiente no se reintentan: se espera
  la siguiente pose del topic.
- La task elegida debe estar activa y con pose medida válida; nunca se activa
  automáticamente ni se cambian prioridades, ganancias o el control de la base.
- Al perder percepción, continúa el último objetivo hasta éxito, cancelación o
  timeout. Antes de recibir la primera pose simplemente espera dentro del timeout.
- El estado debe reflejar el último target en una muestra recibida después de
  enviarlo. Publicar un target no basta para declarar éxito. Los errores se
  comparan con la pose medida, no con `TaskState.error` de otra tarea/objetivo.
- Ambos errores deben permanecer dentro de los umbrales durante `settle_time_sec`
  (0.5 s). Salir de cualquiera reinicia la permanencia. Nuevos objetivos dentro
  de los umbrales no reinician por sí solos ese intervalo, pero el target actual
  debe estar reflejado por el controlador antes de completar la acción.
- El timeout, la permanencia y la edad del estado usan reloj monotónico para no
  quedar bloqueados por una pausa del reloj ROS. La edad de percepción y TF usan
  el reloj ROS de los mensajes. La supervisión y feedback se ejecutan a 20 Hz;
  la llegada de estado también permite detectar convergencia o fallos.
- Tras éxito se conserva el último target en el controlador.

## Cancelación, fallos y mantenimiento

En cancelación, timeout, desactivación de la task o pérdida de su estado, deja
de seguir percepción e intenta publicar la pose medida actual como target de
mantenimiento. En cancelación y timeout espera hasta
`hold_confirmation_timeout_sec` (1 s) a que una muestra nueva refleje ese target.
El resultado indica explícitamente `confirmed`, `sent but NOT confirmed` o
`could NOT be sent`. Esta confirmación es de aceptación del target, no una
medida independiente de velocidad cero.

Sin estado reciente, task activa o suscriptor de target, no fabrica una pose de
mantenimiento y comunica que no pudo confirmar la detención. La desactivación,
limpieza o shutdown lifecycle envía mantenimiento si es posible y termina la
acción sin bloquear la transición esperando confirmación. Una terminación abrupta
del proceso no sustituye a cancelar la acción antes de detener el servidor.
El timeout general puede prolongarse hasta 1 s adicional para confirmar el
mantenimiento. La cancelación finaliza como `CANCELED`; los fallos como `ABORTED`.

Ningún otro nodo debe enviar targets ni ejecutar acciones sobre la misma task
mientras `grasp` la utiliza. Este servidor no reserva el controlador frente a
otros procesos: solo excluye goals concurrentes de su propia acción. No aplica
un offset de acercamiento; el origen de la pose del objeto se envía directamente
como pose objetivo del enlace controlado.

## Parámetros nominales

| Parámetro | Valor |
| --- | --- |
| `settle_time_sec` | 0.5 s |
| `state_max_age_sec` | 0.5 s |
| `object_pose_max_age_sec` | 1.0 s |
| `control_rate_hz` | 20 Hz |
| `tf_timeout_sec` | 0.05 s |
| `hold_confirmation_timeout_sec` | 1.0 s |
| `target_ack_position_tolerance` | 0.00001 m |
| `target_ack_orientation_tolerance` | 0.00001 rad |

## Pruebas

Después de compilar, el usuario puede ejecutar:

```bash
colcon test --packages-select sura_task_priority_actions
colcon test-result --verbose
```

Incluye pruebas C++ de geometría, equivalencia de quaternions, datos inválidos,
umbrales y permanencia. Las pruebas launch usan transporte ROS real y un
controlador simulado: verifican autostart lifecycle, ambos brazos, seguimiento,
pérdida de percepción, cancelación con mantenimiento, timeout, estado obsoleto,
TF, descarte de poses y objetivos rechazados o concurrentes. No mueven el robot
real: usan los namespaces exclusivos `/test_grasp` y `/test_gripper`.

## Abrir y cerrar grippers: GripperCommand

Con el controlador de velocidad del gripper seleccionado ya activo:

```bash
ros2 launch sura_task_priority_actions gripper.launch.py robot_namespace:=cirtesub
```

Arranca y activa `/gripper_action_server`, que ofrece
`/cirtesub/manipulation/gripper_command`. No cambia controladores ni publica
objetivos cartesianos. La teleoperación u otros nodos no deben mandar comandos
al mismo gripper durante la acción. Los controladores de posición del mismo eje
deben estar inactivos. Tener un suscriptor al tópico de comandos no demuestra
que el controlador esté activo: esto es un requisito previo del lanzamiento.

Ejemplo de cierre del gripper derecho (todos los campos del objetivo son
obligatorios; cero no selecciona valores por defecto):

```bash
ros2 action send_goal /cirtesub/manipulation/gripper_command \
  sura_task_priority_actions/action/GripperCommand \
  "{arm: right, command: close, speed: 0.005, min_position: 0.0, max_position: 0.015, position_tolerance: 0.0001, movement_threshold: 0.00005, stall_time_sec: 0.5, timeout_sec: 10.0}" \
  --feedback
```

Para abrir, usar `command: open`; para la izquierda, `arm: left`. Las posiciones
y tolerancias son metros del eje prismático `axis_a`, no la distancia entre
las mordazas. `speed` es la magnitud positiva en m/s; el servidor elige el signo.
Los límites del objetivo deben estar dentro de los límites configurados y la
posición inicial dentro de ese intervalo, admitiendo `position_tolerance`.

La acción publica una velocidad periódica hasta una de estas condiciones:

- Llega a `min_position` o `max_position`, según el sentido, dentro de
  `position_tolerance`: éxito con `limit_reached=true`.
- Tras la gracia inicial `startup_grace_sec`, el rango de posiciones observadas
  permanece dentro de `movement_threshold` durante `stall_time_sec`: éxito con
  `stalled=true`. El intervalo se reinicia cuando el rango supera el umbral;
  así, el desplazamiento lento acumulado también cuenta como movimiento.
- Cancelación: resultado cancelado. Timeout, posición inválida/fuera de límites,
  pérdida de estado o del suscriptor de comandos: resultado abortado.

En todos los caminos terminales se publica velocidad cero antes del resultado,
también al desactivar, limpiar o apagar el nodo mediante lifecycle. Esto limpia
la referencia de velocidad; no confirma físicamente la parada ni mantiene
fuerza de agarre. Un cierre inmóvil indica posible contacto o atasco, no confirma
por sí solo que haya un objeto. La apertura inmóvil también finaliza y se
distingue de llegar al límite mediante `stalled`.

Solo se acepta un objetivo a la vez en este servidor. Los objetivos nuevos se
rechazan mientras otro esté activo, incluso para el otro gripper. El feedback
incluye posición, velocidad mandada, tiempo inmóvil y tiempo total. Los plazos
de ejecución utilizan reloj monotónico, también con `use_sim_time=true`.

Los parámetros de `config/gripper.yaml` se leen al configurar:

| Parámetro | Valor / significado |
| --- | --- |
| `control_rate_hz` | 50 Hz |
| `state_max_age_sec` | 0.5 s; abortar si no hay muestras nuevas válidas |
| `startup_grace_sec` | 0.3 s antes de comenzar la detección de inmovilidad |
| `joint_states_topic` | Vacío deriva `/<robot_namespace>/joint_states` |
| `arms.<left/right>.joint_name` | Vacío deriva `<robot_namespace>/alpha_<left/right>/axis_a` |
| `arms.<left/right>.command_topic` | Vacío deriva `/<robot_namespace>/alpha/controller/alpha_<left/right>_gripper_velocity_controller/commands` |
| `arms.<left/right>.min_position` | 0.0 m; límite inferior permitido |
| `arms.<left/right>.max_position` | 0.015 m; límite superior permitido |
| `arms.<left/right>.max_speed` | 0.01 m/s; velocidad máxima aceptada |
| `arms.<left/right>.close_at_upper_limit` | `false`: cerrar reduce `axis_a`, abrir lo aumenta |

El sentido por defecto corresponde a las mordazas del URDF actual. Si el
hardware utiliza el sentido contrario, configurar `close_at_upper_limit: true`
para ese lado. Los tópicos y nombres articulares pueden sobrescribirse.
El launch admite `robot_namespace`, `params_file`, `action_name`, `autostart`
y `use_sim_time`, igual que `grasp.launch.py`.

Solo cuentan muestras nuevas del joint seleccionado. Los mensajes con timestamp
no nulo deben ser recientes y estrictamente posteriores al anterior; los drivers
sin timestamp usan tiempo local de recepción. Una posición ausente no renueva
la vigencia del joint; una posición no finita o un array incompleto lo invalida.

`test/test_gripper_server.launch.py` cubre límites y sentidos de ambos lados,
contacto/inmovilidad, movimiento lento, posición ya en el límite, cancelación,
timeout, pérdida/repetición/invalidez de muestras, rechazo de objetivos y
desactivación lifecycle con velocidad final cero.

## Retirada de la base con compensación: PullNet

`PullNet` mueve únicamente la base; el brazo debe estar inmovilizado mediante
su controlador antes de iniciar la acción. No publica targets del gripper,
velocidades articulares ni comandos de apertura/cierre. No comprueba el agarre.
La retirada se mide como desplazamiento de base, no como deformación observada
de la red. La orientación objetivo de la base se conserva; la orientación mundial
del gripper no se controla independientemente de ella.

Antes de usarlo, configurar en una copia de `config/pull_net.yaml`:

- `compensation_gains`: seis ganancias no negativas. Transforman fuerza en m/s
  y momento en rad/s, en los ejes del wrist. Todas pueden ser cero: se desactiva
  la compensación y la base sigue su target normalmente.
- `force_limit` y `torque_limit`: normas máximas positivas del wrench bruto,
  en N y N·m, respecto al origen del wrist.
- Los límites de velocidad/aceleración, seguimiento y vigencia adecuados al
  robot y al estimador. Las velocidades/aceleraciones configuradas limitan
  el feedforward de compensación; el movimiento total también depende de la
  corrección de posición y de los límites del controlador existente.

El servidor rechazará objetivos si `force_limit` o `torque_limit` no son
positivos. Con ganancias cero sigue requiriendo el wrench y conserva la detección
de sobrecarga, pero no requiere TF ni calcula el Jacobiano. Ajustar los límites
a la carga permitida por el robot. Las ganancias
no son una calibración universal de fuerza a movimiento y esta ley no garantiza
una tensión concreta.

```bash
ros2 launch sura_task_priority_actions pull_net.launch.py \
  robot_namespace:=cirtesub params_file:=/ruta/pull_net_calibrado.yaml
```

Con el estimador de wrench y la tarea `base_pose` ya activos:

```bash
ros2 action send_goal /cirtesub/manipulation/pull_net \
  sura_task_priority_actions/action/PullNet \
  "{displacement: {x: -0.2, y: 0.0, z: 0.0}, force_topic: /cirtesub/sensors/alpha_right/wrench/sensed, duration_sec: 10.0, timeout_sec: 30.0}" \
  --feedback
```

Los XYZ se expresan en el body al aceptar la acción. Un X negativo solicita
retirada respecto al frente inicial, aunque la orientación medida cambie después.
`duration_sec` es la duración nominal de interpolación; preparación y pausas por
error de seguimiento pueden alargarla. `timeout_sec` debe ser mayor y cuenta
**desde la aceptación**, incluyendo preparación, movimiento y mantenimiento.
Al alcanzar el destino dentro de tolerancia de posición y yaw durante
`settle_time_sec`, el feedback cambia de `PULLING` a `HOLDING`. La acción sigue
compensando: no devuelve éxito al llegar. Vencer el timeout siempre aborta con
`reason: TIMEOUT`, incluso durante `HOLDING`.

### Fuerza, frame y Jacobiano

El campo `force_topic` del objetivo selecciona el sensor. En la simulación de
CIRTESUB, usar `/cirtesub/sensors/alpha_right/wrench/sensed` para el derecho y
`/cirtesub/sensors/alpha_left/wrench/sensed` para el izquierdo. Si se omite o se
deja vacío, se usa el parámetro `force_topic` del servidor; vacío también ese
parámetro, deriva `/<robot_namespace>/sensors/alpha_right/wrench/sensed`.
Un tópico explícito en el objetivo sigue permitiendo conectar un estimador externo.

`force_topic` recibe `geometry_msgs/WrenchStamped` con fuerza y momento externos
**sobre el robot**, expresados en los ejes y respecto al origen de
`header.frame_id` (por ejemplo el wrist). Si el estimador informa la acción del
robot sobre la red, usar `force_sign: -1.0`.

Se requiere timestamp no nulo, reciente y estrictamente creciente, con el mismo
reloj ROS que el servidor. Con compensación no nula, debe existir TF desde
`base_frame` hasta ese frame al preparar el objetivo: al tiempo de la muestra o
una transformación relativa reciente dentro de `tf_max_age_sec`. El frame no
puede cambiar durante el objetivo. Los datos
no finitos, sobrecarga o pérdida de TF abortan; las muestras repetidas/obsoletas
no renuevan la vigencia. El límite de carga se evalúa antes del filtrado.

Los sensores simulados llevan los frames
`cirtesub/alpha_left/ee_base_link` y
`cirtesub/alpha_right/ee_base_link`; sus TF ya los publica
`robot_state_publisher`, utilizando el puente `stonefish_ros2` original.
Con ganancias no nulas, se captura una sola transformación relativa base/wrist
válida por objetivo, aprovechando la precondición de brazo inmovilizado. Se
intenta obtener el TF al timestamp del wrench sin bloquear o el último TF con
desfase máximo `tf_max_age_sec` (0.1 s por defecto). La primera búsqueda puede
esperar `tf_timeout_sec` (0.05 s); si falla, se reintenta con las siguientes
muestras sin bloquear los callbacks de estado. Las cadenas completamente
estáticas son válidas a cualquier instante. Un desfase temporal aislado mantiene
la acción en `PREPARING`: solo se aborta con `TF_ERROR` si no se obtiene un TF
válido antes del plazo de preparación (o TIMEOUT si vence primero el total).
Después se conserva ese montaje relativo; la rotación y posición mundiales de
la base se siguen actualizando con su estado reciente. No mover las articulaciones
del brazo durante la acción. Con ganancias cero se omiten todas las búsquedas TF.
La reacción medida
en el wrist puede incluir cargas dinámicas y peso del gripper, no solo la red;
para aislar la fuerza de la red se puede conectar un estimador mediante el mismo
campo `force_topic`.

La conversión implementada es:

```text
w_filtered = filtro de primer orden del wrench en el wrist
v_wrist = -force_sign · diag(compensation_gains) · w_filtered
v_base = pseudoinversa amortiguada(J_base→wrist) · v_wrist
```

El Jacobiano tiene seis filas (velocidad lineal y angular del wrist) y cuatro
columnas (VX, VY, VZ y yaw de base, expresados en el mundo). Incluye el brazo de
palanca del wrist respecto a la base y la rotación de sus ejes. La pseudoinversa
usa `angular_length_scale` para ponderar las filas angulares y
`jacobian_damping` para regularizar. No se transforma el wrench a otro origen
antes de resolver: su origen ya aparece en el Jacobiano. La solución es de
mínimos cuadrados; no realiza correcciones independientes de roll/pitch.

### Tópicos, parámetros del controlador y parada

Con namespace `cirtesub`, los endpoints por defecto son:

| Uso | Endpoint |
| --- | --- |
| Acción | `/cirtesub/manipulation/pull_net` |
| Target de base | `/cirtesub/alpha/controller/task_priority/tasks/base_pose/target` |
| Feedforward | `/cirtesub/alpha/controller/task_priority/tasks/base_pose/feedforward` |
| Estado | `/cirtesub/alpha/controller/task_priority/tasks/base_pose/state` |
| Path previsto | `/cirtesub/manipulation/pull_net/path` |
| Wrench por defecto | `/cirtesub/sensors/alpha_right/wrench/sensed` |
| Nodo de parámetros remoto | `/cirtesub/alpha/controller/task_priority_controller` |

La acción comprueba mediante consultas de solo lectura que la tarea corresponde
a `base_frame`, su máscara es `[1,1,1,0,0,1]` y el controlador dispone de XYZ/yaw.
**No escribe parámetros del controlador** al iniciar, durante el movimiento ni
al detenerse. El cambio dinámico de parámetros del controlador actual puede
provocar una inversión de mutex entre su callback de parámetros y el bucle de
control; PullNet evita esa ruta por completo.

Con ganancias cero, `tasks.base_pose.auto_update_target_pose` puede conservar
su valor actual: no hay feedforward de compensación que reemplace los targets.
Con ganancias no nulas, se exige `tasks.base_pose.auto_update_target_pose: false`
en el YAML de arranque del controlador, **antes de activarlo**; si no está así,
la acción aborta con `PARAMETER_ERROR` sin cambiarlo. La acción no modifica ese
YAML, tareas del brazo, prioridades ni estabilización. No debe haber otro nodo
escribiendo las mismas referencias durante la ejecución.

Al cancelar, vencer el timeout, perder datos o desactivar el nodo por lifecycle:

1. Publica feedforward cero y un target con la pose medida actual, si hay datos
   válidos. Con pérdida de datos, intenta establecerlo si vuelven durante la parada.
2. Comprueba una muestra nueva del controlador que refleje el target y
   feedforward cero. Esta confirmación es de referencias, no de parada física.
3. Devuelve el resultado con la confirmación de parada. La espera es acotada por
   `stop_timeout_sec`, adicional al timeout que disparó la parada.

El resultado incluye `reason`, `hold_confirmed`, `parameters_restored`,
`movement_completed`, desplazamiento final y error de posición. El campo
`parameters_restored` se conserva por compatibilidad y es `true`: no se modifica
ningún parámetro remoto. Ya no existe una fase de restauración ni bloqueos de
objetivos por respuestas de escritura pendientes. Una consulta de preparación
sin respuesta aborta por su plazo de preparación/ejecución; se descarta su futuro
sin que una respuesta tardía pueda cambiar el controlador.
La parada lifecycle se procesa de forma asíncrona para no bloquear callbacks.
Este procedimiento requiere que el proceso y el controlador sigan ejecutándose;
no sustituye un watchdog ante caída del proceso. Con el controlador actual, un
feedforward sin caducidad puede persistir si el proceso desaparece abruptamente.

### Path y comprobaciones

El path es `nav_msgs/Path`, reliable y transient local: se puede añadir en RViz
después de iniciar o terminar la acción. Incluye por defecto 101 poses en
`world_frame`, orientación inicial y timestamps nominales de interpolación.
Se conserva al terminar y se reemplaza al aceptar el siguiente objetivo. Muestra
la trayectoria prevista, no las desviaciones producidas por compensación o
seguimiento; las pausas tampoco cambian sus timestamps nominales.

Los nombres pueden sobrescribirse con `base_frame`, `world_frame`,
`controller_node`, `base_task_id`, `target_topic`, `feedforward_topic`,
`state_topic`, `path_topic` y `force_topic`. El launch acepta `robot_namespace`, `action_name`,
`params_file`, `autostart` y `use_sim_time`.

Se preparan pruebas numéricas C++ y pruebas launch con controlador, parámetros,
wrench y TF simulados en `/test_pull`. Cubren transformación del recorrido,
Jacobiano y signo, límites, path latched, seguimiento acotado, HOLDING,
ausencia de escrituras de parámetros, ganancias cero con targets automáticos,
rechazo de configuración incompatible, cancelación, timeout, pérdida/repetición de datos,
TF y sobrecarga. Para ejecutarlas tras compilar, usar los comandos de pruebas
del apartado anterior. No se ejecutan compilaciones desde esta tarea.

## NetPullAdmittance: regular el esfuerzo de la red

Endpoint `/cirtesub/manipulation/net_pull_admittance`, tipo
`sura_task_priority_actions/action/NetPullAdmittance`. Desplaza la referencia de
la base en XYZ/yaw para alcanzar el wrench solicitado, sin enviar comandos al
brazo ni al gripper. El brazo debe permanecer inmovilizado externamente.
Conserva la estabilización de roll/pitch del controlador.

`freeze_target_axes` es un vector de cuatro booleanos en el orden X, Y, Z,
yaw, en el marco mundial. Cada `true` mantiene esa componente del target en el
valor medido al aceptar el objetivo, incluso si la base se aleja del target.
El YAML incluido usa `[false, false, false, true]` para fijar el yaw. Para fijar
también Z, usar `[false, false, true, true]`. El feedforward de compensación
permanece activo: esta opción fija el target, no garantiza que el robot permanezca
físicamente en esa pose. El parámetro se lee al configurar el nodo lifecycle.
La parada sigue usando la pose medida y restaura `auto_update_target_pose` como
antes. Solo se admiten exactamente cuatro booleanos.

```bash
ros2 launch sura_task_priority_actions net_pull_admittance.launch.py
```

Para configurar ganancias, pasar una copia editada de
`config/net_pull_admittance.yaml` mediante `params_file:=/ruta/config.yaml`;
con el lanzamiento conjunto, usar `net_pull_admittance_params_file`.
El YAML incluido configura ganancias no nulas para admittance y compensación
de yaw; revisar y ajustar las ganancias según el robot y la rigidez de la red
antes de solicitar regulación.

Ejemplo de objetivo (reacción de la red de +2 N en X del wrist derecho inicial):

```bash
ros2 action send_goal /cirtesub/manipulation/net_pull_admittance \
  sura_task_priority_actions/action/NetPullAdmittance \
  '{target_wrench: {header: {frame_id: cirtesub/alpha_right/ee_base_link}, wrench: {force: {x: 2.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}}, force_topic: "", max_displacement: 0.2, timeout_sec: 30.0}' \
  --feedback
```

`force_topic` vacío selecciona `/cirtesub/sensors/alpha_right/wrench/sensed`;
para el izquierdo, indicar `/cirtesub/sensors/alpha_left/wrench/sensed`.
Ambos sensores deben publicar `WrenchStamped` con frame y timestamps recientes.
El frame objetivo es obligatorio incluso con ganancias cero. Su origen y sus
ejes se congelan al aceptar el objetivo; su timestamp no programa la ejecución.
El montaje base/wrist se captura durante la preparación y después se actualiza
su pose mundial con la pose medida de la base. No se necesita una TF dinámica
del wrist en cada iteración. Para otros frames objetivo se exige TF reciente
correspondiente al inicio de la acción.

La transformación del wrench incluye el cambio de origen del momento:
`F_destino = R F_origen`, `tau_destino = R tau_origen + p × F_destino`.
Por eso especificar el mismo esfuerzo en el origen de la base o en el wrist
puede representar objetivos de momento distintos. La entrada representa la
reacción **sobre el robot**; `force_sign` permite invertir la lectura medida.
El wrench objetivo ya debe seguir esa convención y no se invierte.

La ley de avance usa `Jᵀ · (admittance_gains ⊙ (force_sign · wrench_filtrado − wrench_objetivo))`.
Las seis `admittance_gains` corresponden a fuerza XYZ y momento XYZ en el frame
actual de la muñeca. Una ganancia cero excluye esa componente del avance y de
la comprobación de `force_reached`. La configuración predeterminada regula solo
la fuerza Z. El jacobiano proyecta el resultado a velocidades XYZ mundiales y
yaw. Las seis `compensation_gains` multiplican la fuerza Z filtrada y corregida
por `force_sign` del wrist para generar velocidades X, Y, Z, roll, pitch y yaw,
en ejes del body. Se rotan las velocidades lineal y angular al mundo y se
reparten: XYZ/yaw a `base_pose`, roll/pitch a `stabilize`. Las ganancias admiten signo. Son grupos independientes;
todas las ganancias admiten cero. El servidor limita por separado velocidad
y aceleración de avance y compensación, así como el adelanto lineal/angular
del target respecto a la base medida.

La velocidad de compensación calculada y limitada aparece en el campo
`feedforward` del feedback y se publica también en
`/cirtesub/manipulation/net_pull_admittance/compensation` como
`geometry_msgs/msg/TwistStamped`, en ejes del frame mundial. El tópico publica
la orden completa antes de repartirla entre las dos tareas, incluido cero durante la parada:

```bash
ros2 topic echo /cirtesub/manipulation/net_pull_admittance/compensation
```

Las ganancias se leen al configurar el servidor.

Para usar compensación de roll/pitch, `stabilize` debe estar activa y permitir
inclinación: con `allow_roll_pitch: false` la tarea ignora el feedforward.
El servicio de la tarea permite habilitarla, por ejemplo:

```bash
ros2 service call /cirtesub/alpha/controller/task_priority/tasks/stabilize/enable_roll_pitch std_srvs/srv/Trigger '{}'
```

Comprueba el nombre real con `ros2 service list`. La acción no activa ni restaura
este modo. `stabilize_feedforward_topic` permite cambiar su topic. Cuando hay
ganancias de roll/pitch no nulas, se exige que tenga suscriptor; esto no confirma
que la tarea acepte inclinación. La parada publica cero también en ese topic;
`hold_confirmed` solo confirma la referencia de la tarea de base.

Antes de mover la base, la acción consulta la configuración y pone
`tasks.base_pose.auto_update_target_pose` a `false` mediante una petición
asíncrona. Espera una respuesta exitosa antes de regular, incluso si las ganancias
son cero. Necesita la versión de task priority que corrige la inversión de mutex
en los cambios de parámetros. Reintenta los rechazos por controlador ocupado a
intervalos de `parameter_retry_interval_sec` (0,1 s), dentro de
`preparation_timeout_sec`. Requiere XYZ/yaw habilitados en la tarea y en los DOF
de base. Al terminar restaura siempre `true`, aunque antes del objetivo fuera
`false`; también lo hace al cancelar, abortar o desactivar el servidor.
**Usar estas referencias de base en exclusiva**: detener `PullNet` y la
teleoperación antes de iniciar esta acción. La exclusión de objetivos es local
a este servidor; no arbitra otros publicadores.

Las fases son `PREPARING`, `REGULATING`, `HOLDING` y `STOPPING`. Con
`success_on_force_reached: true`, la acción termina con éxito tras mantener las
componentes activas dentro de `wrench_tolerances` durante `settle_time_sec` y
confirmar la referencia de parada. El YAML predeterminado exige ±2 N en Z
durante 10 s. Si el error sale del margen, el contador vuelve a cero. Con la
opción desactivada, continúa regulando hasta cancelación o timeout; usa
`effort_tolerances` para indicar HOLDING. El feedback conserva el residual completo de seis
componentes; los cuatro esfuerzos controlables no permiten imponer seis
componentes independientes.

`max_displacement` es el radio máximo desde la posición inicial, limitado
además por el máximo del YAML. Se supervisan posición medida y referencia.
El timeout usa reloj monotónico desde la aceptación e incluye preparación y
mantenimiento. Al vencer, el resultado es `TIMEOUT`/`ABORTED`, incluso después
de alcanzar la fuerza. Sobrecarga, pérdida de datos/TF, límite de recorrido y
desactivación también detienen la acción. En cada parada se publica
feedforward cero y un target basado en la pose medida, esperando confirmación
del estado del controlador durante `stop_timeout_sec`. `hold_confirmed` indica
confirmación de esas referencias, sin certificar inmovilidad física. Si faltan
datos, se informa que no pudo confirmarse. Después de confirmar la parada o
agotar esa espera, restaura `auto_update_target_pose: true` y espera confirmación
hasta `parameter_restore_timeout_sec` (5 s). Estas esperas pueden prolongar la
entrega del resultado más allá del timeout de ejecución. No envía `true` hasta
recibir la respuesta de cualquier escritura anterior de `false`, para evitar
que una respuesta tardía deje el controlador en el modo equivocado.

Si no logra confirmar la restauración, informa `PARAMETER_RESTORE_ERROR`, sigue
reintentándola en segundo plano y rechaza nuevos objetivos y limpieza lifecycle
hasta resolverla. En una cancelación conserva el estado ROS `CANCELED` y detalla
el error de restauración en el resultado. Esto requiere mantener el proceso en
marcha: terminarlo o perder permanentemente la conexión impide garantizar la
restauración remota.

`/cirtesub/manipulation/net_pull_admittance/path` publica un `nav_msgs/Path`
reliable/transient local con el **historial de targets**, hasta 2000 poses,
actualizado a `path_publish_rate_hz` y al terminar. Se conserva para RViz; no
es una trayectoria futura ni una medición del recorrido ejecutado.

Se incluyen pruebas numéricas de transformación, cambio de origen, proyección,
signo, límites y convergencia con una red elástica, y pruebas launch de
regulación, perturbación, cancelación, timeout, pérdidas de datos, ganancias
cero, path persistente y ausencia de comandos al brazo. Las comprobaciones de
parámetros de NetPullAdmittance ahora esperan la desactivación automática del
objetivo de pose y su restauración a `true`, incluidos reintentos por ocupación.
Estas pruebas requieren compilar las interfaces para ejecutarse; durante esta
implementación únicamente se revisa el código, sin compilar ni ejecutar pruebas.

## EstimateNetWrench: estimación de jalado sin Stonefish

Nodo lifecycle `estimate_net_wrench_action_server`, sin dependencia de ejecución
de Stonefish, GPU, sensores de fuerza ni controladores. Requiere TF actualizado
desde `world_frame` hasta el tool elegido. Los frames predeterminados coinciden
con las tareas de pose de CIRTESUB: `cirtesub/alpha_left/standard_jaws_tool` y
`cirtesub/alpha_right/standard_jaws_tool`. Funciona con el robot real y con TF de
simulación (`use_sim_time:=true` en ese caso).

El YAML instalado selecciona `force_model: calibrated_pull`: una respuesta
empírica de la red completa ajustada a las fuerzas medidas por el usuario.
El modelo físico reducido anterior queda disponible con `force_model: physics`.
Ambos toman el contacto inicial como cero; los parámetros se leen al configurar.

```bash
ros2 launch sura_task_priority_actions estimate_net_wrench.launch.py
```

Después de que la pinza haya agarrado la red, enviar este objetivo constituye
el trigger. No cierra la pinza ni envía comandos de movimiento:

```bash
ros2 action send_goal /cirtesub/manipulation/estimate_net_wrench \
  sura_task_priority_actions/action/EstimateNetWrench \
  "{arm: right, duration_sec: 0.0}" --feedback
```

Cambiar `right` por `left` para la otra pinza. `duration_sec: 0.0` mantiene la
estimación hasta cancelar el objetivo mediante un cliente de acciones ROS 2;
una duración positiva, por ejemplo `10.0`, termina con éxito tras ese número
de segundos desde la captura. El resultado contiene la última predicción incremental.
La cancelación termina como `CANCELED`; una pérdida de TF termina como `ABORTED`.
Una sola estimación puede estar activa: se rechazan objetivos concurrentes.
No modela agarre bimanual acoplado, deslizamiento ni detecta si la red se suelta;
hay que cancelar y volver a disparar después de cambiar el agarre.

La primera TF reciente disponible fija `grasp_pose` y el contacto de referencia.
En modo físico también fija los apoyos del modelo.
Si TF aún no está disponible, se espera hasta `capture_timeout_sec` sin bloquear
el executor. Esta captura ocurre después de recibir el objetivo, con la edad
máxima `tf_max_age_sec`; no reconstruye el instante previo del cierre de pinza.
Durante la estimación se aborta ante TF ausente, antigua, futura o con tiempo
que retrocede. Se publica a 30 Hz por defecto:

- `/cirtesub/manipulation/estimated_net_wrench/right`
- `/cirtesub/manipulation/estimated_net_wrench/left`

Solo publica el brazo seleccionado y mientras el objetivo está activo. El
mensaje `WrenchStamped` expresa el **incremento de wrench desde el agarre**,
con la convención de signo seleccionada, en ejes y respecto al origen de
`cirtesub/alpha_left/ee_base_link` o `cirtesub/alpha_right/ee_base_link`,
con el sello temporal de TF. La pose capturada es el cero de fuerza y momento.
En modo físico se calcula `delta_F_mundo = F_modelo_actual - F_modelo_inicial` y después se
expresa inicialmente en el tool actual; el momento allí es `offset x delta_F_tool`.
Finalmente se transforma el wrench completo al frame de salida, usando TF en
el mismo instante: `F_salida = R*F_tool`,
`M_salida = R*M_tool + t.cross(F_salida)`. No basta con renombrar el header.
Así, peso, corriente y precarga iniciales no aparecen como fuerza de jalado.
No se restan directamente componentes expresadas en orientaciones distintas.
Una rotación que no desplaza el contacto no crea por sí sola un incremento.
Si el contacto se desplaza por un offset, sí puede deformar la red.
En modo físico, amortiguación y arrastre dependientes de velocidad pueden producir fuerza
aunque se esté pasando por la posición inicial; al capturar se asume reposo.
El modelo interno calcula la reacción externa sobre el robot, opuesta al jalado.
La salida aplica después `wrench_sign` a fuerza y momento: el valor predeterminado
`-1.0` adopta el signo del sensor observado; `+1.0` conserva la reacción externa.
No se fuerza una componente a ser siempre negativa: depende del eje y del
sentido del jalado. En el ensayo de jalado hacia -Z, la salida pasa a Z negativa.
El feedback incluye la pose inicial, la actual, el desplazamiento del punto de
contacto en ejes del mundo y el wrench. No se conecta automáticamente a los
topics de fuerza medidos de `PullNet` o `NetPullAdmittance`.

### Curva calibrada con medidas del sensor y ajuste visual

Los primeros puntos comunicados por el usuario fueron aproximadamente
7, 17 y 35 N a 20, 40 y 60 cm de desplazamiento total desde el agarre,
con 5–6 cm de holgura inicial. La comparación posterior de la estimación
con el sensor mostró un exceso de fuerza en las mesetas. El perfil actual
conserva las distancias y ajusta las magnitudes usando esa imagen:

| Desplazamiento total | Magnitud anterior | Magnitud ajustada |
| --- | --- | --- |
| 0 a 5.5 cm | 0 N | 0 N |
| 20 cm | 7 N | 4.9 N |
| 40 cm | 17 N | 10.6 N |
| 60 cm | 35 N | 21.9 N |

`calibration.distance: [0.0, 0.055, 0.2, 0.4, 0.6]` y
`calibration.force: [0.0, 0.0, 4.9, 10.6, 21.9]` definen la nueva relación.
El umbral de 5.5 cm es el centro de los 5–6 cm de holgura observados. Se puede
ajustar en el YAML; no se restan otros 5.5 cm a los puntos de 20/40/60 cm.
La interpolación es lineal por tramos, continua y monótona: por ejemplo,
a 30 cm da 7.75 N y a 50 cm da 16.25 N, antes de aplicar signo y rotación.

El ajuste es **visual y provisional**, no una identificación a partir de datos
crudos de pose y fuerza. Se leyeron aproximadamente estas mesetas de la imagen:

| Estimación Z anterior (N) | Valor absoluto Z del sensor (N) |
| --- | --- |
| 6.5 | 4.75 |
| 8.2 | 5.6 |
| 9.4 | 6.2 |
| 11.8 | 7.5 |
| 11.9 | 7.6 |
| 13.6 | 8.7 |
| 16.0 | 10.2 |

Suponiendo que la curva anterior estaba activa y el jalado era principalmente
axial en Z, se invirtió esa curva para aproximar las distancias correspondientes.
Un ajuste por mínimos cuadrados de los puntos de 20/40 cm da 4.91 y 10.62 N,
redondeados a 4.9 y 10.6 N en el YAML. Las mesetas seleccionadas no identifican
el tramo a partir de 40 cm: el punto de 60 cm se redujo con la ganancia alta
aproximada (10.62/17), dando 21.9 N. No es una nueva medida a 60 cm.
Con estas hipótesis, la antigua meseta de unos 16 N pasa a unos 10.0 N.

La captura no muestra el desplazamiento ni la tara del sensor al iniciar.
La corrección usa sus magnitudes visibles sin inventar una tara desconocida;
por ello no garantiza que coincida con una medida del sensor ya tarada.
Para comparar signos y esfuerzo incremental, graficar el sensor **sin absoluto**
y restarle su lectura al iniciar: `Fz_sensor(t)-Fz_sensor(t_inicio)`, en una
prueba con orientación estable. Los topics originales del sensor no se taran
ni se modifican desde esta acción. Si cambia la orientación, comparar las
referencias después de transformar las fuerzas a unos mismos ejes.

Para `d = contacto_actual-contacto_inicial`, el modelo interno calcula
`F_mundo = -F_tabla(norm(d))*d/norm(d)`; con `d=0` la fuerza es cero.
Se calcula el momento en el contacto, se transforma el wrench completo al
origen y ejes de `ee_base_link`, y se multiplican sus seis componentes por
`wrench_sign`. No se añaden gravedad, arrastre ni amortiguación del modelo
físico a esta curva. `anchors`, `mesh.*`, `stiffness`, `damping`,
`initial_tension`, masa, corriente y volumen no modifican esta modalidad.
`arms.*.contact_offset` y los frames se siguen utilizando.

Por defecto `calibration.extrapolate: true` prolonga la última pendiente
(56.5 N/m) más allá de 60 cm: a 80 cm daría 33.2 N. Ese tramo tampoco está
medido. Con `false` se mantiene la última fuerza (21.9 N) fuera del rango;
no significa que la red real deje de aumentar su tensión.

La curva estática no reproduce picos por aceleración o velocidad, histéresis,
roturas ni reparto entre dos pinzas. Usar la magnitud del desplazamiento en
otras direcciones supone una respuesta isótropa, que no ha sido medida.
Al volver al contacto inicial da cero y un nuevo objetivo reinicia la referencia.
Las pruebas de la acción verifican los nuevos puntos y el signo, incluido
un jalado en -Z con salida negativa y la inversión coherente de los momentos.

### Modelo físico alternativo y calibración

Una pose por sí sola no determina el wrench absoluto: hacen falta geometría,
longitudes naturales, rigidez, precarga y condiciones del agua. El YAML instalado
`config/estimate_net_wrench.yaml` conserva para `force_model: physics` un
**perfil nominal de simulación sin calibrar**, y
`model_calibrated: false` emite un aviso. Cambiar esa bandera solo silencia el
aviso; no calibra los parámetros. Cargar un YAML propio mediante `params_file`.
Los parámetros se leen al configurar el nodo lifecycle.

Se representa el parche de red agarrado mediante ramas elásticas que solo
trabajan a tracción entre el contacto y apoyos fijos. Para cada rama, con
`n = (apoyo-contacto)/L`, la tensión es
`max(0, k*(L-L0) - c*n.dot(v_contacto))` si `L >= L0`, y cero si hay holgura.
La fuerza es la suma de `tension*n`. Con `anchors_absolute: false`, las ternas
de `anchors` son offsets desde el contacto inicial, en **ejes del mundo**;
con `true`, son posiciones absolutas en `world_frame`. Los apoyos no siguen
al gripper. Se pueden configurar tantas ramas como se necesiten, con arrays
de rigidez, amortiguación y tensión inicial del mismo tamaño.

Si se omite `rest_lengths`, se calcula `L0 = L_inicial - initial_tension/k`;
si se especifica, prevalece y permite definir holgura (`L0 > L_inicial`). Para
una geometría física reproducible entre agarres, usar apoyos absolutos y
longitudes naturales conocidas. La salida sigue referida al cero de cada captura. Los offsets con precarga cero describen la
deformación respecto a cada agarre, sin inferir la carga que ya había antes.
Las rigideces son equivalentes de toda una ruta de carga por la malla en N/m:
no se puede copiar directamente `twine_modulus` en Pa. Para un hilo recto
`k=E*A/L0`, pero una malla cambia de forma y reparte esfuerzos; conviene ajustar
las ramas a desplazamientos y fuerzas medidos.

Se añaden peso sumergido `(effective_mass-water_density*displaced_volume)*gravity`
y arrastre de un cilindro equivalente mediante la misma ley de Morison por
tramo y corrección de Reynolds usadas en
`net_stonefish/include/stonefish_net/core/hydro.hpp`. `cn`, `ct`, densidad,
viscosidad y diámetro parten de los valores del escenario CIRTESUB; no se carga
su YAML automáticamente. `hydro_length` es la longitud total efectiva de hilo
expuesto que transmite arrastre a esta pinza, orientada según `hydro_axis` en
ejes del mundo. La corriente también se expresa en ejes del mundo. La velocidad
de contacto se calcula por diferencias entre muestras nuevas de TF; su ruido
afecta a amortiguación y arrastre. En modo manual (`mesh.enabled: false`) masa, volumen y longitud hidrodinámica
parten de cero; el perfil de malla las calcula automáticamente.

`contact_offset` permite situar el contacto fuera del origen del tool. El
momento en el origen del tool se calcula como `offset x fuerza`, y su rotación
desplaza ese contacto. Con offset cero el momento en el tool es cero, aunque
en `ee_base_link` puede haber momento por el brazo de palanca entre orígenes: no hay un modelo de par de torsión
de agarre ni contactos distribuidos. `gravity` usa NED por defecto; cambiar su
signo si `world_frame` usa ENU.

Es un modelo reducido inspirado en las físicas del simulador, **no ejecuta ni
reproduce el solver XPBD de la red completa**. No incluye roturas, colisiones,
chorros de propulsores, inercia/masa añadida ni evolución de la red libre. La
precisión depende de la calibración; el wrench publicado es una predicción,
no una medida de fuerza.

Se añaden pruebas C++ de elasticidad unilateral, amortiguación, empuje,
arrastre, rotación y momento, y pruebas launch con TF sintético de captura,
ambos brazos, rechazo de objetivos, cancelación, duración y pérdida de TF.
No se han ejecutado: requieren compilar primero las nuevas interfaces.

### Perfil físico nominal del escenario CIRTESUB

Con `force_model: physics`, el YAML instalado utiliza los valores numéricos de
`cirtesub_stonefish/config/cirtesub_net.yaml`, copiados como parámetros ROS
para poder funcionar en real sin instalar ni ejecutar Stonefish. Esta copia
no se sincroniza automáticamente si cambia el escenario:

- Red nominal: 5 × 3 m; `mesh.bar: 0.015` m entre nudos.
- Apertura: 90°, con diagonales de rombo de unos 21.21 × 21.21 mm.
- Hilo: diámetro 2.5 mm, densidad 1140 kg/m³, módulo de Young 1e9 Pa.
- Nudos: diámetro 6 mm y rigidez angular 0.05 N m/rad.
- Relinga perimetral: diámetro 20 mm y densidad 950 kg/m³.
- Plomos: separación 0.5 m y masa 1.10 kg por plomo. Son 11 plomos,
  **12.10 kg** en total; el comentario «unos 10 kg» del escenario es aproximado.
- Agua: 1000 kg/m³, Cn 1.2, Ct 0.01 y viscosidad cinemática 1e-6 m²/s.
- Amortiguación Kelvin–Voigt: `mesh.damping_time: 0.0001` s.

Con `mesh.enabled: true`, el nodo reconstruye los recuentos de la retícula
nominal con el mismo redondeo del simulador. Suma el volumen de hilos,
esferas de nudos, relinga y plomos (densidad del plomo 11340 kg/m³), y calcula
su masa seca y su empuje. La longitud de hilo calculada alimenta el arrastre.
El log de configuración muestra dimensiones efectivas, abertura de malla,
masa seca, masa de plomos y fracción de carga. Se excluyen masa de amarres,
roturas y fragmentos: es la red intacta nominal, no la topología dañada del
escenario (que configura diez roturas).

La rigidez de cada rama se calcula al capturar, a partir de su longitud:
se combinan en serie la deformación axial `L/(E*A)` y la flexibilidad angular
por celda `otra_diagonal²/(8*k_nudo)`, con `L/diagonal` celdas equivalentes.
`mesh.parallel_paths` multiplica los caminos que trabajan en paralelo;
por defecto es **1, una hipótesis de reducción**, no un dato del escenario.
La amortiguación de rama es `c=mesh.damping_time*k`. Este modo sustituye los
arrays manuales `stiffness` y `damping`, y los valores manuales de masa,
volumen y longitud hidrodinámica. Se conservan `initial_tension` y
`rest_lengths` para configurar la referencia.

El perfil usa los dos amarres superiores absolutos del escenario, en
`(-1.2, -3.99, -0.7)` y `(-1.2, 3.99, -0.7)` m; se incluye la separación de
1 cm de la pared del simulador. No fija apoyos inferiores, pues están libres.
**En real es necesario alinear `world_frame` con el tanque o adaptar esos
apoyos.** La precarga de los amarres (`slack: 0.9` en el simulador) no equivale
directamente a una precarga del gripper y no se aplica a sus ramas; estas
parten sin precarga, salvo que se configure explícitamente.

`mesh.load_fraction` atribuye a la pinza una fracción de masa, volumen y
longitud expuesta totales. Por defecto vale **1.0: se supone que la pinza
soporta toda la carga nominal** dentro del modelo absoluto interno. Ese peso
constante se elimina al restar la referencia inicial de la salida. Es una hipótesis inicial sobre el peso,
no un reparto calculado entre amarres y gripper ni una cota del wrench total.
Reducirla si parte de la carga sigue soportada por los amarres u otra pinza.
La corriente queda en cero porque estos parámetros de red no determinan
la corriente real del tanque. Estos supuestos permiten iniciar la estimación
con propiedades de simulación sin afirmar que el reparto de fuerza sea conocido.

La referencia de cero se renueva con cada objetivo. Con las condiciones de
captura y contacto inmóvil, fuerza y momento publicados son cero, aunque la
red tenga peso o precarga. Al volver al contacto inicial y detenerse, el
incremento vuelve a cero dentro de este modelo elástico. No estima la fuerza
absoluta previa al agarre ni realiza un tarado de un sensor real. Las pruebas
incluyen captura con peso no nulo, corriente y precarga, cambio de orientación,
incremento de tensión y momento, y una nueva referencia al cambiar de brazo.

### Frame común con los sensores Stonefish

La salida de `EstimateNetWrench`, tanto en feedback/resultado como en el topic,
usa por defecto `cirtesub/alpha_left/ee_base_link` o
`cirtesub/alpha_right/ee_base_link`. Los sensores de las escenas
`cirtesub_alpha.scn` y `cirtesub_alpha_lowpoly.scn` publican ahora esos mismos
frames en los topics `/cirtesub/sensors/alpha_{left,right}/wrench/sensed`.
En el URDF, `standard_jaws_base_link` coincide con `ee_base_link`, de modo que
sus montajes Stonefish mantienen los XYZ/RPY calibrados y cambian de nombre
sin requerir modificaciones en `stonefish_ros2`.

`arms.left.output_frame` y `arms.right.output_frame` permiten cambiar el frame
de salida; vacíos derivan los `ee_base_link` del namespace del robot. Se necesita
TF desde el tool a ese frame. Al faltar inicialmente se espera hasta el plazo
de captura; si desaparece durante la acción, se aborta como con cualquier TF
necesaria. La captura y las poses del feedback siguen usando el tool configurado
por `arms.*.tool_frame`; `arms.*.contact_offset` sigue expresado en sus ejes.
Así, cambiar el frame de salida no cambia el punto físico del agarre ni la curva.

El montaje `ee_base_link -> standard_jaws_tool` tiene desplazamiento de 4 cm en
Z y giro de -1.571 rad en Y. La acción aplica tanto ese giro como el transporte
del momento al origen de `ee_base_link`. Una fuerza lateral puede por tanto
producir un momento en la salida incluso con `contact_offset` cero.
Homogeneizar frames no elimina las diferencias de contenido: el sensor mide
la reacción total del joint y la acción estima el incremento de carga de la red.
Después de compilar, reiniciar simulación y servidor para aplicar ambos cambios.
