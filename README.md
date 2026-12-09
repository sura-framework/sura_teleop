# sura_teleop

## Girona500 Bravo simulation

Run `ros2 launch sura_teleop teleop.launch.py robot_namespace:=girona500` for two
Bravo arms. Add `description_profile:=single_bravo` for the UJI single-arm robot.

- Press L3 to enter arm mode. RB + B selects joint mode and RB + D-pad left/right
  activates the chosen arm.
- RB + A selects trajectory mode. Select the arm with RB + D-pad and send
  trajectories through its joint trajectory controller. LT/RT drive the selected
  Bravo gripper in joint and trajectory modes.
- RB + Y toggles task priority. Use RB/LB + D-pad left/right/down to select or
  disable the corresponding arm or base pose. X and B toggle the left and right
  nominal tasks. LT/RT drive the selected arm's gripper.
- The single-arm profile uses the left-arm controls and keeps the base controls.
- With a Cartesian controller configured, RB + X selects Cartesian mode and
  RB + D-pad left/right activates it for the chosen arm.

In joint mode and with a TP nominal task selected, the Girona500 profiles use the
ROS 1 Girona500 layout (intervention_cirtesu): left stick X/Y drives joints 1–2,
right stick Y/X drives joints 3–4, and LB + left stick Y/X drives joints 5–6
(joints 1–2 stop while LB is held). Signs and speeds follow `joint_scales`.
LB + right stick commands roll/pitch in AUV mode
and when a TP pose is selected. LB + D-pad still disables TP pose tasks.

The `arms.left` and `arms.right` parameters define the controllers and topics
for each arm. Set `arms.right.enabled` to false for a single arm. The
`joint_axes` and `joint_scales` arrays follow the forward velocity controller's
joint order, which the TP nominal task's `joint_names` must match. Their length
sets the number of manual joints. A non-empty `joint_modifiers` array supplies
one `none` or `lb` per joint. Holding LB gives `lb` bindings priority over
`none` bindings on the same axis. With `joint_modifiers` omitted or empty,
all joints use one group by default. `joints_per_group` splits that order into
up to three D-pad groups.
`gripper_scale` multiplies RT minus LT. Set the Cartesian controller's `name` to
an empty string when the arm has no Cartesian velocity controller. When both
arms lack a Cartesian controller, RB + X leaves the current mode active. Parameters
without generic overrides use the corresponding CIRTESUB Alpha defaults and
legacy overrides.

## Task priority en modo ARM

L3 selecciona ARM y R3 selecciona AUV. En ARM, RB + Y alterna task priority.
Al entrar se configura el controlador si hace falta y se activan `body_force`,
`depth_hold` y `body_velocity`. Se desactivan los controladores manuales de los
brazos, `stabilize` y `position_hold`. Las tareas adicionales de task priority
conservan su estado; las tres tareas de pose seleccionables y las dos nominales
empiezan apagadas.
La tarea `stabilize` de task priority se habilita al entrar y permanece activa
independientemente de `base_pose`; es distinta del controlador AUV `stabilize`.
También se llama a `depth_hold/enable_roll_pitch`. Este permiso permanece
habilitado al salir del modo; los controladores recuperan su estado anterior.

Mientras task priority está activo:

| Cruceta | RB: activar o seleccionar | LB: desactivar |
|---|---|---|
| Izquierda | `left_pose` | `left_pose` |
| Derecha | `right_pose` | `right_pose` |
| Abajo | `base_pose` | `base_pose` |

Las combinaciones se detectan por pulsación y las tareas pueden coexistir.
RB + cruceta selecciona el tópico de feedforward; si la tarea ya está habilitada,
no se vuelve a llamar al servicio de activación. LB + cruceta solamente desactiva
la tarea correspondiente, sin seleccionar otra. Si se apaga la seleccionada,
el mando queda sin destino hasta otra selección con RB + cruceta. Pulsar RB y LB
simultáneamente no realiza ninguna de estas acciones. Cambiar de tarea envía cero
a la anterior, que conserva su objetivo.

Con una tarea de pose seleccionada, sin LB se envían XYZ y yaw con el mapeo AUV
configurado. Con LB se envían roll y pitch. El pitch está invertido para las
tareas izquierda y derecha. La base conserva su signo. Las velocidades de task
priority se multiplican por `feedforward_linear_gain` y
`feedforward_angular_gain`, ambos `0.2` por defecto
(20 % de las velocidades del mapeo AUV). Estos parámetros pertenecen a
`task_priority_controller` y se configuran al iniciar el nodo. Las velocidades
del modo AUV conservan sus escalas. La referencia por defecto es
`cirtesub/base_link`. Para las tareas de pose, teleop publica solo feedforward,
no objetivos.

Con la base seleccionada, XYZ/yaw se publican en `base_pose/feedforward` y
roll/pitch en `stabilize/feedforward`, bajo el prefijo configurado de tareas.
RB/LB + cruceta abajo habilita/deshabilita solamente `base_pose` (XYZ/yaw).
La tarea `stabilize` conserva su objetivo con velocidad cero cuando no se manda
roll/pitch, al seleccionar un brazo o al deshabilitar la base. Ambos mensajes
se ponen a cero al perder el mando o la pose y durante cambios de selección.
El ID de estabilización se configura mediante `stabilize_task_id` (`stabilize`).

La estabilización comienza con roll/pitch bloqueados a cero. RB + cruceta arriba
alterna el permiso usando los servicios `stabilize/enable_roll_pitch` y
`stabilize/disable_roll_pitch`, bajo el prefijo de tareas. Deshabilitar el permiso
mantiene la tarea activa y nivela la base. Habilitarlo permite el feedforward;
al soltar el mando se captura la inclinación medida y se mantiene. Cambiar yaw
conserva esa referencia. El feedforward de estabilización caduca a los 0,5 s.

## Nominales en task priority

X solo alterna `left_arm_nominal`; B solo alterna `right_arm_nominal`. Ambas
pueden coexistir y los sticks controlan la última activada. Se conservan las
tareas de pose y las prioridades superiores, que pueden limitar el movimiento.
Las combinaciones con RB/LB mantienen su función anterior.

Al entrar en task priority se recuperan nombres y objetivos de la configuración
del controlador. Cada activación envía una sola vez la postura nominal precargada
con velocidades cero y espera su confirmación en el estado de la tarea antes de
habilitarla y seleccionar su gripper. Sin mover los sticks no se repite el setpoint.
Se usa `parameters_service`, o el servicio `get_parameters` del nodo del controlador
deducido del manager Alpha.

Las articulaciones usan el mismo mapeo y las mismas escalas que el modo joint manual.
Si se mueve cualquier eje, el teleop envía las posiciones actuales y las
velocidades en un `sensor_msgs/JointState` al tópico `<nominal>/joint_command`.
Durante el movimiento se publica una vez por ciclo del temporizador (`rate`,
20 Hz por defecto), incluso con el stick fijo; recibir más mensajes del joystick
no aumenta esa frecuencia. Al soltar todos los ejes se envía una única orden con
las posiciones alcanzadas y velocidades cero. Después se conserva ese
objetivo sin publicar más setpoints hasta volver a mover los ejes o reactivar la
tarea. Las paradas por cambio de tarea o modo son inmediatas y no se repiten en
reposo; tampoco se envían setpoints a las otras nominales en reposo.
Los datos articulares se buscan por nombre en `joint_states_topic`
(`/sura/alpha/joint_states` en los perfiles CIRTESUB, adaptado al namespace).
Se conserva la última muestra de cada brazo por separado: los mensajes de
propulsores o del otro brazo no sustituyen sus medidas ni renuevan su antigüedad.
Si una muestra contiene joints de ese brazo pero está incompleta o tiene valores
inválidos, se bloquea el mando hasta recibir una muestra válida de ese brazo.
Datos ausentes, inválidos o antiguos detienen las velocidades y el gripper.
El teleop muestra un aviso limitado a uno cada dos segundos si faltan posiciones
válidas para la nominal seleccionada, indicando el tópico de entrada.
Al detener se usan posiciones medidas válidas; si no están disponibles, se
conserva la última referencia válida enviada y se ponen las velocidades a cero.
La tarea también borra el feedforward si no recibe comandos durante 0,5 s.

Seleccionar una pose detiene las velocidades nominales sin deshabilitar sus
tareas. Deshabilitar la nominal seleccionada deja el mando sin destino y apaga
su gripper. Los controladores forward velocity B–E permanecen inactivos.

## Grippers, salida y parámetros

La tarea seleccionada también determina el gripper: `left_pose` y
`left_arm_nominal` usan `alpha_left_gripper_velocity_controller`; `right_pose` y
`right_arm_nominal` usan `alpha_right_gripper_velocity_controller`. El controlador del gripper contrario
se desactiva y los grippers de posición se mantienen apagados. Task priority
controla las articulaciones B–E y el gripper usa A, por lo que pueden coexistir.
Al entrar, las poses siguen apagadas y no hay gripper seleccionado; se activa el
correspondiente al elegir un brazo con RB + cruceta. Seleccionar la base o apagar
la tarea seleccionada deja ambos grippers desactivados, sin seleccionar otro brazo.

RT manda velocidad positiva y LT negativa: `(RT - LT) * scale`. Se reutilizan
`scales.alpha_left_axis_a_velocity` y `scales.alpha_right_axis_a_velocity`
(`0.01` por defecto), sin aplicarles las ganancias del feedforward de pose.
Los gatillos controlan el gripper también mientras se mantiene LB para roll/pitch.
Al soltar ambos, presionarlos por igual, cambiar de tarea, perder el mando o su
pose, recibir gatillos inválidos o salir de task priority se envía velocidad cero.
La selección se confirma después de verificar el cambio del controlador de
gripper. Si falla, se intenta conservar la selección y el gripper anteriores;
si no se puede verificar esa restauración, se limpia la selección y se manda cero.

Pérdida de mensajes válidos del mando durante `joy_timeout` (0,5 s por defecto),
pérdida de la pose actual o cambio de tarea envían cero. La propia tarea decide
si actualiza el objetivo mediante `auto_update_target_pose` y su umbral de norma.

Pasar a AUV, pulsar otra vez RB + Y o elegir otro modo del brazo apaga task priority
y restaura el estado anterior de los controladores AUV. Los brazos y ambos grippers quedan sin
controlador hasta seleccionarlo. Una salida durante la activación queda pendiente.
Los servicios se verifican tras cada cambio; un fallo de entrada intenta restaurar
ambos managers y un fallo de restauración se comunica en el log.

Los perfiles CIRTESUB real y sim incluyen los parámetros bajo
`task_priority_controller`: nombre, prefijo de tópicos, servicio de habilitación,
frames mundo/comando, listas de tareas y frames en orden izquierda/derecha/base,
ID de la tarea de estabilización, timeout del mando y ganancias lineal/angular
de feedforward. El servicio predeterminado `/set_task_enabled` coincide con
el servicio global actual del controlador; puede configurarse si se remapea.
