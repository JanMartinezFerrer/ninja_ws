# Ninja robot

Small three-wheel robot that can move in any direction, build a map of a room and drive itself to the points you choose. It works in a computer simulation and on the real robot.

![Simulated office (left) and the map the robot builds (right)](docs/images/simulation.png)

## What it can do

- **Drive by keyboard**: move the robot by hand.
- **Make a map (SLAM)**: the robot draws a map of the room while it moves.
- **Navigate**: click a point on the map and the robot goes there by itself, avoiding walls.
- **Waypoints**: click several points; the robot visits them in order and waits for your OK at each one.

Before every trip the robot does one slow full turn to look around.

## Before you start (only once)

Everything runs inside the `lyrical_docker` container. Open a terminal inside it and build:

```bash
cd ~/ninja_ws
colcon build --symlink-install
source install/setup.bash
```

Run `source install/setup.bash` in **every new terminal** you open.

## Simulation

| What you want | Command |
|---|---|
| Make a map | `ros2 launch ninja_description slam.launch.py` |
| Make a map **and** navigate | `ros2 launch ninja_description nav2.launch.py` |

Two windows open: **Gazebo** (the virtual world) and **RViz** (what the robot sees and its map). To close everything, press `Ctrl+C` in the terminal.

## Real robot

1. Plug the ESP master (small USB stick) into the computer.
2. Switch the robot on.
3. Run one of these:

| What you want | Command |
|---|---|
| Just start the robot | `ros2 launch ninja_bringup bringup.launch.py` |
| Make a map | `ros2 launch ninja_bringup slam.launch.py` |
| Make a map **and** navigate | `ros2 launch ninja_bringup nav2.launch.py` |

![Map made by the real robot](docs/images/real_robot.png)

Parts list: [docs/BOM.md](docs/BOM.md).

Firmware (only if the boards need to be programmed): see [firmware/embedded-ninja-interface/README.md](firmware/embedded-ninja-interface/README.md).

## Drive with the keyboard

In a new terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/omni_wheel_controller/cmd_vel -p stamped:=true -p use_sim_time:=true
```

On the real robot write `use_sim_time:=false`. Keep the terminal selected and use the keys shown on screen (`i` forward, `,` back, `j`/`l` turn, hold `Shift` to move sideways, `k` stop).

## Send the robot somewhere

![RViz with the Navigation 2 panel](docs/images/rviz_waypoints.png)

**One point:** in the top bar of RViz click **Nav2 Goal**, then click on the map and drag to choose where the robot should face.

**Several points (waypoints):**

1. In the **Navigation 2** panel click **Waypoint Following / NavigateThroughPoses Mode**.
2. Click **Nav2 Goal** and place each point on the map, one after another.
3. Click **Start Waypoint Following** (not *Start NavigateThroughPoses*).
4. At each point the robot stops and waits up to 10 s. To let it continue, run:

```bash
ros2 topic pub --once /input_at_waypoint/input std_msgs/msg/Empty "{}"
```

If nobody answers in 10 s, the robot skips to the next point.

To stop the robot at any moment, click **Cancel** in the panel.

## If something goes wrong

| Problem | What to do |
|---|---|
| The Navigation 2 panel says *unknown* or *inactive* | Wait 10–20 s after starting; if it does not change, close with `Ctrl+C` and start again. |
| The robot does not move with the keyboard | Check that the keyboard terminal is selected. |
| Real robot: nothing happens | Check that the robot is on and the ESP master is plugged in. |
| The robot refuses to go to a point | The point may be inside a wall or too close to one. Choose another point. |

---

# Robot Ninja (castellano)

Robot pequeño de tres ruedas que se mueve en cualquier dirección, hace un mapa de la habitación y va solo a los puntos que le digas. Funciona en una simulación por ordenador y en el robot real.

![Oficina simulada (izquierda) y el mapa que hace el robot (derecha)](docs/images/simulation.png)

## Qué hace

- **Conducir con el teclado**: mover el robot a mano.
- **Hacer un mapa (SLAM)**: el robot dibuja el mapa de la habitación mientras se mueve.
- **Navegar**: haces clic en un punto del mapa y el robot va solo, esquivando paredes.
- **Waypoints**: marcas varios puntos; el robot los visita en orden y en cada uno espera tu OK.

Antes de cada recorrido el robot da una vuelta lenta sobre sí mismo para mirar alrededor.

## Antes de empezar (solo una vez)

Todo funciona dentro del contenedor `lyrical_docker`. Abre un terminal dentro y compila:

```bash
cd ~/ninja_ws
colcon build --symlink-install
source install/setup.bash
```

Haz `source install/setup.bash` en **cada terminal nuevo** que abras.

## Simulación

| Qué quieres | Comando |
|---|---|
| Hacer un mapa | `ros2 launch ninja_description slam.launch.py` |
| Hacer un mapa **y** navegar | `ros2 launch ninja_description nav2.launch.py` |

Se abren dos ventanas: **Gazebo** (el mundo virtual) y **RViz** (lo que ve el robot y su mapa). Para cerrar todo, pulsa `Ctrl+C` en el terminal.

## Robot real

1. Conecta la ESP master (el pincho USB pequeño) al ordenador.
2. Enciende el robot.
3. Lanza uno de estos:

| Qué quieres | Comando |
|---|---|
| Solo arrancar el robot | `ros2 launch ninja_bringup bringup.launch.py` |
| Hacer un mapa | `ros2 launch ninja_bringup slam.launch.py` |
| Hacer un mapa **y** navegar | `ros2 launch ninja_bringup nav2.launch.py` |

![Mapa hecho por el robot real](docs/images/real_robot.png)

Lista de materiales: [docs/BOM.md](docs/BOM.md).

Firmware (solo si hay que programar las placas): mira [firmware/embedded-ninja-interface/README.md](firmware/embedded-ninja-interface/README.md).

## Conducir con el teclado

En un terminal nuevo:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/omni_wheel_controller/cmd_vel -p stamped:=true -p use_sim_time:=true
```

Con el robot real pon `use_sim_time:=false`. Deja ese terminal seleccionado y usa las teclas que salen en pantalla (`i` adelante, `,` atrás, `j`/`l` girar, mantén `Shift` para ir de lado, `k` parar).

## Mandar el robot a un sitio

![RViz con el panel Navigation 2](docs/images/rviz_waypoints.png)

**Un punto:** en la barra de arriba de RViz pulsa **Nav2 Goal**, haz clic en el mapa y arrastra para elegir hacia dónde mirará el robot.

**Varios puntos (waypoints):**

1. En el panel **Navigation 2** pulsa **Waypoint Following / NavigateThroughPoses Mode**.
2. Pulsa **Nav2 Goal** y pon cada punto en el mapa, uno detrás de otro.
3. Pulsa **Start Waypoint Following** (no *Start NavigateThroughPoses*).
4. En cada punto el robot se para y espera hasta 10 s. Para que siga, ejecuta:

```bash
ros2 topic pub --once /input_at_waypoint/input std_msgs/msg/Empty "{}"
```

Si nadie responde en 10 s, el robot pasa al siguiente punto.

Para parar el robot en cualquier momento, pulsa **Cancel** en el panel.

## Si algo falla

| Problema | Qué hacer |
|---|---|
| El panel Navigation 2 dice *unknown* o *inactive* | Espera 10–20 s tras arrancar; si no cambia, cierra con `Ctrl+C` y vuelve a lanzar. |
| El robot no se mueve con el teclado | Comprueba que el terminal del teclado está seleccionado. |
| Robot real: no pasa nada | Comprueba que el robot está encendido y la ESP master conectada. |
| El robot no quiere ir a un punto | Puede estar dentro de una pared o muy cerca. Elige otro punto. |
