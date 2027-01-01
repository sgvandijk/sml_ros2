# sml_ros2_panel

A panel for [Lichtblick](https://github.com/lichtblick-suite/lichtblick)
and [Foxglove](https://foxglove.dev) that shows sml_ros2 state machines,
live or from a recording.

![The panel following a delivery robot](https://raw.githubusercontent.com/sgvandijk/sml_ros2/main/doc/panel.png)

- **Focus** shows the active states, how each was entered and how long
  ago, and where it can go next. A narrow panel lists the neighbouring
  states in the rows instead of drawing them.
- **Whole machine** shows every state. **Follow the active state** zooms
  in and moves along with the machine.

The panel's settings hold the duration of the animation. Set it to 0 to
turn animation off.

Green states are active. Orange shows how they were entered. In the
whole machine, transitions that several states share are named in blue
instead of drawn as lines, which keeps the drawing readable.

## Install

For the desktop app, with Node.js 24 installed:

```sh
./install.sh             # Lichtblick
./install.sh foxglove    # Foxglove
```

Restart the app, and add the **State Machine** panel to your layout. Run
the script again to update.

For Lichtblick in the browser, or without Node.js, download the `.foxe`
file from the [releases](https://github.com/sgvandijk/sml_ros2/releases)
and drag it into the app. Every CI run also has it, as the artifact
`sml_ros2_panel`.

The panel works in Lichtblick 1.32 and in Foxglove.

## Use

Call `sml_ros2::enable_inspection(machine_, *this)` in your node. The
panel finds the machine by itself. With several machines, choose one at
the top left. To see more than one, add the panel once for each.

The panel stays with its machine when others appear, and picks it up
again after its node restarts. While the node is stopped, a live
connection keeps showing the last state: the bridge does not tell that
the node is gone.

If a node has several machines, pass each a name as the last argument of
`enable_inspection`.

- **Live:** run `ros2 launch foxglove_bridge foxglove_bridge_launch.xml`
  and connect to `ws://localhost:8765`.
- **From a recording:** record the topics `~/state_machine/state` and
  `~/state_machine/diagram` of your node. Both are latched, so a recording that starts late still has
  the diagram and the current states.

## Develop

`npm test` runs the tests, `npm run check` checks types and formatting,
and `npm run format` fixes the formatting.

The panel includes [ELK](https://github.com/kieler/elkjs) for the layout
of the whole machine, under the Eclipse Public License 2.0.
