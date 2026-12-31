# Zephyr aerobatics: LiftDrag and AdvancedLiftDrag side by side

Two Zephyrs fly the same aerobatic figures together, each with its own
ArduPlane SITL running ArduPilot's
[`plane_aerobatics.lua`](https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_Scripting/applets/Aerobatics/FixedWing).
They are the same aircraft with two aerodynamics plugins:

| Aircraft | Model | Wing |
|---|---|---|
| `classic`, orange | `zephyr_with_ardupilot` | five `LiftDrag` surfaces |
| `advanced`, blue | `zephyr_with_advanced_lift_drag` | one `AdvancedLiftDrag` |

## Run it

Build ArduPlane for SITL, and this repository's plugins as in the main README:

```bash
cd ~/ardupilot && ./waf configure --board sitl && ./waf plane
pip install pymavlink matplotlib numpy
```

Then, from this directory:

```bash
./fly.py --world advanced   # the new Zephyr alone
./fly.py                    # both, as fast as the computer allows
./fly.py --gui              # both, in the Gazebo window
./compare.py zephyr_aerobatics_out
```

`fly.py` starts and stops everything. It finds ArduPilot in `~/ardupilot`,
`$ARDUPILOT_HOME` or `--ardupilot`. `compare.py` prints a table and writes
`figures.png`, `speed.png` and `figures.csv`.

## The view

The show takes place at CMAC, the airfield where ArduPilot SITL starts by
default (`models/cmac_airfield`). The aircraft take off from its runway and fly
90 m beyond it, in front of the pilots and under the 122 m allowed there.

With `--gui` the demo runs at real speed and you are the pilot: you stand in the
pilots' box, follow the aircraft with your eyes, and the view zooms to keep them
about the same size. This is the `PilotView` plugin of this repository. In the
bottom right corner of the window, *Zoom* shows more or less of the sky around
the aircraft, and *Watch from the ground* frees the camera.

`--view side` moves the camera beside each figure instead, and draws the path
of each aircraft. `--trails` draws the paths in the pilot's view too.

To use it with another world or vehicle, copy `config/pilot_view.config`,
change its `<target>` and `<position>`, and:

```bash
export GZ_GUI_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH
gz sim -r --gui-config my_view.config my_world.sdf
```

By default both aircraft have the same gains, so that what differs is the
plugin. `--tune own` gives the `AdvancedLiftDrag` Zephyr its own, from
`config/zephyr-aerobatics-advanced.parm`, which follow the figures closer.
That is the default when it flies alone. The two tight loops at the end stay
at the limit of its wing: it still misses them in about one flight out of five.

## How they stay together

- Both plugins run in lock-step, so both SITLs share the simulation's time.
- The mission has a straight leg before each figure. ArduPilot lines the
  aircraft up on it, and `fly.py` slows down the one that is ahead.
- During a figure the script's own dual aircraft mode (`AEROM_OPTIONS` 4)
  keeps them in sync. `fly.py` passes its messages from one to the other.

## The new model

Around cruise, `AdvancedLiftDrag` gets the same lift, side force, moments,
damping and elevon effect as the `LiftDrag` surfaces: `zephyr_aero.py` works
the coefficients out from `zephyr_with_ardupilot`, and `--plot` shows both
models over all angles of attack. They differ in:

- **Drag**: `LiftDrag`'s is almost zero at cruise. The new model has parasitic
  and induced drag of a small flying wing (`CD0` 0.02, `eff` 0.9).
- **Stall**: the lift falls to that of a flat plate. When pushed, the wing
  stalls at a lift coefficient of about -0.75, against -2.1.
- **Flying backwards**: `LiftDrag` gives no force beyond 90 degrees of angle
  of attack.

`AdvancedLiftDrag` takes the x, y and z angular velocity of its link as roll,
pitch and yaw rates, whatever `<forward>` says. The Zephyr's wing link has its
nose along -y, so the plugin acts on a small `aero_link` turned for it.

The Zephyr has no rudder, so the figures leave out knife edge, slow rolls and
stall turns. It also drifts a few metres sideways in the loops: the script
corrects that with the rudder.
