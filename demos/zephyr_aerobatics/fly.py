#!/usr/bin/env python3
"""
Fly the Zephyr aerobatics demo: start Gazebo and one ArduPlane SITL per
aircraft, take off, line up, and fly aerobatic figures with ArduPilot's
plane_aerobatics.lua.

  fly.py                     LiftDrag and AdvancedLiftDrag side by side
  fly.py --world advanced    the AdvancedLiftDrag Zephyr alone
  fly.py --gui               the same, watched in Gazebo at real time

Needs ArduPilot with ArduPlane built for SITL (./waf configure --board sitl
&& ./waf plane), found with --ardupilot or $ARDUPILOT_HOME, pymavlink, and the
plugins of this repository on GZ_SIM_SYSTEM_PLUGIN_PATH. compare.py plots the
logs it writes to --out.
"""
import argparse
import csv
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
APPLET = "libraries/AP_Scripting/applets/Aerobatics/FixedWing"

# World origin, the home of every aircraft: ArduPilot adds the position in the
# world that the plugin sends. This is on the runway of CMAC.
LAT, LON, ALT = -35.363261, 149.165230, 584
RUNWAY = math.radians(353.9)
WORLDS = {  # world file, and per aircraft its name and its lane, m to the right
    "comparison": (
        "zephyr_lift_drag_comparison.sdf",
        (("classic", -4.0), ("advanced", 4.0))),
    "advanced": (
        "zephyr_advanced_lift_drag_runway.sdf", (("advanced", 0.0),)),
    "classic": ("zephyr_cmac.sdf", (("classic", 0.0),)),
}
NAMES = {"classic": "ardupilot", "advanced": "advanced_lift_drag"}
COLORS = {"classic": (0.85, 0.35, 0.19), "advanced": (0.09, 0.37, 0.65)}

# The show: figures of plane_aerobatics.lua, by their number in its table,
# with their arguments. The Zephyr has no rudder: rolls are fast, so that the
# nose does not drop on the way, and there is no knife edge.
FIGURES = [  # name, number, arguments, m forward, reverses, m up
    ("Roll", 7, (32, 1), 32, False, 0),
    ("Loop", 2, (18, 0, 1), 0, False, 0),
    ("Half Cuban eight", 9, (18,), 0, True, 0),
    ("Inverted flight", 13, (80, 180), 80, False, 0),
    ("Humpty bump", 12, (8, 20), 0, True, 0),
    ("Immelmann", 6, (18,), 0, True, 36),
    ("Split-S", 16, (18,), 0, True, -36),
    ("Two tight loops", 2, (4, 0, 2), 0, False, 0),
]
# The show, from the aircraft's home, m along the runway and to its right: in
# front of the pilots' box, beyond the runway and never over the pilots.
START, SHOW_LINE = -190.0, -90.0
WAYPOINT, NAV_SCRIPT_TIME = 16, 42702  # mission commands
SPEED = 16.0
QUIET = (
    "EKF3", "Baro", "GPS", "Airspeed", "failsafe", "Field", "Autoland",
    "Set airspeed", "waypoint", "Initialising", "Ready", "armed", "Mission:", "Flight plan", "items are",
)


def family(pid):
    """Return a process and all its descendants."""
    listing = subprocess.run(["ps", "-eo", "pid=,ppid="], check=True,
                             capture_output=True, text=True).stdout
    children = {}
    for line in listing.splitlines():
        child, parent = map(int, line.split())
        children.setdefault(parent, []).append(child)
    found = [pid]
    for each in found:  # grows as it goes
        found += children.get(each, [])
    return found


def stop(process):
    """
    Stop a process and all it started. A Gazebo server left behind keeps
    answering ArduPilot on its port, beside the next one.
    """
    left = family(process.pid)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        for pid in left:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        for _ in range(40):
            process.poll()  # reaps it
            left = [pid for pid in left if os.path.exists(f"/proc/{pid}")]
            if not left:
                return
            time.sleep(0.1)


def to_runway(east, north):
    """Turn a position of the world into m along the runway and to its right."""
    return (east * math.sin(RUNWAY) + north * math.cos(RUNWAY),
            east * math.cos(RUNWAY) - north * math.sin(RUNWAY))


def from_runway(along, right):
    """Turn m along the runway and to its right into m east and north."""
    return (along * math.sin(RUNWAY) + right * math.cos(RUNWAY),
            along * math.cos(RUNWAY) - right * math.sin(RUNWAY))


def plan(height):
    """
    Return the mission, (command, parameters, m along the runway, m up) items,
    and where to look to see each figure: its item, m along and m up.

    The aircraft line up in the direction of the runway, then fly each figure
    between straight legs, on which the autopilot lines them up again.
    """
    along, way = START, 1
    items = [(WAYPOINT, (0, 0, 0, 0), 0, 0)]
    items += [(WAYPOINT, (0, 0, 0, 0), along - d, height)
              for d in (450, 200, 0)]
    starts = []
    for _, number, figure_args, length, reverses, climb in FIGURES:
        # Seen from the side, a figure is mostly above its start
        middle = height + (climb / 2 if climb < 0 else 14)
        starts.append((len(items), along + 8 * way, middle))
        items.append((NAV_SCRIPT_TIME,
                      (number, 40, *figure_args, 0, 0, 0)[:6], 0, 0))
        along += way * length
        height += climb
        way = -way if reverses else way
        items += [(WAYPOINT, (0, 0, 0, 0), along + way * d, height)
                  for d in (80, 260)]
        along += way * 260
    items.append((WAYPOINT, (0, 0, 0, 0), along + way * 1500, height))
    return items, starts


class Aircraft:
    """One ArduPlane SITL and the MAVLink link to it."""

    def __init__(self, name, lane, instance, args):
        self.name, self.lane, self.sysid = name, lane, instance + 1
        self.others = []
        self.rc = [1500, 1500, 1100, 1500]
        self.time, self.height, self.along, self.speed = 0.0, 0.0, 0.0, 0.0
        self.item, self.velocity_along, self.armed = 0, 0.0, False
        self.texts, self.errors = [], []
        self.dir = os.path.join(args.out, name)
        shutil.rmtree(self.dir, ignore_errors=True)
        scripts = os.path.join(self.dir, "scripts")
        os.makedirs(scripts)
        applet = os.path.join(args.ardupilot, APPLET, "plane_aerobatics.lua")
        shutil.copy(applet, scripts)
        shutil.copytree(
            os.path.join(args.ardupilot, "libraries/AP_Scripting/modules"),
            os.path.join(scripts, "modules"))
        self.add_mavlink_module(args.ardupilot,
                                os.path.join(scripts, "modules"))
        self.param_files = [
            os.path.join(args.ardupilot,
                         "Tools/autotest/default_params/gazebo-zephyr.parm"),
            os.path.join(REPO, "config/zephyr-aerobatics.parm"),
        ]
        if name == "advanced" and args.tune == "own":
            self.param_files.append(
                os.path.join(REPO, "config/zephyr-aerobatics-advanced.parm"))
        self.param_files += args.param_file
        port = 14600 + 10 * instance
        with open(os.path.join(self.dir, "sitl.log"), "w",
                  encoding="utf-8") as log:
            self.process = subprocess.Popen(
                [os.path.join(args.ardupilot, "build/sitl/bin/arduplane"),
                 "--model", "JSON", "--instance", str(instance),
                 "--sysid", str(self.sysid), "--wipe",
                 "--speedup", str(args.speedup),
                 "--home", f"{LAT},{LON},{ALT},0",
                 "--serial0", f"udpclient:127.0.0.1:{port}",
                 "--defaults", ",".join(self.param_files)],
                cwd=self.dir, stdout=log, stderr=log, start_new_session=True)
        self.link = mavutil.mavlink_connection(
            f"udpin:127.0.0.1:{port}", source_system=255)

    @staticmethod
    def add_mavlink_module(ardupilot, modules):
        """
        Give the script what its dual aircraft mode needs to read the other
        aircraft's messages. ArduPilot ships only some messages, without
        NAMED_VALUE_FLOAT, and under MAVLink/, not where the script looks.
        """
        mavlink = os.path.join(ardupilot, "modules/mavlink")
        subprocess.run(
            [sys.executable, "-m", "pymavlink.tools.mavgen", "--lang", "Lua",
             "--wire-protocol", "2.0",
             "--out", os.path.join(modules, "MAVLink"),
             os.path.join(mavlink, "message_definitions/v1.0/common.xml")],
            env={**os.environ, "PYTHONPATH": mavlink}, check=True,
            stdout=subprocess.DEVNULL)
        with open(os.path.join(modules, "mavlink_msgs.lua"), "w",
                  encoding="utf-8") as shim:
            shim.write('return require("MAVLink/mavlink_msgs")\n')

    def connect(self):
        """Wait for ArduPilot and ask for the telemetry used here."""
        if self.link.wait_heartbeat(timeout=60) is None:
            raise RuntimeError(f"{self.name}: no heartbeat, see {self.dir}")
        self.link.target_system, self.link.target_component = self.sysid, 1
        self.link.mav.request_data_stream_send(
            self.sysid, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    def receive(self):
        """Handle the messages waiting."""
        while True:
            msg = self.link.recv_match(blocking=False)
            if msg is None:
                return
            kind = msg.get_type()
            if kind == "STATUSTEXT":
                self.texts.append(msg.text)
                if not any(word in msg.text for word in QUIET):
                    print(f"{self.time:8.2f} {self.name}: {msg.text}",
                          flush=True)
            elif kind == "HEARTBEAT" and msg.get_srcComponent() == 1:
                self.armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif kind == "MISSION_CURRENT":
                self.item = msg.seq
            elif kind == "LOCAL_POSITION_NED":
                self.time = msg.time_boot_ms / 1000.0
                self.along, self.height = to_runway(msg.y, msg.x)[0], -msg.z
                self.velocity_along = to_runway(msg.vy, msg.vx)[0]
            elif kind == "NAMED_VALUE_FLOAT" and msg.name == "PERR":
                self.errors.append(msg.value)
            elif kind == "NAMED_VALUE_FLOAT" and msg.name == "PATHT":
                # The aerobatics script keeps two aircraft in sync with it
                for other in self.others:
                    other.link.write(msg.get_msgbuf())

    def send_rc(self):
        """Send the sticks."""
        self.link.mav.rc_channels_override_send(
            self.sysid, 1, *self.rc, *([0] * 14))

    def set_mode(self, name):
        """Change flight mode."""
        self.link.set_mode(self.link.mode_mapping()[name])

    def set_script_params(self):
        """
        Set the AEROM_ parameters and restart the script to use them. They do
        not exist until the script has run once, too late for --defaults.
        """
        for path in self.param_files:
            with open(path, encoding="utf-8") as params:
                for line in params:
                    if line.startswith("AEROM_"):
                        name, value = line.split()[:2]
                        self.link.param_set_send(name, float(value))
        self.link.mav.command_long_send(
            self.sysid, 1, 42701, 0, 3, 0, 0, 0, 0, 0, 0)  # SCRIPTING, restart

    def send_mission(self, items):
        """Send the mission of plan() in this aircraft's lane."""
        self.link.mav.mission_count_send(self.sysid, 1, len(items))
        while True:
            msg = self.link.recv_match(
                type=["MISSION_REQUEST", "MISSION_REQUEST_INT",
                      "MISSION_ACK"], blocking=True, timeout=10)
            if msg is None:
                raise RuntimeError(f"{self.name}: mission not accepted")
            if msg.get_type() == "MISSION_ACK":
                if msg.type != 0:
                    raise RuntimeError(f"{self.name}: mission error {msg}")
                return
            command, params, along, alt = items[msg.seq]
            # NAV_SCRIPT_TIME has its third and fourth arguments in x and y
            x, y = 0, 0
            if command == WAYPOINT:
                east, north = from_runway(along, SHOW_LINE + self.lane)
                x = int((LAT + north / 110940.0) * 1e7)
                y = int((LON + east / (111412.84 * math.cos(
                    math.radians(LAT)))) * 1e7)
            elif len(params) > 4:
                x, y = int(params[4]), int(params[5])
            self.link.mav.mission_item_int_send(
                self.sysid, 1, msg.seq, 3, command, 0, 1,
                *params[:4], x, y, alt)

    def finished(self):
        """Whether every figure has ended, well or not."""
        done = [t for t in self.texts if t.startswith("Finishing")]
        return len(done) >= len(FIGURES)


def gz_service(name, request, message):
    """Call a service of Gazebo, without waiting for it."""
    subprocess.Popen(
        ["gz", "service", "-s", name, "--reqtype", f"gz.msgs.{message}",
         "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
         "--req", request],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def record_poses(stream, names, path, trails):
    """
    Write the world poses of the aircraft to a CSV file. One Gazebo message
    has them all at the same time, which the two ArduPilot logs do not.
    Adds the positions to trails too, a list per aircraft.
    """
    with open(path, "w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(
            ["time", "name", "x", "y", "z", "qw", "qx", "qy", "qz"])
        for line in stream:
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue
            stamp = msg["header"]["stamp"]
            now = int(stamp.get("sec", 0)) + stamp.get("nsec", 0) * 1e-9
            for pose in msg["pose"]:
                if pose.get("name") not in names:
                    continue
                p, q = pose["position"], pose["orientation"]
                trails[pose["name"]].append(
                    tuple(round(p.get(k, 0), 2) for k in "xyz"))
                writer.writerow(
                    [f"{now:.3f}", pose["name"]]
                    + [f"{p.get(k, 0):.4f}" for k in "xyz"]
                    + [f"{q.get(k, 0):.6f}" for k in "wxyz"])


class Demo:
    """Gazebo and its aircraft."""

    def __init__(self, args):
        world, aircraft = WORLDS[args.world]
        os.makedirs(args.out, exist_ok=True)
        env = dict(os.environ)
        paths = [os.path.join(REPO, "models"), os.path.join(REPO, "worlds")]
        if env.get("GZ_SIM_RESOURCE_PATH"):
            paths.append(env["GZ_SIM_RESOURCE_PATH"])
        env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(paths)
        command = ["gz", "sim", "-r", "-v3"]
        if not args.gui:
            command.append("-s")
        elif args.view == "pilot":
            command += ["--gui-config",
                        os.path.join(REPO, "config", "pilot_view.config")]
            # PilotView is built beside the other plugins
            env["GZ_GUI_PLUGIN_PATH"] = os.pathsep.join(filter(None, [
                env.get("GZ_SIM_SYSTEM_PLUGIN_PATH"),
                env.get("GZ_GUI_PLUGIN_PATH")]))
        command += [*args.gz_arg, os.path.join(REPO, "worlds", world)]
        with open(os.path.join(args.out, "gz.log"), "w",
                  encoding="utf-8") as log:
            self.gazebo = subprocess.Popen(
                command, env=env, stdout=log, stderr=log,
                start_new_session=True)
        self.aircraft, self.recorder = [], None
        self.side_view = args.gui and args.view == "side"
        self.trail = args.gui and (args.trails or args.view == "side")
        self.starts, self.view = [], None
        self.world = world[:-len(".sdf")]
        self.pace = args.speedup if args.gui else None
        self.trails, self.pieces = {}, 0
        try:
            for i, (name, lane) in enumerate(aircraft):
                self.aircraft.append(Aircraft(name, lane, i, args))
            for a in self.aircraft:
                a.others = [b for b in self.aircraft if b is not a]
                a.connect()
            topic = f"/world/{self.world}/dynamic_pose/info"
            self.recorder = subprocess.Popen(
                ["gz", "topic", "-e", "--json-output", "-t", topic],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                start_new_session=True)
            names = [name for name, _ in aircraft]
            if len(names) == 1:  # not renamed by its world
                names = [f"zephyr_with_{NAMES[names[0]]}"]
            self.trails = {name: [] for name in names}
            threading.Thread(
                target=record_poses, daemon=True,
                args=(self.recorder.stdout, names,
                      os.path.join(args.out, "poses.csv"),
                      self.trails)).start()
        except BaseException:
            self.stop()
            raise

    def wait(self, seconds, until=None, abreast=False):
        """Run for some simulated seconds, or until a condition."""
        clock = self.aircraft[0]
        start, last_rc, last_check = clock.time, 0.0, 0.0
        while clock.time - start < seconds:
            for a in self.aircraft:
                a.receive()
                if a.process.poll() is not None:
                    raise RuntimeError(f"{a.name}: SITL exited, see {a.dir}")
            if time.time() - last_rc > 0.01:
                last_rc = time.time()
                for a in self.aircraft:
                    a.send_rc()
            if until and all(until(a) for a in self.aircraft):
                return True
            if abreast and clock.time - last_check > 0.5:
                last_check = clock.time
                self.stay_abreast()
                if self.side_view:
                    self.move_camera()
                if self.trail:
                    self.draw_trails()
            time.sleep(0.001)
        return until is None

    def stay_abreast(self):
        """
        Slow down the aircraft that is ahead, between figures. The script
        keeps the aircraft in sync only during a figure.
        """
        if len(self.aircraft) != 2:
            return
        a, b = self.aircraft
        ahead = 0.0
        if a.item == b.item:
            ahead = b.along - a.along
            if a.velocity_along > 0:
                ahead = -ahead
        elif abs(a.item - b.item) == 1:
            ahead = math.copysign(20.0, a.item - b.item)
        for aircraft, lead in ((a, ahead), (b, -ahead)):
            slower = min(max(0.4 * lead, 0.0), 3.0)
            speed = SPEED - slower
            if abs(speed - aircraft.speed) > 0.05:
                aircraft.speed = speed
                aircraft.link.mav.command_long_send(
                    aircraft.sysid, 1, 178, 0, 0, speed, -1, 0, 0, 0, 0)

    def move_camera(self):
        """
        Watch each figure from the side: move the camera of the Gazebo window
        to it while the aircraft are on the leg before.
        """
        item = self.aircraft[0].item
        # Looking to the right of the runway
        turn = (math.pi * 2 - RUNWAY) / 2
        for start, along, up in self.starts:
            if item == start - 1 and self.view != start:
                self.view = start
                x, y = from_runway(along, SHOW_LINE - 36)
                gz_service(
                    "/gui/move_to/pose",
                    f"pose: {{position: {{x: {x}, y: {y}, z: {up}}}, "
                    f"orientation: {{z: {math.sin(turn)}, "
                    f"w: {math.cos(turn)}}}}}", "GUICamera")

    def draw_trails(self):
        """Draw the last seconds of each path in the Gazebo window."""
        markers = []
        for name, trail in self.trails.items():
            # The last point starts the next piece
            count = len(trail)
            points = trail[max(0, count - 60):count]
            del trail[:count - 1]
            if len(points) < 2:
                continue
            self.pieces += 1
            r, g, b = COLORS["advanced" if "advanced" in name else "classic"]
            color = f"{{r: {r}, g: {g}, b: {b}, a: 1}}"
            markers.append(
                f'marker: {{ns: "{name}", id: {self.pieces}, '
                "action: ADD_MODIFY, type: LINE_STRIP, "
                "lifetime: {sec: 12}, scale: {x: 1, y: 1, z: 1}, "
                f"material: {{ambient: {color}, diffuse: {color}}}, "
                + ", ".join(f"point: {{x: {x}, y: {y}, z: {z}}}"
                            for x, y, z in points) + "}")
        if markers:
            gz_service("/marker_array", " ".join(markers), "Marker_V")

    def sticks(self, pitch=1500, throttle=1500):
        """Set the pitch and throttle sticks of every aircraft."""
        for a in self.aircraft:
            a.rc[1], a.rc[2] = pitch, throttle

    def set_mode(self, mode):
        """Change the flight mode of every aircraft."""
        for a in self.aircraft:
            a.set_mode(mode)

    def fly(self, height):
        """Take off, fly the figures, and print how it went."""
        mission, self.starts = plan(height)
        # Each must have finished starting, which one may do well after the other
        if not self.wait(60, lambda a: a.time > 6):
            raise RuntimeError("SITL did not start")
        if self.pace:
            # The world runs as fast as it can, and ArduPilot follows it
            gz_service(f"/world/{self.world}/set_physics",
                       f"max_step_size: 0.001, real_time_factor: {self.pace}",
                       "Physics")
        for a in self.aircraft:
            a.set_script_params()
            a.send_mission(mission)
        self.wait(20)
        # The Zephyr takes off standing on its tail
        self.sticks(throttle=1100)
        self.set_mode("ACRO")
        self.wait(1)
        # Pre-arm checks can fail for a moment: insist, and take off together
        for _ in range(20):
            for a in self.aircraft:
                if not a.armed:
                    a.link.arducopter_arm()
            if self.wait(2, lambda a: a.armed):
                break
        else:
            raise RuntimeError("not armed, see the messages above")
        self.wait(1)
        self.sticks(throttle=1900)
        if not self.wait(15, lambda a: a.height > 25):
            raise RuntimeError("no take-off")
        self.set_mode("FBWA")
        self.sticks(pitch=1900, throttle=1900)
        self.wait(20, lambda a: a.height > 0.7 * height)
        self.sticks()
        self.set_mode("AUTO")
        done = self.wait(600, Aircraft.finished, abreast=True)
        self.wait(2)
        for a in self.aircraft:
            errors = a.errors or [math.nan]
            print(f"{a.name}: path error max {max(errors):.1f} m, "
                  f"mean {sum(errors) / len(errors):.1f} m")
        return done

    def stop(self):
        """Stop every process."""
        if self.recorder:
            stop(self.recorder)
        for a in self.aircraft:
            stop(a.process)
        stop(self.gazebo)


def main():
    """Fly the demo."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--world", choices=WORLDS, default="comparison")
    parser.add_argument(
        "--ardupilot",
        default=os.environ.get("ARDUPILOT_HOME", "~/ardupilot"),
        help="ArduPilot source tree (default: $ARDUPILOT_HOME, ~/ardupilot)")
    parser.add_argument(
        "--tune", choices=("shared", "own"),
        help="gains of the AdvancedLiftDrag Zephyr: the same as the other's, "
        "to compare the plugins (default in the comparison world), or its "
        "own, to follow the figures more closely (default alone)")
    parser.add_argument(
        "--height", type=float, default=60.0, metavar="M",
        help="of the first figure (default: %(default)s, which keeps the show "
        "under the 122 m allowed at CMAC)")
    parser.add_argument("--gui", action="store_true",
                        help="open Gazebo and run at real time")
    parser.add_argument(
        "--view", choices=("pilot", "side"), default="pilot",
        help="with --gui, watch from the pilots' box as a pilot does "
        "(default), or from beside each figure, with trails")
    parser.add_argument("--trails", action="store_true",
                        help="draw the path of the aircraft in every view")
    parser.add_argument("--speedup", type=float, help="simulation speed")
    parser.add_argument("--out", default="zephyr_aerobatics_out")
    parser.add_argument("--param-file", action="append", default=[],
                        help="more ArduPilot parameters")
    parser.add_argument("--gz-arg", action="append", default=[],
                        help="more arguments for gz sim")
    args = parser.parse_args()
    args.ardupilot = os.path.abspath(os.path.expanduser(args.ardupilot))
    args.out = os.path.abspath(args.out)
    args.param_file = [os.path.abspath(p) for p in args.param_file]
    if args.tune is None:
        args.tune = "shared" if args.world == "comparison" else "own"
    if args.speedup is None:
        args.speedup = 1 if args.gui else 10

    demo = Demo(args)
    try:
        return 0 if demo.fly(args.height) else 1
    finally:
        demo.stop()


if __name__ == "__main__":
    sys.exit(main())
