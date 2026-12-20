import argparse
import json
import sys

# parse CLI flags before starting Isaac Sim
parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--trials", type=int, default=1)
parser.add_argument("--cubes", type=int, default=3)
parser.add_argument("--belt-speed", type=float, default=0.10)
parser.add_argument("--max-retries", type=int, default=2)
parser.add_argument("--inject-miss", type=int, default=0)
parser.add_argument("--disable-slowdown", action="store_true")
parser.add_argument("--report-json", type=str, default="")
args, _ = parser.parse_known_args()
sys.argv = sys.argv[:1]

from isaacsim import SimulationApp
app = SimulationApp({"headless": args.headless})

import numpy as np
import omni.kit.app
import omni.usd
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics, UsdShade

# enable required manipulator extensions
ext_mgr = omni.kit.app.get_app().get_extension_manager()
for ext in ("isaacsim.core.api", "isaacsim.robot.manipulators", "isaacsim.robot.manipulators.examples"):
    ext_mgr.set_extension_enabled_immediate(ext, True)
app.update()

from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.robot.manipulators.examples.franka import Franka
from isaacsim.robot.manipulators.examples.franka.controllers import PickPlaceController

# scene dimensions and thresholds (metres)
CUBE = 0.0515
BELT_TOP = 0.24
BELT_H = 0.03
BELT_W = 0.20
BELT_L = 1.52
BELT_CX = -0.14
BELT_MIN_X = BELT_CX - BELT_L / 2
BELT_MAX_X = BELT_CX + BELT_L / 2

SPAWN_X = BELT_MIN_X + 0.15
SPAWN_GAP = 0.32
PICK_X, PICK_Y = 0.40, -0.30
SLOW_X = PICK_X - 0.14
SLOW_SPEED = 0.04
STOPPER_X = 0.60
SENSOR_WIN = 0.02
OVERSHOOT_X = PICK_X + 0.05

PLACE_X, PLACE_Y = 0.40, 0.30
CUBE_Z = BELT_TOP + CUBE / 2
FPS = 60

BIN_CX, BIN_CY = -1.10, PLACE_Y
BIN_LX, BIN_WY, BIN_H, BIN_WALL = 0.46, 0.36, 0.20, 0.015
BIN_MIN_X, BIN_MAX_X = BIN_CX - BIN_LX / 2, BIN_CX + BIN_LX / 2
BIN_MIN_Y, BIN_MAX_Y = BIN_CY - BIN_WY / 2, BIN_CY + BIN_WY / 2

GRIP_EMPTY_TH = 0.015


def make_box(stage, path, size, pos, color, kinematic=False, collide=True, rot_y=0.0):
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(box.GetPrim())
    t_op = xf.AddTranslateOp()
    t_op.Set(Gf.Vec3d(*pos))
    if abs(rot_y) > 1e-6:
        xf.AddRotateYOp().Set(float(rot_y))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    prim = box.GetPrim()
    if collide:
        UsdPhysics.CollisionAPI.Apply(prim)
        if kinematic:
            UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(True)
    return prim, t_op


def set_friction(stage, prim, static=1.0, dynamic=1.0, restitution=0.0):
    mat = UsdShade.Material.Define(stage, prim.GetPath().AppendChild("PhysicsMaterial"))
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(static)
    pm.CreateDynamicFrictionAttr(dynamic)
    pm.CreateRestitutionAttr(restitution)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


# builds conveyor frame, rollers, legs, moving physics surface, and scrolling slats
class Conveyor:
    def __init__(self, stage, root, cx, cy, length, width, top_z, speed):
        UsdGeom.Xform.Define(stage, root)
        belt_z = top_z - BELT_H / 2

        prim, _ = make_box(stage, f"{root}/Belt", (length, width, BELT_H), (cx, cy, belt_z), (0.12, 0.13, 0.14), kinematic=True)
        set_friction(stage, prim)
        self._surface = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(prim)
        self._surface.CreateSurfaceVelocityEnabledAttr(True)
        self._surface.CreateSurfaceVelocityAttr(Gf.Vec3f(speed, 0.0, 0.0))

        # side rails and end rollers
        for name, s in (("RailL", 1), ("RailR", -1)):
            ry = cy + s * (width / 2 + 0.01)
            make_box(stage, f"{root}/{name}", (length + 0.02, 0.016, 0.045), (cx, ry, top_z - 0.0175), (0.62, 0.65, 0.68), collide=False)

        for name, rx in (("RollerL", cx - length / 2), ("RollerR", cx + length / 2)):
            cyl = UsdGeom.Cylinder.Define(stage, f"{root}/{name}")
            cyl.CreateAxisAttr("Y")
            cyl.CreateRadiusAttr(BELT_H / 2 + 0.002)
            cyl.CreateHeightAttr(width + 0.01)
            cyl.CreateDisplayColorAttr([Gf.Vec3f(0.55, 0.58, 0.62)])
            UsdGeom.Xformable(cyl.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(rx, cy, belt_z))

        # support legs and crossbars
        leg_h = top_z - BELT_H
        for i, dx in enumerate((-length / 2 + 0.12, 0.0, length / 2 - 0.12)):
            lx = cx + dx
            make_box(stage, f"{root}/Bar_{i}", (0.025, width + 0.02, 0.025), (lx, cy, leg_h * 0.35), (0.28, 0.30, 0.33), collide=False)
            for j, dy in enumerate((-(width / 2 + 0.01), width / 2 + 0.01)):
                make_box(stage, f"{root}/Leg_{i}_{j}", (0.03, 0.03, leg_h), (lx, cy + dy, leg_h / 2), (0.28, 0.30, 0.33), collide=False)
                make_box(stage, f"{root}/Foot_{i}_{j}", (0.05, 0.05, 0.012), (lx, cy + dy, 0.006), (0.08, 0.08, 0.09), collide=False)

        # animated surface slats
        self._slats = []
        self._min_x = cx - length / 2 + 0.01
        self._max_x = cx + length / 2 - 0.01
        self._cy = cy
        self._sz = top_z + 0.0005
        self._speed = float(speed)

        step_x = length / 16
        for i in range(16):
            sx = (cx - length / 2) + (i + 0.5) * step_x
            _, op = make_box(stage, f"{root}/Slat_{i}", (0.012, width - 0.012, 0.002), (sx, cy, self._sz), (0.24, 0.25, 0.27), collide=False)
            self._slats.append([op, sx])

    def get_speed(self):
        return self._speed

    def set_speed(self, speed):
        speed = float(speed)
        if abs(self._speed - speed) < 1e-6:
            return
        self._speed = speed
        self._surface.CreateSurfaceVelocityAttr(Gf.Vec3f(speed, 0.0, 0.0))

    def step_visuals(self, dt):
        if abs(self._speed) < 1e-6:
            return
        span = self._max_x - self._min_x
        for slat in self._slats:
            nx = slat[1] + self._speed * dt
            if nx > self._max_x:
                nx -= span
            elif nx < self._min_x:
                nx += span
            slat[1] = nx
            slat[0].Set(Gf.Vec3d(nx, self._cy, self._sz))


# visual photoelectric sensor posts and color-changing beam
class PhotoSensor:
    def __init__(self, stage, root, x, y, top_z, width, post_color):
        UsdGeom.Xform.Define(stage, root)
        for name, s in (("Emitter", 1), ("Receiver", -1)):
            make_box(stage, f"{root}/{name}", (0.022, 0.020, 0.060), (x, y + s * (width / 2 + 0.025), top_z + 0.024), post_color, collide=False)
        prim, _ = make_box(stage, f"{root}/Beam", (0.004, width + 0.03, 0.004), (x, y, top_z + 0.028), (0.1, 0.95, 0.2), collide=False)
        self._beam = UsdGeom.Cube(prim)

    def set_color(self, rgb):
        self._beam.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])


# 5-sided collection bin with angled deflector plate at Conveyor B drop-off
def make_bin(stage, root):
    UsdGeom.Xform.Define(stage, root)
    c = (0.14, 0.32, 0.52)
    walls = [
        ("Bottom", (BIN_LX, BIN_WY, BIN_WALL), (BIN_CX, BIN_CY, BIN_WALL / 2)),
        ("WallL", (BIN_WALL, BIN_WY, BIN_H), (BIN_MIN_X + BIN_WALL / 2, BIN_CY, BIN_H / 2)),
        ("WallR", (BIN_WALL, BIN_WY, BIN_H), (BIN_MAX_X - BIN_WALL / 2, BIN_CY, BIN_H / 2)),
        ("WallF", (BIN_LX, BIN_WALL, BIN_H), (BIN_CX, BIN_MIN_Y + BIN_WALL / 2, BIN_H / 2)),
        ("WallB", (BIN_LX, BIN_WALL, BIN_H), (BIN_CX, BIN_MAX_Y - BIN_WALL / 2, BIN_H / 2)),
    ]
    for name, size, pos in walls:
        prim, _ = make_box(stage, f"{root}/{name}", size, pos, c)
        set_friction(stage, prim, 1.0, 1.0, 0.0)

    baffle, _ = make_box(stage, f"{root}/Baffle", (0.012, BIN_WY - 0.02, 0.14), (BIN_MIN_X + 0.025, BIN_CY, BIN_H + 0.055), (0.45, 0.48, 0.52), rot_y=-18.0)
    set_friction(stage, baffle, 0.15, 0.15, 0.0)

    rz = BIN_H + 0.004
    rc = (0.95, 0.72, 0.08)
    make_box(stage, f"{root}/RimL", (BIN_WALL + 0.004, BIN_WY + 0.004, 0.008), (BIN_MIN_X + BIN_WALL / 2, BIN_CY, rz), rc, collide=False)
    make_box(stage, f"{root}/RimR", (BIN_WALL + 0.004, BIN_WY + 0.004, 0.008), (BIN_MAX_X - BIN_WALL / 2, BIN_CY, rz), rc, collide=False)
    make_box(stage, f"{root}/RimF", (BIN_LX + 0.004, BIN_WALL + 0.004, 0.008), (BIN_CX, BIN_MIN_Y + BIN_WALL / 2, rz), rc, collide=False)
    make_box(stage, f"{root}/RimB", (BIN_LX + 0.004, BIN_WALL + 0.004, 0.008), (BIN_CX, BIN_MAX_Y - BIN_WALL / 2, rz), rc, collide=False)


# sensor and reachability checks on Conveyor A
def detect_pick(active):
    for c in active:
        p, _ = c.get_world_pose()
        if abs(p[0] - PICK_X) <= SENSOR_WIN and abs(p[1] - PICK_Y) <= 0.05 and BELT_TOP <= p[2] <= BELT_TOP + CUBE + 0.015:
            return c, p
    return None, None


def detect_slowdown(active):
    for c in active:
        p, _ = c.get_world_pose()
        if SLOW_X <= p[0] < PICK_X - SENSOR_WIN and abs(p[1] - PICK_Y) <= 0.06 and BELT_TOP <= p[2] <= BELT_TOP + CUBE + 0.015:
            return c
    return None


def detect_overshoot(active):
    for c in active:
        p, _ = c.get_world_pose()
        if OVERSHOOT_X < p[0] <= BELT_MAX_X + 0.05 and abs(p[1] - PICK_Y) <= 0.12 and BELT_TOP - 0.02 <= p[2] <= BELT_TOP + CUBE + 0.03:
            return c, p
    return None, None


def entry_is_clear(active):
    for c in active:
        p, _ = c.get_world_pose()
        if abs(p[1] - PICK_Y) <= 0.12 and p[2] >= BELT_TOP - 0.02 and p[0] < SPAWN_X + SPAWN_GAP:
            return False
    return True


def is_reachable(pos):
    r = float(np.hypot(pos[0], pos[1]))
    on_belt = BELT_MIN_X <= pos[0] <= OVERSHOOT_X and abs(pos[1] - PICK_Y) <= 0.11 and pos[2] >= BELT_TOP - 0.02
    return on_belt and (0.25 <= r <= 0.65)


# build world, conveyors, sensors, bin, robot, and off-stage cube pool
world = World(stage_units_in_meters=1.0)
stage = omni.usd.get_context().get_stage()
UsdGeom.Xform.Define(stage, "/World")
world.scene.add_default_ground_plane()
UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(1500.0)

belt_a = Conveyor(stage, "/World/ConveyorA", BELT_CX, PICK_Y, BELT_L, BELT_W, BELT_TOP, args.belt_speed)
belt_b = Conveyor(stage, "/World/ConveyorB", BELT_CX, PLACE_Y, BELT_L, BELT_W, BELT_TOP, -args.belt_speed)

pick_sensor = PhotoSensor(stage, "/World/SensorPickA", PICK_X, PICK_Y, BELT_TOP, BELT_W, (0.95, 0.72, 0.08))
slow_sensor = PhotoSensor(stage, "/World/SensorSlowA", SLOW_X, PICK_Y, BELT_TOP, BELT_W, (0.15, 0.70, 0.85))

stopper, _ = make_box(stage, "/World/Stopper", (0.02, BELT_W, 0.03), (STOPPER_X, PICK_Y, BELT_TOP + 0.015), (0.85, 0.15, 0.15))
set_friction(stage, stopper, 0.3, 0.3)
make_bin(stage, "/World/CollectionBin")

franka = world.scene.add(Franka(prim_path="/World/Franka", name="franka"))

cubes = []
for i in range(args.cubes):
    sx = -3.0 - 0.12 * (i % 10)
    sy = -2.5 - 0.12 * (i // 10)
    c = world.scene.add(
        DynamicCuboid(
            prim_path=f"/World/Cube_{i}",
            name=f"cube_{i}",
            position=np.array([sx, sy, CUBE / 2 + 0.002]),
            scale=np.array([CUBE, CUBE, CUBE]),
            size=1.0,
            color=np.array([0.82, 0.55, 0.28]),
        )
    )
    set_friction(stage, stage.GetPrimAtPath(f"/World/Cube_{i}"))
    cubes.append(c)

world.reset()
controller = PickPlaceController(
    name="pick_place_controller",
    gripper=franka.gripper,
    robot_articulation=franka,
    end_effector_initial_height=BELT_TOP + 0.25,
    events_dt=[0.008, 0.003, 1.0, 0.1, 0.05, 0.05, 0.0025, 1.0, 0.008, 0.08],
)


def run_trial(trial_num):
    world.reset()
    controller.reset()
    world.play()

    # pre-open gripper so the first cube is not bumped
    franka.gripper.set_joint_positions(franka.gripper.joint_opened_positions)
    belt_a.set_speed(args.belt_speed)
    belt_b.set_speed(-args.belt_speed)
    pick_sensor.set_color((0.1, 0.95, 0.2))
    slow_sensor.set_color((0.1, 0.95, 0.2))

    place_pos = np.array([PLACE_X, PLACE_Y, CUBE_Z + 0.003])
    prev_pos = {c.name: None for c in cubes}
    still = {c.name: 0 for c in cubes}
    attempts = {c.name: 0 for c in cubes}

    active = []
    spawn_idx = 0
    done_cubes = set()
    times = []
    empty_grasps = 0
    transit_drops = 0
    total_retries = 0
    misses_left = args.inject_miss
    fault = None

    state = "WAIT"
    target = None
    pick_pos = None
    cycle_start = 0
    finished_at = None
    step = 0
    dt = 1.0 / FPS

    travel_s = (PICK_X - SPAWN_X) / max(args.belt_speed, 0.02)
    drop_wait_s = (PLACE_X - BELT_MIN_X) / max(args.belt_speed, 0.02) + 4.5
    max_steps = FPS * int((travel_s + 45) * len(cubes) * (args.max_retries + 1) + drop_wait_s + 60)

    # handle missed pick or mid-air drop with bounded retries
    def on_fail(reason):
        nonlocal state, target, total_retries, fault
        pos, _ = target.get_world_pose()
        attempts[target.name] += 1
        n = attempts[target.name]

        if not is_reachable(pos):
            fault = f"{target.name} out of reach ({reason}) at ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
            belt_a.set_speed(0.0)
            return True

        if n > args.max_retries:
            fault = f"{target.name} exceeded max_retries={args.max_retries} ({reason}) at ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
            belt_a.set_speed(0.0)
            return True

        total_retries += 1
        print(f"  [RETRY {n}/{args.max_retries}] trial {trial_num}: {target.name} ({reason})")
        franka.gripper.set_joint_positions(franka.gripper.joint_opened_positions)
        controller.reset()
        target = None
        state = "WAIT"
        return False

    while app.is_running() and step < max_steps:
        world.step(render=not args.headless)
        step += 1
        if not world.is_playing():
            continue

        belt_a.step_visuals(dt)
        belt_b.step_visuals(dt)

        # spawn next cube at Belt A entry when clear
        if spawn_idx < len(cubes) and belt_a.get_speed() > 0.0 and entry_is_clear(active):
            c = cubes[spawn_idx]
            c.set_world_pose(position=np.array([SPAWN_X, PICK_Y, CUBE_Z + 0.002]), orientation=np.array([1.0, 0.0, 0.0, 0.0]))
            c.set_linear_velocity(np.zeros(3))
            c.set_angular_velocity(np.zeros(3))
            active.append(c)
            spawn_idx += 1

        # track whether each cube has settled
        for c in active:
            p, _ = c.get_world_pose()
            if prev_pos[c.name] is not None and np.linalg.norm(p - prev_pos[c.name]) < 0.0005:
                still[c.name] += 1
            else:
                still[c.name] = 0
            prev_pos[c.name] = p.copy()

        # emergency overshoot check near stopper
        over_c, over_p = detect_overshoot(active)
        if over_c is not None:
            belt_a.set_speed(0.0)
            pick_sensor.set_color((0.95, 0.05, 0.95))
            fault = f"overshoot_fault: {over_c.name} reached x={over_p[0]:.3f}m"
            print(f"  [FAULT] trial {trial_num}: {fault}")
            break

        # autonomous Conveyor A speed control (slowdown -> stop)
        s_cube, s_pos = detect_pick(active)
        slow_c = None if args.disable_slowdown else detect_slowdown(active)

        if s_cube is not None:
            belt_a.set_speed(0.0)
            pick_sensor.set_color((0.95, 0.15, 0.1))
            slow_sensor.set_color((0.1, 0.95, 0.2))
        elif slow_c is not None:
            belt_a.set_speed(min(args.belt_speed, SLOW_SPEED))
            pick_sensor.set_color((0.1, 0.95, 0.2))
            slow_sensor.set_color((0.95, 0.65, 0.05))
        else:
            belt_a.set_speed(args.belt_speed)
            pick_sensor.set_color((0.1, 0.95, 0.2))
            slow_sensor.set_color((0.1, 0.95, 0.2))

        # robot pick-and-place state machine
        if state == "WAIT":
            franka.gripper.apply_action(franka.gripper.forward(action="open"))
            if s_cube is not None and still[s_cube.name] >= 20:
                target = s_cube
                pick_pos = s_pos.copy()
                if misses_left > 0 and target.name == "cube_0":
                    pick_pos[0] += 0.09
                    misses_left -= 1
                    print(f"  [FAULT-INJECT] trial {trial_num}: offset {target.name} by +0.09m")
                state = "PICK"
                cycle_start = step
                controller.reset()

        elif state == "PICK":
            ev = controller.get_current_event()
            act = controller.forward(
                picking_position=pick_pos,
                placing_position=place_pos,
                current_joint_positions=franka.get_joint_positions(),
                end_effector_offset=np.array([0.0, 0.0, 0.0]),
            )
            franka.apply_action(act)

            # check gripper width during lift and transit (events 4-6)
            if ev in (4, 5, 6):
                grip_w = float(np.sum(franka.gripper.get_joint_positions()))
                if grip_w < GRIP_EMPTY_TH:
                    cp, _ = target.get_world_pose()
                    if ev == 4 and cp[2] < BELT_TOP + CUBE + 0.01 and cp[1] < 0.0:
                        empty_grasps += 1
                        if on_fail(f"empty grasp width={grip_w:.4f}m"):
                            break
                        continue
                    elif ev in (5, 6):
                        transit_drops += 1
                        if on_fail(f"mid_air_drop at event {ev}"):
                            break
                        continue

            if controller.is_done():
                cp, _ = target.get_world_pose()
                if cp[1] < 0.0:
                    if on_fail("cube stayed on Conveyor A"):
                        break
                else:
                    times.append((step - cycle_start) / FPS)
                    done_cubes.add(target.name)
                    target = None
                    state = "WAIT"
                    if len(done_cubes) == len(cubes):
                        finished_at = step
            elif step - cycle_start > FPS * 75:
                if on_fail("pick timeout"):
                    break

        if finished_at is not None and step - finished_at > FPS * drop_wait_s:
            break

    # count cubes that landed inside the collection bin
    arrived = 0
    for c in cubes:
        p, _ = c.get_world_pose()
        if BIN_MIN_X <= p[0] <= BIN_MAX_X and BIN_MIN_Y <= p[1] <= BIN_MAX_Y and 0.0 <= p[2] <= BIN_H + CUBE:
            arrived += 1

    passed = (arrived == len(cubes)) and (fault is None)
    avg = sum(times) / len(times) if times else 0.0
    status = "PASS" if passed else "FAIL"
    msg = f" | FAULT: {fault}" if fault else ""
    print(f"trial {trial_num}: {arrived}/{len(cubes)} in bin | retries={total_retries} | empty_grasps={empty_grasps} | transit_drops={transit_drops} | avg_cycle={avg:.1f}s -> {status}{msg}")

    return {
        "trial": trial_num,
        "passed": passed,
        "arrived": arrived,
        "total_cubes": len(cubes),
        "retries": total_retries,
        "empty_grasps": empty_grasps,
        "transit_drops": transit_drops,
        "avg_cycle_s": round(avg, 2),
        "fault_reason": fault,
    }


# run trials and optionally export QA report
reports = []
for t in range(1, args.trials + 1):
    if not app.is_running():
        break
    reports.append(run_trial(t))

passed_count = sum(1 for r in reports if r["passed"])
retries_sum = sum(r["retries"] for r in reports)
print(f"SUMMARY: {passed_count}/{len(reports)} trials passed | total_retries={retries_sum}")

if args.report_json:
    out = {
        "passed_trials": passed_count,
        "total_trials": len(reports),
        "total_retries": retries_sum,
        "config": {
            "cubes": args.cubes,
            "belt_speed": args.belt_speed,
            "max_retries": args.max_retries,
            "inject_miss": args.inject_miss,
            "disable_slowdown": args.disable_slowdown,
        },
        "trials": reports,
    }
    with open(args.report_json, "w") as f:
        json.dump(out, f, indent=2)
    print(f"QA report written to {args.report_json}")

app.close()
sys.exit(0 if reports and passed_count == len(reports) else 1)
