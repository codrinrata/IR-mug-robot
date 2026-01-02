from klampt import WorldModel, vis, Mass
from klampt.model import ik, create
from klampt.math import se3, so3
import time

#setup of the environment
def create_world_programmatically():
    world = WorldModel()

    # Add floor using box primitive from create.primitives
    floor = create.primitives.box(5.0, 5.0, 0.01,
                                   center=[0, 0, -0.005],
                                   world=world,
                                   name="floor",
                                   mass=float('inf'))
    floor.appearance().setColor(0.5, 0.5, 0.5, 1.0)

    # Add table using box primitive
    leg1 = create.primitives.box(0.05, 0.05, 0.5,
                                   center=[0.9, 0, 0.25],
                                   world=world,
                                   name="floor",
                                   mass=10)  
    leg1.appearance().setColor(0.6, 0.4, 0.2, 1.0)
    table1 = create.primitives.box(1, 1.0, 0.05,
                                   center=[0.9, 0, 0.5],
                                   world=world,
                                   name="table",
                                   mass=10.0)
    table1.appearance().setColor(0.6, 0.4, 0.2, 1.0)  # Brown

    leg2 = create.primitives.box(0.05, 0.05, 0.5,
                                   center=[-0.9, 0, 0.25],
                                   world=world,
                                   name="floor",
                                   mass=10)  
    leg2.appearance().setColor(0.6, 0.4, 0.2, 1.0)

    table2 = create.primitives.box(1, 1.0, 0.05,
                                   center=[-0.9, 0, 0.5],
                                   world=world,
                                   name="table",
                                   mass=10.0)
    table2.appearance().setColor(0.6, 0.4, 0.2, 1.0)  # Brown

    # Adding "mugs" using spheres
    mug1 = world.makeRigidObject("mug1")
    mug1_geom = create.primitives.sphere(0.07, center=[0, 0, 0])
    mug1.geometry().set(mug1_geom)
    mug1.setTransform(so3.identity(), [0.6, 0.2, 0.58])
    mug1_mass = Mass()
    mug1_mass.setMass(0.3)
    mug1_mass.setCom([0, 0, 0])
    mug1.setMass(mug1_mass)
    mug1.appearance().setColor(0.8, 0.2, 0.2, 1.0)  # Red

    mug2 = world.makeRigidObject("mug2")
    mug2_geom = create.primitives.sphere(0.07, center=[0, 0, 0])
    mug2.geometry().set(mug2_geom)
    mug2.setTransform(so3.identity(), [0.6, 0, 0.58])
    mug2_mass = Mass()
    mug2_mass.setMass(0.3)
    mug2_mass.setCom([0, 0, 0])
    mug2.setMass(mug2_mass)
    mug2.appearance().setColor(0.2, 0.2, 0.8, 1.0)  # Blue

    mug3 = world.makeRigidObject("mug3")
    mug3_geom = create.primitives.sphere(0.07, center=[0, 0, 0])
    mug3.geometry().set(mug3_geom)
    mug3.setTransform(so3.identity(), [0.6, -0.2, 0.58])
    mug3_mass = Mass()
    mug3_mass.setMass(0.3)
    mug3_mass.setCom([0, 0, 0])
    mug3.setMass(mug3_mass)
    mug3.appearance().setColor(0.2, 0.8, 0.2, 1.0)  # Green

    # Load a robot
    robot_loaded = False
    robot_paths = [
        "Klampt-examples/data/robots/tx90l.rob",
    ]

    for robot_path in robot_paths:
        try:
            print(f"Trying to load: {robot_path}")
            ret = world.loadRobot(robot_path)
            if world.numRobots() > 0:
                robot_loaded = True
                robot_obj = world.robot(world.numRobots() - 1)
                robot_obj.setName("robot")
                # Position the robot base using link transform
                base_link = robot_obj.link(0)
                base_link.setTransform(so3.identity(), [-0.3, 0, 0.425])
                print(f"✓ Successfully loaded robot from: {robot_path}")
                print(f"  Robot has {robot_obj.numLinks()} links")
                print(f"  Robot DOF: {robot_obj.numDrivers()}")
                break
        except Exception as e:
            print(f"  Failed: {e}")
            continue

    if not robot_loaded:
        print("Warning: Could not load any robot file.")
        print("Tried paths:", robot_paths)
        print("The world will be created without a robot.")
        print("\nTo fix: Find your robot files and update robot_paths list")

    return world

world = create_world_programmatically()
robot = world.robot("robot")
ee = robot.link(robot.numLinks() - 1)

# Targets for placing mugs
place_positions = [
    (-0.75, -0.2, 0.58),
    (-0.75, 0.2, 0.58),
    (-0.75, 0.0, 0.58),
]

mug_names = ["mug1", "mug2", "mug3"]
held_mug = None
local_offset = None


#Safety Configs
SAFE_Y = -0.6
SAFE_Z = 1.0

INITIAL_CONFIG = [0.0, 1.57, 0.0, 3.14, 0.0, 0.0, 0, 0, 0]


if len(INITIAL_CONFIG) < robot.numLinks():
    INITIAL_CONFIG += [0] * (robot.numLinks() - len(INITIAL_CONFIG))
INITIAL_CONFIG = INITIAL_CONFIG[:robot.numLinks()]


initial_ee_transform = None

# Orientation matrices
UPWARD_ORIENTATION = [
    1, 0, 0,
    0, 1, 0,
    0, 0, 1
]

PICK_ORIENTATION = [
    1, 0, 0,
    0, 0.707, -0.707,
    0, 0.707, 0.707
]

PLACE_ORIENTATION = [
    1, 0, 0,
    0, 0, -1,
    0, 1, 0
]


# Movement Functions
def update_held_object():
    if held_mug is not None:
        R_ee, t_ee = ee.getTransform()
        new_R, new_t = se3.mul((R_ee, t_ee), local_offset)
        held_mug.setTransform(new_R, new_t)


def move_joints(target_config, steps=50, delay=0.02):
    start_config = robot.getConfig()
    diff = [t - s for t, s in zip(target_config, start_config)]

    for i in range(steps + 1):
        u = i / float(steps)
        q = [s + d * u for s, d in zip(start_config, diff)]
        robot.setConfig(q)
        update_held_object()
        vis.update()
        time.sleep(delay)


def move_smoothly(target_pos, steps=60, step_delay=0.015, target_orient=None):
    R_start, t_start = ee.getTransform()

    if target_orient is None:
        target_orient = R_start

    for i in range(steps + 1):
        u = i / float(steps)
        current_pos = [
            t_start[0] + (target_pos[0] - t_start[0]) * u,
            t_start[1] + (target_pos[1] - t_start[1]) * u,
            t_start[2] + (target_pos[2] - t_start[2]) * u,
        ]

        obj = ik.objective(ee, R=target_orient, t=current_pos)
        if ik.solve(obj):
            update_held_object()
            vis.update()
            time.sleep(step_delay)
        else:
            obj = ik.objective(ee, local=[0, 0, 0], world=current_pos)
            if ik.solve(obj):
                update_held_object()
                vis.update()
                time.sleep(step_delay)


def grasp_mug(mug):
    global held_mug, local_offset
    R_ee, t_ee = ee.getTransform()
    R_mug, t_mug = mug.getTransform()
    local_offset = se3.mul(se3.inv((R_ee, t_ee)), (R_mug, t_mug))
    held_mug = mug
    time.sleep(0.5)


def release_mug(mug, pos):
    global held_mug, local_offset
    held_mug = None
    local_offset = None
    mug.setTransform(so3.identity(), pos)
    vis.update()
    time.sleep(0.5)


def return_to_initial_position():
    R_ee, t_ee = ee.getTransform()
    if t_ee[2] < SAFE_Z:
        safe_pos = [t_ee[0], t_ee[1], SAFE_Z]
        move_smoothly(safe_pos, steps=30, target_orient=UPWARD_ORIENTATION)

    move_joints(INITIAL_CONFIG, steps=60, delay=0.01)

    current_config = robot.getConfig()
    tolerance = 0.001
    for i in range(min(len(current_config), len(INITIAL_CONFIG))):
        if abs(current_config[i] - INITIAL_CONFIG[i]) > tolerance:
            print(f"Warning: Joint {i} not at initial position. Correcting...")
            robot.setConfig(INITIAL_CONFIG)
            break

    update_held_object()
    vis.update()
    time.sleep(0.5)

# main execution loop
vis.init()
vis.add("world", world)
vis.show()
print("Setting initial configuration...")
move_joints(INITIAL_CONFIG, steps=10)

initial_ee_transform = ee.getTransform()
print(f"Initial EE position: {initial_ee_transform[1]}")
print(f"Initial EE orientation: {initial_ee_transform[0]}")
time.sleep(1.0)
print("\nStarting Sphere Transfer...\n")
for idx, mug_name in enumerate(mug_names):
    mug = world.rigidObject(mug_name)
    if mug is None:
        print(f"Warning: {mug_name} not found!")
        continue
    print(f"=== Moving {mug_name} ===")

    # Get positions
    _, t_mug = mug.getTransform()
    target_pos = place_positions[idx]

    # Keep end effector above sphere to avoid table clipping
    hover_above_mug = [t_mug[0], t_mug[1], SAFE_Z]
    approach_mug = [t_mug[0], t_mug[1], t_mug[2] + 0.15]
    grasp_pos = [t_mug[0], t_mug[1], t_mug[2] + 0.1]
    hover_above_target = [target_pos[0], target_pos[1], SAFE_Z]
    approach_target = [target_pos[0], target_pos[1], target_pos[2] + 0.15]

    # pick the spheres from the right table
    move_smoothly(hover_above_mug, steps=60, target_orient=UPWARD_ORIENTATION)

    move_smoothly(approach_mug, steps=60, target_orient=PICK_ORIENTATION)

    move_smoothly(grasp_pos, steps=60, target_orient=PICK_ORIENTATION)
    grasp_mug(mug)

    move_smoothly(approach_mug, steps=60, target_orient=PICK_ORIENTATION)
    move_smoothly(hover_above_mug, steps=60, target_orient=PICK_ORIENTATION)

    #move each sphere to left table with curved path
    high_point = [t_mug[0], t_mug[1], SAFE_Z + 0.15]
    move_smoothly(high_point, steps=30, target_orient=PICK_ORIENTATION)

    mid_point = [0, SAFE_Y, SAFE_Z + 0.15]
    move_smoothly(mid_point, steps=45, target_orient=PICK_ORIENTATION)

    move_smoothly(hover_above_target, steps=40, target_orient=PICK_ORIENTATION)

    move_smoothly(approach_target, steps=30, target_orient=PLACE_ORIENTATION)
    move_smoothly(target_pos, steps=20, target_orient=PLACE_ORIENTATION)

    release_mug(mug, target_pos)

    move_smoothly(approach_target, steps=20, target_orient=PLACE_ORIENTATION)
    move_smoothly(hover_above_target, steps=30, target_orient=UPWARD_ORIENTATION)

    print(f"=== Finished moving {mug_name} ===\n")
    time.sleep(0.3)

# Return to initial position after all transfers complete
return_to_initial_position()

print("\nAll spheres transferred successfully!")
print("Robot is back in initial position.")

print("\nVerifying final position...")
current_config = robot.getConfig()
print(f"Current config: {current_config[:6]}")
print(f"Initial config: {INITIAL_CONFIG[:6]}")

final_ee_transform = ee.getTransform()
print(f"Final EE position: {final_ee_transform[1]}")
print(f"Initial EE position: {initial_ee_transform[1]}")

vis.loop()
