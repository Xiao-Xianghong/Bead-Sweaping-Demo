"""Offline scene tests only. Changes to the running simulation are never saved."""
import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation, RigidPrim
from isaacsim.core.utils.stage import open_stage
from pxr import Usd
from reach import Kinematics
from scene import COLOR_PATH, COLOR_SPREAD, PER_COLOR, ARM, CENTER, DT, PATH, R, SPREAD, TABLE_Z


def run(*, colors=False):
    count = 2 * PER_COLOR if colors else 37
    spread = COLOR_SPREAD if colors else SPREAD
    open_stage(str(COLOR_PATH if colors else PATH))
    stage = omni.usd.get_context().get_stage()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        stage.GetPrimAtPath("/World/BeadSweep").SetActive(False)
    k = Kinematics(stage)
    for a in np.deg2rad(np.arange(0, 360, 5)):
        for r in (min(spread+.014, .205), spread, .12, .06):
            for h in (.0015, .025):
                k.vertical(CENTER+r*np.cos(a), r*np.sin(a), TABLE_Z+h, a)
    print("IK_PASS 576", flush=True)
    world = World(physics_dt=DT, rendering_dt=1/60, stage_units_in_meters=1.,
                  physics_prim_path="/World/PhysicsScene")
    world.reset()
    # Destroy render products before creating the articulation view.
    import omni.replicator.core as rep
    from PIL import Image
    for name in ("Overview", "Overhead"):
        product = rep.create.render_product("/World/" + name, (960, 720))
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach(product)
        for _ in range(20):
            world.render()
        data = np.asarray(rgb.get_data())
        Image.fromarray(data[:, :, :3]).save(PATH.parent.parent / (name + ("_v3.png" if colors else ".png")))
        rgb.detach(product)
        product.destroy()

    robot = world.scene.add(Articulation(ARM, name="arm", reset_xform_properties=False))
    balls = world.scene.add(RigidPrim("/World/Beads/B.*", name="balls", reset_xform_properties=False))
    world.reset()
    print("JOINTS", robot.dof_names, flush=True)
    assert robot.num_dof == 6

    def step(n):
        for _ in range(n):
            world.step(render=False)

    def positions():
        return balls.get_world_poses()[0].copy()

    start = positions()
    step(240)
    p = positions()
    drift = np.linalg.norm(p[:, :2]-start[:, :2], axis=1).max()
    print("REST", len(p), drift, p[:, 2].min(), p[:, 2].max(), flush=True)
    assert len(p) == count and drift < .0005 and np.max(abs(p[:, 2]-TABLE_Z-R)) < .0002
    assert np.max(np.linalg.norm(p[:, :2]-[CENTER, 0], axis=1)) <= spread
    # Two beads in a cleared lane, crossing the red marking.
    p[:, 1] = np.linspace(-.18, .18, count)
    p[:, 0] = CENTER + np.where(np.arange(count)%2, .12, .15)
    p[:2, :2] = ([[CENTER-.085, .10], [CENTER-.035, .10]] if colors else
                  [[CENTER-.105, 0], [CENTER-.055, 0]])
    balls.set_world_poses(positions=p)
    v = np.zeros((count, 6), dtype=np.float32)
    v[0, 0] = .18
    v[0, 4] = .18/R
    balls.set_velocities(v)
    step(90)
    travel = positions()[1, 0] - p[1, 0]
    spin = balls.get_velocities()[1, 4]
    step(1200)
    speed = abs(balls.get_velocities()[:, :3]).max()
    print("ROLL", travel, spin, speed, flush=True)
    assert travel > .001 and spin > .1 and speed < .005
    print("PHYSICS_PASS", flush=True)
    # Single straight test stroke, with no scene feedback or collection strategy.
    robot.set_gains(kps=np.array([[3000, 3500, 3000, 900, 800, 450]]),
                    kds=np.array([[65, 75, 65, 22, 20, 12]]))
    p[0, :2] = [CENTER, 0]
    p[1, :2] = [CENTER+.15, -.19]
    balls.set_world_poses(positions=p)
    balls.set_velocities(np.zeros_like(v))

    def stroke(x):
        return k.vertical(x, 0., TABLE_Z+.002, 0.)[None, :]

    q = stroke(CENTER-.04)
    robot.set_joint_positions(q)
    robot.set_joint_position_targets(q)
    step(120)
    gaps = []
    for x in np.linspace(CENTER-.04, CENTER+.022, 240):
        robot.set_joint_position_targets(stroke(x))
        step(1)
        tip, _, _ = k.pose(robot.get_joint_positions()[0])
        gaps.append(tip[2]-TABLE_Z)
    moved = positions()[0, 0]-CENTER
    print("STROKE", moved, min(gaps), max(gaps), flush=True)
    assert moved > .02 and min(gaps) > 0 and max(gaps) < R
    print("STROKE_PASS", flush=True)
