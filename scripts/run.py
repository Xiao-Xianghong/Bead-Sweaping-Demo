"""Standalone RGB sweeping demo. Only evaluation reads bead poses."""
import argparse
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--seed", type=int)
version = parser.add_mutually_exclusive_group()
version.add_argument("--v3", action="store_true", help="Sort blue and red beads")
version.add_argument("--v2", action="store_true", help="Swing the blade after coarse strokes")
parser.add_argument("--max-strokes", type=int)
args, extras = parser.parse_known_args()
if args.max_strokes is None:
    args.max_strokes = 80 if args.v3 else 25
sys.argv[1:] = extras
from isaacsim import SimulationApp
app = SimulationApp({"headless": args.headless, "width": 960, "height": 720})

import numpy as np
import omni.usd
import omni.replicator.core as rep
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation, RigidPrim
from isaacsim.core.utils.stage import open_stage
from pxr import Usd
from scene import PATH, ARM, DT, TABLE_Z, place_beads, evaluation_targets, R
import color_policy
from reach import Kinematics
from sweep_policy import observe, plan
from motion import trajectory


def main():
    suffix = "_v3" if args.v3 else "_v2" if args.v2 else ""
    open_stage(str(PATH.with_stem(PATH.stem + suffix)))
    stage = omni.usd.get_context().get_stage()
    degrees = stage.GetPrimAtPath("/World/BeadSweep").GetAttribute("sweep:coarseSwingDegrees").Get()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        stage.GetPrimAtPath("/World/BeadSweep").SetActive(False)
    place_beads(stage, args.seed, colors=args.v3)
    centers, target_radius = evaluation_targets(args.v3)
    count_total = len(centers)
    get_image = color_policy.ColorCamera().observe if args.v3 else observe
    kin = Kinematics(stage)
    world = World(physics_dt=DT, rendering_dt=1/60, stage_units_in_meters=1.,
                  physics_prim_path="/World/PhysicsScene")
    product = rep.create.render_product("/World/Overhead", (960, 720))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach(product)
    robot = world.scene.add(Articulation(ARM, name="arm", reset_xform_properties=False))
    balls = world.scene.add(RigidPrim("/World/Beads/B.*", name="evaluation", reset_xform_properties=False))
    world.reset()
    robot.set_gains(kps=np.array([[3000, 3500, 3000, 900, 800, 450]]),
                    kds=np.array([[65, 75, 65, 22, 20, 12]]))

    def step(n):
        for j in range(n):
            world.step(render=False)
            if not args.headless and j % 8 == 0:
                world.render()

    def evaluate():
        p = balls.get_world_poses()[0]
        d = np.linalg.norm(p[:, :2]-centers, axis=1)+R
        inside = (d <= target_radius) & (np.abs(p[:, 2]-TABLE_Z-R)<.001)
        return int(inside.sum()), round(float(d.max()) * 1000, 1)

    def stable_image():
        last = None
        stable = 0
        for _ in range(30):
            step(36)
            for _ in range(4):
                world.render()
            try:
                center, radius, points, mask = get_image(np.asarray(rgb.get_data()))
            except ValueError:
                if not args.v3:
                    raise
                last, stable = None, 0
                continue
            if last is not None and np.count_nonzero(mask ^ last) < .025*mask.sum():
                stable += 1
                if stable >= 2:
                    return center, radius, points
            else:
                stable = 0
            last = mask
        raise RuntimeError("Unstable RGB observation")

    for _ in range(20):
        world.render()
    for i in range(args.max_strokes+1):
        obs = stable_image()
        stroke = (color_policy.plan(obs[2], obs[0]) if args.v3 else
                  plan(*obs, np.deg2rad(degrees or 0.)))
        action = "done" if stroke is None else ("fine" if stroke.fine else "coarse")
        count, outer = evaluate()
        if stroke is not None:
            label = "PLAN"
            if args.v3:
                label += " gather" if color_policy.separated(obs[2], obs[0]) else " separate"
            print(label, np.round(stroke.start, 4), np.round(stroke.end, 4), flush=True)
        print(f"OBS {i} next={action} eval_inside={count}/{count_total} outer_mm={outer}", flush=True)
        if stroke is None:
            for _ in range(round(2/DT)):
                world.step(render=False)
                if evaluate()[0] != count_total:
                    return False
            return True
        if i == args.max_strokes:
            break
        targets = trajectory(kin, robot.get_joint_positions()[0], stroke, TABLE_Z, DT)
        for j, q in enumerate(targets):
            robot.set_joint_position_targets(q[None, :])
            world.step(render=False)
            if not args.headless and j % 8 == 0:
                world.render()
    return False


try:
    passed = main()
    print("SWEEP_PASS" if passed else "SWEEP_FAIL", flush=True)
except Exception:
    import traceback
    traceback.print_exc()
    app.close(exit_code=1)
    raise
app.close(exit_code=int(not passed))
