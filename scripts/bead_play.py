"""Drive the sweep one target per PhysX step while Kit owns the timeline."""
import asyncio
import importlib.util
from pathlib import Path
import sys
import traceback

import numpy as np
import omni.kit.app
import omni.physx
import omni.replicator.core as rep
from omni.behavior.scripting.core import BehaviorScript
from isaacsim.core.prims import Articulation, RigidPrim
from pxr import Usd

# A running Kit session can miss newly added files in its import cache.
# Load the local helpers by path, dependencies first, on each stage open.
scripts = Path(__file__).resolve().parent
sys.path.insert(0, str(scripts))
try:
    for name in ("scene", "sweep_policy", "motion", "color_controller", "color_policy", "bead_window"):
        spec = importlib.util.spec_from_file_location(name, scripts / f"{name}.py")
        helper = importlib.util.module_from_spec(spec)
        sys.modules[name] = helper
        spec.loader.exec_module(helper)
    import color_policy
    from bead_window import DecisionWindow
    from motion import trajectory
    from reach import Kinematics
    from scene import ARM, TABLE_Z, evaluation_targets, R, DT, place_beads
    from sweep_policy import observe, plan
finally:
    sys.path.pop(0)


class BeadSweep(BehaviorScript):
    def on_init(self):
        degrees = self.stage.GetPrimAtPath("/World/BeadSweep").GetAttribute("sweep:coarseSwingDegrees").Get()
        self.coarse_swing = np.deg2rad(degrees or 0.)
        self.colors = bool(self.stage.GetPrimAtPath("/World/BlueTarget"))
        self.panel = DecisionWindow(self.colors)
        self.task = self.product = self.subscription = None
        self.reset_task = None
        self._new_layout()
        print(f"BEAD_UI_READY sorting={self.colors} swing={degrees or 0}", flush=True)

    def _new_layout(self):
        self.seed = place_beads(self.stage, colors=self.colors)
        self.panel.status.text = f"Ready   |   Seed {self.seed}   |   Press Play"

    async def _after_stop(self):
        # Wait for the timeline to restore the old poses before placing the next round.
        await omni.kit.app.get_app().next_update_async()
        if self.task is None:
            self._new_layout()

    def on_play(self):
        if self.task is None:
            self.panel.reset()
            self.observe = color_policy.ColorCamera().observe if self.colors else observe
            self.elapsed = 0.
            self.targets = None
            self.subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(self._step)
            self.task = asyncio.ensure_future(self._run())

    def _step(self, dt):
        self.elapsed += dt
        if self.targets is not None:
            self.robot.set_joint_position_targets(self.targets[self.index][None, :])
            self.index += 1
            if self.index == len(self.targets):
                self.targets = None

    def on_stop(self):
        self._cancel_motion()
        if self.reset_task is None or self.reset_task.done():
            self.reset_task = asyncio.ensure_future(self._after_stop())

    def _cancel_motion(self):
        self.subscription = None
        self.targets = None
        if self.task is not None:
            self.task.cancel()
            self.task = None

    def on_destroy(self):
        self._cancel_motion()
        if self.reset_task is not None:
            self.reset_task.cancel()
        if self.product is not None:
            self.rgb.detach(self.product)
            self.product.destroy()
        self.panel.destroy()

    async def _observe(self, app):
        last = None
        steady = 0
        sample_at = self.elapsed + .15
        deadline = self.elapsed + 15
        while self.elapsed < deadline:
            await app.next_update_async()
            if self.elapsed < sample_at:
                continue
            sample_at = self.elapsed + .15
            rgb = np.asarray(self.rgb.get_data())
            if rgb.ndim != 3:
                continue
            try:
                obs = self.observe(rgb)
            except ValueError as error:
                self.panel.status.text = str(error)
                last = None
                steady = 0
                continue
            mask = obs[-1]
            steady = steady+1 if last is not None and np.count_nonzero(mask ^ last) < .025*mask.sum() else 0
            if steady >= 2:
                return rgb, obs
            last = mask
        raise RuntimeError("No stable RGB image. Check camera and bead visibility.")

    async def _run(self):
        app = omni.kit.app.get_app()
        try:
            while self.elapsed < .05:
                await app.next_update_async()
            kin = Kinematics(self.stage)
            if self.product is None:
                with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                    self.product = rep.create.render_product("/World/Overhead", (960, 720))
                    self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
                    self.rgb.attach(self.product)
            self.robot = Articulation(ARM, reset_xform_properties=False)
            self.robot.initialize()
            self.robot.set_gains(kps=np.array([[3000, 3500, 3000, 900, 800, 450]]),
                                 kds=np.array([[65, 75, 65, 22, 20, 12]]))
            limit = 80 if self.colors else 25
            for i in range(limit+1):
                self.panel.status.text = f"Observing   |   {i} strokes complete"
                rgb, obs = await self._observe(app)
                stroke = (color_policy.plan(obs[2], obs[0]) if self.colors else
                          plan(*obs[:3], self.coarse_swing))
                if stroke is None:
                    self.panel.record(rgb, obs, None)
                    await self._evaluate(app)
                    return
                if i == limit:
                    raise RuntimeError("Stroke limit reached")
                self.panel.record(rgb, obs, stroke)
                print("BEAD_PLAN", i+1, self.panel.details.text, flush=True)
                q = self.robot.get_joint_positions()[0].copy()
                targets = await asyncio.to_thread(trajectory, kin, q, stroke, TABLE_Z, DT)
                self.index = 0
                self.targets = targets
                while self.targets is not None:
                    await app.next_update_async()
                    self.panel.status.text = f"Executing #{i+1}   |   {self.index/len(targets):.0%} of trajectory"
        except Exception as error:
            self.panel.status.text = f"Failed   |   {error}"
            traceback.print_exc()
        finally:
            if self.task is asyncio.current_task():
                self.subscription = None

    async def _evaluate(self, app):
        # Only the independent final check has access to simulated bead poses.
        balls = RigidPrim("/World/Beads/B.*", reset_xform_properties=False)
        balls.initialize()
        centers, radius = evaluation_targets(self.colors)
        count = len(centers)
        self.panel.status.text = f"Checking all {count} beads for 2 seconds"
        until = self.elapsed + 2
        while self.elapsed < until:
            await app.next_update_async()
            p = balls.get_world_poses()[0]
            inside = np.linalg.norm(p[:, :2]-centers, axis=1)+R <= radius
            inside &= np.abs(p[:, 2]-TABLE_Z-R) < .001
            if inside.sum() != count:
                raise RuntimeError(f"Evaluation: {inside.sum()}/{count} inside")
        self.panel.status.text = f"Success   |   {count}/{count} inside for 2 seconds"
        print("BEAD_PLAY_PASS", flush=True)
