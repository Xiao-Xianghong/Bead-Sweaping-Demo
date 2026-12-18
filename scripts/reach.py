import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics
from scipy.spatial.transform import Rotation
ARM="/World/PiPER"
ARM_JOINTS=[f"joint{i}" for i in range(1,7)]
def rotation(q):
    return Rotation.from_quat([*q.GetImaginary(), q.GetReal()]).as_matrix()


class Kinematics:
    """Evaluate the official USD joint frames and solve a blade pose in world metres."""

    def __init__(self, stage):
        cache = UsdGeom.XformCache()
        base = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(ARM + "/base_link"))
        self.base_position = np.array(base.ExtractTranslation())
        self.base_rotation = rotation(base.ExtractRotationQuat())
        self.chain = []
        self.bounds = []
        for name in ARM_JOINTS:
            prim = stage.GetPrimAtPath(f"{ARM}/joints/{name}")
            joint = UsdPhysics.RevoluteJoint(prim)
            axis = np.eye(3)["XYZ".index(joint.GetAxisAttr().Get())]
            self.chain.append((
                np.array(joint.GetLocalPos0Attr().Get()), rotation(joint.GetLocalRot0Attr().Get()),
                np.array(joint.GetLocalPos1Attr().Get()), rotation(joint.GetLocalRot1Attr().Get()).T,
                axis,
            ))
            self.bounds.append(np.deg2rad([joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()]))
        from scene import TIP
        self.tool_offset = np.array([0, 0, TIP])
        self.lower, self.upper = np.array(self.bounds).T

    def pose(self, q):
        p, r = self.base_position, self.base_rotation
        axes, origins = [], []
        for angle, (p0, r0, p1, inverse_r1, axis) in zip(q, self.chain):
            origin = p + r @ p0
            r = r @ r0
            axes.append(r @ axis)
            origins.append(origin)
            r = r @ Rotation.from_rotvec(angle * axis).as_matrix() @ inverse_r1
            p = origin - r @ p1
        p = p + r @ self.tool_offset
        axes = np.array(axes)
        linear = np.cross(axes, p - np.array(origins))
        return p, r, np.hstack((linear, axes)).T

    def solve(self, position, orientation, q, iterations=10):
        q = np.clip(q, self.lower + 0.002, self.upper - 0.002)
        for _ in range(iterations):
            p, r, jacobian = self.pose(q)
            linear = position - p
            angular = Rotation.from_matrix(orientation @ r.T).as_rotvec()
            if np.linalg.norm(linear) < 0.00001 and np.linalg.norm(angular) < 0.0001:
                break
            err = np.r_[linear, 0.2 * angular]
            jacobian[3:] *= 0.2
            dq = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + np.eye(6) * 0.00001, err)
            q = np.clip(q + np.clip(dq, -0.20, 0.20), self.lower + 0.002, self.upper - 0.002)
        return q

    def vertical(self, x, y, z, angle):
        yaw = np.arctan2(y, x)
        roll = (yaw - angle + np.pi/2) % np.pi - np.pi/2
        target = np.array([x, y, z])
        orientation = Rotation.from_euler("z", yaw - roll).as_matrix() @ np.diag([-1, 1, -1])
        seed = np.array([yaw, 2.2, -3*np.hypot(x,y), 0, .4, roll])
        q = self.solve(target, orientation, seed, 35)
        p, r, _ = self.pose(q)
        if np.linalg.norm(target-p) > .0001 or np.linalg.norm(r-orientation) > .001:
            raise ValueError((target, angle, p, np.rad2deg(q)))
        return q
