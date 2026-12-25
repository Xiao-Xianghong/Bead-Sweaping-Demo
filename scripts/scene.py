"""Build the scene and sample non-overlapping bead layouts."""
import math
import random
import secrets
from pathlib import Path

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

ROOT = Path(__file__).resolve().parents[1]
PATH = ROOT / "scene/BeadSweeping.usda"
COLOR_PATH = PATH.with_name("BeadSweeping_v3.usda")
ARM = "/World/PiPER"
TABLE_Z = .76
BASE_Z = TABLE_Z + .085
CENTER = .312
R = .007
TARGET = 1.3 * 7 * R
SPREAD = 3 * TARGET
PER_COLOR = 18
# Two shells of a 19-bead hexagonal cluster with one outer bead removed.
COLOR_TARGET = 1.3 * 5 * R
COLOR_SPREAD = .20
COLOR_OFFSET = .10
DT = 1 / 240
TIP = .080


def evaluation_targets(colors):
    if colors:
        return ([(CENTER, -COLOR_OFFSET)] * PER_COLOR +
                [(CENTER, COLOR_OFFSET)] * PER_COLOR), COLOR_TARGET
    return [(CENTER, 0)] * 37, TARGET


def layout(seed, *, colors=False):
    rng = random.Random(seed)
    points = []
    count, spread = (2 * PER_COLOR, COLOR_SPREAD) if colors else (37, SPREAD)
    while len(points) < count:
        angle = rng.uniform(0, math.tau)
        radius = spread * math.sqrt(rng.random())
        p = (CENTER + radius * math.cos(angle), radius * math.sin(angle))
        # Only the two depth edges of the 40 x 50 cm table clip the disk.
        if abs(p[0] - CENTER) + R > .20:
            continue
        if all(math.dist(p, q) > 2 * R + .001 for q in points):
            points.append(p)
    if colors:
        # Assign colors independently of the order of accepted positions.
        rng.shuffle(points)
    return points


def place_beads(stage, seed=None, *, colors=False):
    if seed is None:
        seed = secrets.randbits(32)
    # Session-layer positions would hide subsequent PhysX updates from the camera.
    with Usd.EditContext(stage, stage.GetRootLayer()):
        for i, (x, y) in enumerate(layout(seed, colors=colors)):
            bead = stage.GetPrimAtPath(f"/World/Beads/B{i:02d}")
            bead.GetAttribute("xformOp:translate").Set((x, y, TABLE_Z + R + .0001))
    print(f"BEAD_LAYOUT seed={seed}", flush=True)
    return seed


def material(stage, name, color, roughness=0.55):
    path = "/World/Materials/" + name
    out = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    out.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return out


def collide(prim, surface):
    UsdPhysics.CollisionAPI.Apply(prim)
    physx = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    physx.CreateContactOffsetAttr(0.0003)
    physx.CreateRestOffsetAttr(0.0)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(surface, materialPurpose="physics")


def apply_wrist_materials(stage):
    for link in ("link5", "link6"):
        visuals = stage.GetPrimAtPath(f"{ARM}/{link}/visuals")
        # These imported materials also connect their surface shader to the MDL
        # volume output. Give the wrist a surface-only material in this scene.
        visuals.SetInstanceable(False)
        looks = stage.GetPrimAtPath(f"{ARM}/{link}/visuals/{link}/Scene/Looks")
        for prim in looks.GetChildren():
            material = UsdShade.Material(prim)
            mdl_surface = material.GetSurfaceOutput("mdl")
            source, _, _ = mdl_surface.GetConnectedSource()
            color = source.GetInput("diffuse_color_constant").Get()
            shader = UsdShade.Shader.Define(stage, prim.GetPath().AppendChild("OpaqueSurface"))
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.48)
            shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0)
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            for output in material.GetOutputs():
                if output.GetFullName().startswith("outputs:mdl:"):
                    output.GetAttr().SetConnections([])


def box(stage, path, xyz, size, look, surface=None):
    shape = UsdGeom.Cube.Define(stage, path)
    shape.CreateSizeAttr(1)
    shape.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    shape.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(look)
    if surface is not None:
        collide(shape.GetPrim(), surface)
    return shape


def arm(stage, surface, metal, width):
    robot = UsdGeom.Xform.Define(stage, ARM)
    for name in ("world/visuals", "GroundPlane", "hand_camera", "moveit_arm_control",
                 "gripper_base", "gripper_link1", "gripper_link2", "camera_stand_link",
                 "camera_link", "joints/gripper_base_joint", "joints/gripper_joint1",
                 "joints/gripper_joint2", "joints/camera_stand_joint", "joints/camera_link_joint"):
        stage.OverridePrim(ARM + "/" + name).SetActive(False)
    stage.OverridePrim(ARM + "/world/visuals").GetReferences().SetReferences([])
    robot.GetPrim().GetReferences().AddReference("../assets/piper_girpper_D435/piper_girpper_D435.usd")
    mount = robot.AddTranslateOp(opSuffix="mount")
    mount.Set((0, 0, BASE_Z))
    robot.SetXformOpOrder([mount])
    UsdPhysics.FixedJoint.Get(stage, ARM + "/root_joint").CreateLocalPos0Attr((0, 0, BASE_Z))
    apply_wrist_materials(stage)

    # Tool frame coincides with the flange. Local +Z points towards the table during sweeps.
    path = ARM + "/Sweeper"
    flange = ARM + "/link6"
    tool = UsdGeom.Xform.Define(stage, path)
    local = UsdGeom.Xformable(stage.GetPrimAtPath(flange)).GetLocalTransformation()
    tool.AddTranslateOp().Set(local.ExtractTranslation())
    tool.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(local.ExtractRotationQuat())
    UsdPhysics.RigidBodyAPI.Apply(tool.GetPrim())
    UsdPhysics.MassAPI.Apply(tool.GetPrim()).CreateMassAttr(.075)
    box(stage, path + "/Mount", (0, 0, .015), (.028, .034, .030), metal, surface)
    amber = material(stage, "Blade", (.95, .35, .035))
    box(stage, path + "/Blade", (0, 0, TIP - .025), (.003, width, .05), amber, surface)
    joint = UsdPhysics.FixedJoint.Define(stage, ARM + "/joints/sweeper")
    joint.CreateBody0Rel().SetTargets([flange])
    joint.CreateBody1Rel().SetTargets([path])


def ring(stage, name, y, radius, look):
    mesh = UsdGeom.Mesh.Define(stage, "/World/" + name)
    n = 160
    points, indices = [], []
    for i in range(n):
        a = math.tau * i / n
        for r in (radius - .0015, radius + .0015):
            points.append((CENTER + r * math.cos(a), y + r * math.sin(a), TABLE_Z + .0001))
        j = 2 * ((i + 1) % n)
        indices.extend([2*i, 2*i+1, j+1, j])
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([4] * n)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(look)


def build(seed, *, colors=False):
    stage = Usd.Stage.CreateNew(str(COLOR_PATH if colors else PATH))
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    stage.SetTimeCodesPerSecond(60)
    stage.SetEndTimeCode(72000 if colors else 36000)
    physics = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    physics.CreateGravityDirectionAttr((0, 0, -1))
    physics.CreateGravityMagnitudeAttr(9.81)
    settings = PhysxSchema.PhysxSceneAPI.Apply(physics.GetPrim())
    settings.CreateTimeStepsPerSecondAttr(round(1 / DT))
    settings.CreateEnableGPUDynamicsAttr(False)
    settings.CreateEnableCCDAttr(True)
    surface = UsdShade.Material.Define(stage, "/World/Materials/Contact")
    contact = UsdPhysics.MaterialAPI.Apply(surface.GetPrim())
    contact.CreateStaticFrictionAttr(.45)
    contact.CreateDynamicFrictionAttr(.32)
    contact.CreateRestitutionAttr(.12)
    metal = material(stage, "Graphite", (.09, .12, .15))
    gray = material(stage, "Matte", (.56, .59, .62), .85)
    floor = material(stage, "Floor", (.18, .20, .22))
    box(stage, "/World/Floor", (0, 0, -.025), (6, 6, .05), floor, surface)
    box(stage, "/World/Table", (CENTER, 0, TABLE_Z-.015), (.4, .5, .03), gray, surface)
    box(stage, "/World/Pedestal", (CENTER, 0, .365), (.22, .32, .73), metal, surface)
    box(stage, "/World/ArmStand", (0, 0, BASE_Z/2), (.16, .18, BASE_Z), metal, surface)
    arm(stage, surface, metal, .080 if colors else .120)
    red = material(stage, "Red", (.85, .005, .004), .34 if colors else .55)
    blue = material(stage, "Blue", (.008, .105, .80), .34)
    if colors:
        # Overhead image right is world +Y.
        ring(stage, "BlueTarget", -COLOR_OFFSET, COLOR_TARGET, blue)
        ring(stage, "RedTarget", COLOR_OFFSET, COLOR_TARGET, red)
    else:
        ring(stage, "Target", 0., TARGET, red)
    for i, (x, y) in enumerate(layout(seed, colors=colors)):
        sphere = UsdGeom.Sphere.Define(stage, f"/World/Beads/B{i:02d}")
        sphere.CreateRadiusAttr(R)
        sphere.CreateExtentAttr([(-R,)*3, (R,)*3])
        sphere.AddTranslateOp().Set((x, y, TABLE_Z + R + .0001))
        prim = sphere.GetPrim()
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(red if colors and i >= PER_COLOR else blue)
        collide(prim, surface)
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(.0015)
        body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        body.CreateEnableCCDAttr(True)
        body.CreateAngularDampingAttr(4.)
        body.CreateSleepThresholdAttr(.00001)

    camera = UsdGeom.Camera.Define(stage, "/World/Overhead")
    camera.AddTranslateOp().Set((CENTER, 0, TABLE_Z + .8))
    camera.AddRotateZOp().Set(90)
    camera.CreateFocalLengthAttr(24.)
    camera.CreateHorizontalApertureAttr(20.)
    camera.CreateVerticalApertureAttr(15.)
    camera.CreateClippingRangeAttr((.05, 4.))
    eye = (.98, -.86, 1.52)
    target = (.225, 0, .84)
    view = UsdGeom.Camera.Define(stage, "/World/Overview")
    view.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(eye, target, (0, 0, 1)).GetInverse())
    view.CreateFocalLengthAttr(27.)
    stage.GetRootLayer().customLayerData = {"seed": seed, "cameraSettings": {
        "Perspective": {"position": Gf.Vec3d(*eye), "target": Gf.Vec3d(*target)},
        "boundCamera": "/OmniverseKit_Persp"}}
    dome = UsdLux.DomeLight.Define(stage, "/World/Fill")
    dome.CreateIntensityAttr(450)
    key = UsdLux.DistantLight.Define(stage, "/World/Key")
    key.CreateIntensityAttr(1600)
    key.CreateAngleAttr(5)
    key.AddRotateXYZOp().Set(Gf.Vec3f(20, 28, -15))
    behavior = stage.DefinePrim("/World/BeadSweep", "Xform")
    behavior.AddAppliedSchema("OmniScriptingAPI")
    behavior.CreateAttribute("omni:scripting:scripts", Sdf.ValueTypeNames.AssetArray, custom=False).Set(
        Sdf.AssetPathArray([Sdf.AssetPath("../scripts/bead_play.py")]))
    stage.GetRootLayer().Save()
