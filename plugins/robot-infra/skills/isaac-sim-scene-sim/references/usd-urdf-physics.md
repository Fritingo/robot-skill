# USD, URDF/MJCF Import & PhysicsScene

## 1. Stage & `PhysicsScene` First

A missing `UsdPhysics.Scene` is the top cause of first-play hangs. Always define it before
spawning dynamic bodies or pressing play:

```python
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.Xform.Define(stage, "/World")

scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
scene.CreateGravityMagnitudeAttr().Set(9.81)
px_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
px_scene.CreateEnableCCDAttr().Set(True)
px_scene.CreateEnableStabilizationAttr().Set(True)
px_scene.CreateSolverTypeAttr().Set("TGS")
px_scene.CreateTimeStepsPerSecondAttr().Set(60)
```

## 2. Static Ground & Dynamic Bodies

- Static ground: apply `UsdPhysics.CollisionAPI` only (never `RigidBodyAPI`). Add `TranslateOp`
  before `ScaleOp` so scale does not distort translation.
- Dynamic bodies: apply `UsdPhysics.CollisionAPI`, `UsdPhysics.RigidBodyAPI`, and
  `UsdPhysics.MassAPI`.

## 3. URDF / XACRO / MJCF Import

- **XACRO**: expand with `xacro` CLI first (or import from a running `robot_state_publisher`), then
  import the resulting URDF.
- **URDF**: use `isaacsim.asset.importer.urdf` (`URDFImporter`, `URDFImporterConfig`; select `variantSet "Physics" = "physx"` on the imported root prim). Enable `fix_base` for fixed-base manipulators; disable for mobile bases.
- **MJCF**: use `isaacsim.asset.importer.mjcf` (`MJCFCreateImportConfig`, `MJCFParseFile`).
- **Verification**: after import, verify USD loads with no missing references, `PhysicsScene`
  exists, and the robot holds its resting pose for 200 frames with finite velocities.
