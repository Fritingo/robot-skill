# Isaac Sim 6.2 Skill Map (`main` 42 Skills / `release/6.2` 44 Skills)

Mapping of upstream NVIDIA Isaac Sim skills across 12 categories to `robot-infra` v3 skills.
Note: `isaac-sim-web-viewer` and `physx-to-newton-conversion` were removed on `main` (42 public skills) vs `release/6.2` (44 skills).

## `robot-infra-orchestrator`
- `isaac-sim-orchestrator`, `isaac-sim-workflow`, `isaac-sim-validator`, `meta-skills`, `skill-distillation`, `isaac-sim-installation`, `isaac-sim-migration`, `isaac-sim-remote`, `profile-isaac-sim`, `validation-diff-gifs`
- (`release/6.2` only: `isaac-sim-web-viewer`)

## `isaac-sim-scene-sim`
- **Assets & USD**: `isaac-sim-assets`, `urdf-mjcf-to-usd-conversion`, `usd-articulation`, `spatial-reasoning`, `usd-pipeline`, `usd-composition-architecture` (`release/6.2` only: `physx-to-newton-conversion`)
- **Physics & Sensors**: `physics-simulation`, `isaac-sim-sensor`, `isaac-camera`
- **Rendering**: `isaac-sim-rendering`, `isaac-sim-headless-deployment`

## `isaac-sim-autonomy-sdg`
- **Navigation**: `navigation-primitives`, `occupancy-map`, `isaac-sim-robot-navigation`, `mobility-gen`
- **Manipulation**: `manipulation-ik`, `motion-generation`
- **SDG & Action/Event Data**: `data-collection-sim`, `action-and-event-data-generation`, `actor-sdg-sweep-config`, `actor-sdg-generate-lighting-variations`, `object-bin-packing`, `generate-incident-config`, `run-incident-events`, `vlm-scene-captioning`, `behavior-tree-generation`, `place-camera-max-coverage`, `place-camera-aim-at`, `calibrate-metropolis-camera`

## `ros2-isaac-bridge-ops`
- `isaac-sim-ros-workspaces`, `isaac-sim-ros2-bridge`

## `robot-infra-troubleshooting`
- `isaac-sim-troubleshooting`
