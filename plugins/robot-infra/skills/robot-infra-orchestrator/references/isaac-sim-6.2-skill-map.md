# Isaac Sim 6.2 (`release/6.2`) Skill Map

Mapping of the 44 upstream Isaac Sim 6.2 skills across 12 categories to `robot-infra` v2 skills:

## `robot-infra-orchestrator`
- `isaac-sim-orchestrator`, `isaac-sim-workflow`, `isaac-sim-validator`, `meta-skills`, `skill-distillation`, `isaac-sim-installation`, `isaac-sim-migration`, `isaac-sim-remote`, `isaac-sim-web-viewer`, `profile-isaac-sim`, `validation-diff-gifs`

## `isaac-sim-scene-sim`
- **Assets & USD**: `isaac-sim-assets`, `urdf-mjcf-to-usd-conversion`, `physx-to-newton-conversion`, `usd-articulation`, `spatial-reasoning`, `usd-pipeline`, `usd-composition-architecture`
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
