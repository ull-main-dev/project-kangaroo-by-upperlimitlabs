# Project Kangaroo by Upper Limit Labs

An **open-software, sim-first legged robotics platform**. We're starting with a 4-DOF walker and scaling to a dynamic, backflipping biped powered by 3D-printed actuators. Firmware, the Python SDK, MuJoCo digital twins, experiments and curriculum are open source. Ready-to-build hardware kits are available from Upper Limit Labs.

| Folder | What |
|---|---|
| [`claw-4dof/`](claw-4dof/README.md) | **Project 1: 4-DOF Claw**, Kangaroo's first sub-project. ESP32-S3 firmware, Wi-Fi control, MuJoCo digital twin, calibration, pick-and-place demo |
| [`website/`](website/index.html) | Project website |
| [`upper-limit-labs-project-kangaroo-master-plan.md`](upper-limit-labs-project-kangaroo-master-plan.md) | Roadmap: R1 walker → R1.1 active vision → R1.5 hop rig → R2 dynamic jumping |

## Quick start (no hardware needed)

```bash
cd claw-4dof/sim
uv sync
uv run claw run --demo     # watch the claw's digital twin pick and place a cube
```

## Licenses

- Code, firmware, simulation and experiments: [Apache 2.0](LICENSE)
- Documentation, guides and curriculum: CC BY 4.0

All timelines are tentative.
