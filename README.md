# Self-Balancing Wheeled Biped

A design and simulation study for a compact wheeled biped, combining SolidWorks mechanical design, four-bar linkage analysis, and MATLAB/Simulink LQR balance studies with a Simscape Multibody visualization.

> **Scope:** This is a simulation and mechanical-design study. The included demos are not hardware balance tests or full torque-driven, 3D ground-contact simulations.

![SolidWorks model of the wheeled biped](docs/assets/robot_cad.png)

Additional CAD views: [side view](docs/assets/robot_cad_side.png) · [alternate view](docs/assets/robot_cad_rear.png)

## Simulation media

Select a thumbnail to open its video. The collection includes the Simscape CAD motion, the MATLAB linkage app, and the balance and height-change studies.

| Simscape Mechanics Explorer | Simscape CAD motion export |
| --- | --- |
| [![Simscape Mechanics Explorer demo](docs/assets/simscape_explorer_preview.png)](videos/simscape_mechanics_explorer_demo.mp4) | [![Simscape motion demo](docs/assets/simscape_render_preview.png)](videos/Biped_Simscape_Demo.mp4) |

| Linkage geometry app | Balance and drive study |
| --- | --- |
| [![Linkage app demo](docs/assets/linkage_demo_preview.png)](videos/linkage_geometry_app_demo.mp4) | [![Balance study](docs/assets/balance_study_preview.png)](videos/02_balance_drive.mp4) |

| Height-change study |
| --- |
| [![Height study](docs/assets/height_study_preview.png)](videos/03_height_changes.mp4) |

## Project overview

This repository brings together the robot CAD, a cycloidal actuator design, linkage geometry tools, and balance/control simulations. The combined demo computes a reduced-order nonlinear robot response with scheduled LQR control and uses that motion to drive an articulated CAD scene in Simscape. Separate models and studies check the linkage geometry and fixed-height balance behavior.

[Open the MATLAB quick start](SIMULATION_QUICKSTART.txt)

## Design and implementation

- **Mechanical design:** SolidWorks parts and assembly for the wheeled biped, with STEP exports used by the simulation package.
- **Cycloidal actuator:** native SolidWorks part files and STEP exports for the actuator design.
- **Linkage analysis:** MATLAB tools for four-bar forward kinematics, geometry validation, and comparison against a reference configuration.
- **Balance and motion studies:** MATLAB/Simulink models for LQR balance, drive and steering commands, and prescribed changes in leg height.
- **Simscape visualization and checks:** an articulated CAD motion demo and separate closed-linkage and fixed-height balance models.

A URDF was not present in the project folders staged for this review. Add the URDF and its mesh dependencies here if you want that part of the work represented in the public repo.

## Selected results

The linkage app compares the exported CAD geometry with a reference and plots wheel-path deviation. The combined demo logs commanded and simulated drive, steering, height, and balance behavior.

![Four-bar linkage geometry and wheel-path deviation](results/linkage_app.png)

![Recorded simulation metrics](results/biped_demo_results.png)

The included studies report that the analytical and Simscape closed-linkage solutions agree numerically. Selected model outputs:

- Over the 25–62° linkage range, the maximum absolute horizontal wheel offset from the hip is 2.791 mm.
- In the ideal fixed-height balance study, a 5° initial tilt enters and remains within 1° after 0.145 s.
- At the 45° nominal hip angle, the CAD model height is 370.11 mm.
- A slow symmetric height-change case estimates 3.205 N·m per hip; this is not checked against a measured actuator rating.

These are model results, not evidence of manufactured clearance, actuator capacity, or real-world stability. See the model scope table below for assumptions.

## Run the MATLAB project

Requires MATLAB R2024b. The complete models require Simulink, Simscape, Simscape Multibody, and Control System Toolbox. The linkage app and basic geometry calculations use base MATLAB.

1. Open `START_SIMULATION.m` in MATLAB and run it for the combined demo, or open `START_LINKAGE_APP.m` to launch the linkage tool.
2. For setup and the demo timeline, read `SIMULATION_QUICKSTART.txt`.
3. For numerical studies, set MATLAB's current folder to `matlab/`, then run:

```matlab
setup_project
compare_linkages
run_balance_study
run_height_study
```

Other build and validation entry points are in `matlab/`. Building or running the Simscape models may open Mechanics Explorer.

## Model scope

| Artifact | What it checks | Main limitation |
| --- | --- | --- |
| `leg_fk.m`, `validate_linkage.m` | Four-bar geometry, derivatives, and reference sweep | No loads, contact, or collision checks |
| `linkage_simscape.slx` | Explicit closed linkage with prescribed motion | Kinematics check; fixed chassis and zero gravity |
| `balance_simscape.slx` | Fixed-height LQR recovery in a multibody model | Equivalent planar pure-rolling plant, not the full CAD contact robot |
| `run_balance_study.m` | Balance recovery, drive/reverse, and simplified yaw | Ideal state feedback and torque; no slip or roll |
| `run_height_study.m` | Prescribed symmetric height changes and estimated torque | Ideal hips; torque is not validated against actuator capability |
| `biped_demo.slx` | Online reduced-order dynamics and scheduled LQR driving an articulated CAD scene | CAD motion is prescribed; no detailed 3D wheel-ground contact |

## Repository map

| Path | Contents |
| --- | --- |
| `matlab/` | MATLAB source, Simulink and Simscape models, build and run scripts |
| `cad/` | STEP/XML simulation geometry, parameters, and native SolidWorks sources under `cad/solidworks/` |
| `results/` | Plots, CSV logs, metrics, and saved MATLAB study data |
| `videos/` | Rendered simulation demonstrations |
| `docs/` | Report, presentation, learning guide, and images |
| `START_SIMULATION.m` | Entry point for the combined robot demonstration |
| `START_LINKAGE_APP.m` | Entry point for the linkage geometry app |

## Limitations and next steps

The models use idealized control and actuation assumptions. Hardware torque capability, backlash, friction, current limits, collision clearance, print tolerances, state estimation, and closed-loop contact behavior have not been validated. This project package does not show the robot balancing on physical hardware.

Next steps include adding the URDF if it is ready to share, documenting the actuator fabrication status, checking hardware and controller assumptions, and running low-energy hardware commissioning before making physical balance claims.

## Attribution and licensing

This review copy does not assign a license. Review the origin and reuse terms for any third-party parts, reference geometry, or design elements before making the repository public. Add an appropriate license and credits once those terms are confirmed.






