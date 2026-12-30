<div align="center">

# KyntriX

**A browser-based 3D robotics simulator for solving inverse kinematics, inspecting coordinate frames and planning serial-arm motion.**

![TypeScript](https://img.shields.io/badge/TypeScript-3178C6?style=flat-square&logo=typescript&logoColor=white)
![React](https://img.shields.io/badge/React-20232A?style=flat-square&logo=react)
![Three.js](https://img.shields.io/badge/Three.js-222222?style=flat-square&logo=threedotjs)
![Vitest](https://img.shields.io/badge/Vitest-365314?style=flat-square&logo=vitest&logoColor=white)

**[Launch live demo](https://kyntrix.in.net/)** · [Walkthrough](#visual-walkthrough) · [Engineering](#engineering-and-mathematics) · [Run locally](#getting-started)

![KyntriX showing the six-axis PUMA 560 with joint frames and end-effector coordinates](docs/screenshots/puma-560.png)

</div>

## Overview

Can an arm reach a point **with the tool facing the required direction**? Can it maintain that orientation along a straight path? KyntriX lets you investigate both questions on the same robot, from individual joint transforms to a sampled trajectory.

Students can trace a Denavit–Hartenberg (DH) table through to the rendered arm. Robotics engineers can compare inverse kinematics (IK) solutions, inspect joint limits and locate failed waypoints. The viewport and solver share a forward kinematics (FK) implementation, so a candidate pose can be checked against the same transform chain that draws it.

| Capability | Implementation |
| --- | --- |
| [42 built-in models](src/data/robots/robotsCatalog.json) | 22 named robots including the ABB IRB 120, KUKA KR5, Stanford arm and PUMA 560, plus 20 educational chains spanning 1–7 degrees of freedom |
| [Custom arms](src/features/custom/CustomRobotCreator.tsx) | Combine up to 8 revolute or prismatic joints, edit DH parameters and limits, and import or export JSON |
| [Interactive 3D](src/features/viewport/Viewport3D.tsx) | Jog joints, orbit the model, toggle link meshes and coordinate frames, and trace the tool path |
| [Inverse kinematics](src/robotics/ik/ikPipeline.ts) | Analytical planar 3R, SCARA and spherical-wrist 6R solvers, plus numerical damped least squares |
| [Motion planning](src/robotics/trajectories) | Joint and Cartesian paths with cubic, quintic or trapezoidal velocity profiles |
| [Playback and telemetry](src/features/analysis/AnalysisStudio.tsx) | Scrub through motion, compare joint position, velocity and acceleration, inspect tool coordinates and manipulability, and export CSV |

## Visual walkthrough

**Try a pose round trip.** Open the [simulator](https://kyntrix.in.net/), move the PUMA 560 with **Joint Jogger**, then open **IK Target Solver** and sync the current end-effector pose. Solve for that target and compare the resulting tool pose with the original. Different joint angles can produce the same pose.

| Choose a robot | Set an IK target |
| --- | --- |
| [![Robot catalog with model and joint-count filters](docs/screenshots/robot-catalog.png)](docs/screenshots/robot-catalog.png) | [![PUMA 560 with the Cartesian target controls open](docs/screenshots/puma-target.png)](docs/screenshots/puma-target.png) |
| Filter the library by joint count or switch to a skeleton. | Move the target gizmo or enter a pose. Try position-only IK to relax the orientation constraint. |
| **Plan a move** | **Inspect the result** |
| [![Joint targets, quintic profile and playback timeline](docs/screenshots/trajectory-planner.png)](docs/screenshots/trajectory-planner.png) | [![Six joint position curves with a playback cursor](docs/screenshots/trajectory-telemetry.png)](docs/screenshots/trajectory-telemetry.png) |
| Choose a duration and motion profile in **Trajectory Analysis**. | Follow the time cursor to compare how each joint moves. |

<details>
<summary><strong>Explore DH frames, transformation matrices, workspace sampling and optimization</strong></summary>

| DH Simulation Studio | Matrices A & T |
| --- | --- |
| [![Joint controls beside a framed skeleton](docs/screenshots/dh-studio.png)](docs/screenshots/dh-studio.png) | [![Relative and cumulative transforms with pose decomposition](docs/screenshots/transform-matrices.png)](docs/screenshots/transform-matrices.png) |
| Sweep a joint and follow its downstream frames. | Compare a link transform with the cumulative transform from the base. |
| **Workspace Studio** | **SMA-BFGS IK Solver** |
| [![Sampled reachable positions around a KUKA arm](docs/screenshots/workspace-3d.png)](docs/screenshots/workspace-3d.png) | [![PUMA 560 geometry and optimization target](docs/screenshots/sma-bfgs-studio.png)](docs/screenshots/sma-bfgs-studio.png) |
| Inspect the distribution of sampled tool positions. | Define a target and examine the search and refinement stages. |

</details>

## Engineering and mathematics

### From joint coordinates to the tool pose

The [DH evaluator](src/robotics/dh/dhTransform.ts) adds the joint coordinate and offset to $\theta_i$ for a revolute joint or $d_i$ for a prismatic joint. The kinematics core uses radians and metres. With optional base and tool transforms, [forward kinematics](src/robotics/kinematics/forwardKinematics.ts) computes

$$
T_{\mathrm{world,tool}} = T_{\mathrm{base}} \left(\prod_{i=1}^{n} A_i(q_i)\right) T_{\mathrm{offset}}.
$$

The engine retains the intermediate frames. This lets the matrix inspector show where a convention or offset changes the chain, even when the final tool position alone is ambiguous.

<details>
<summary>Standard and modified DH transform order</summary>

Using $R$ for rotation and $D$ for translation, the standard convention applies

$$
A_i = R_z(\theta_i) D_z(d_i) D_x(a_i) R_x(\alpha_i).
$$

Craig’s modified convention applies

$$
A_i = R_x(\alpha_{i-1}) D_x(a_{i-1}) R_z(\theta_i) D_z(d_i).
$$

The modified convention moves the fixed X transform ahead of the joint motion. FK accounts for that shift when extracting the joint axes used by the Jacobian.

</details>

### Solving and checking an inverse pose

The [IK pipeline](src/robotics/ik/ikPipeline.ts) checks the arm geometry before selecting an analytical solver. Position-only requests go directly to numerical IK. For a full pose, the numerical solver can also recover when a spherical-wrist solution fails validation.

The [damped least-squares solver](src/robotics/ik/numericalIK.ts) computes a joint update from the task error $e$ and Jacobian $J$ by solving

$$
(J^\top J + \lambda^2 I)\,\Delta q = J^\top e.
$$

Damping increases at low manipulability to reduce large updates near singularities. The solver also limits each step and enforces joint bounds. The [validator](src/robotics/ik/ikValidation.ts) checks finite values and limits, recomputes FK and measures the remaining pose error. Its [default tolerances](src/robotics/math/constants.ts) are **0.1 mm** for position and **0.001 rad** for orientation when required. These are numerical acceptance criteria, not physical accuracy measurements.

<details>
<summary>How dexterity and the experimental SMA-BFGS solver work</summary>

The [geometric Jacobian](src/robotics/kinematics/jacobian.ts) maps joint rates to linear and angular tool velocity. For arms with up to three joints, the dexterity calculation uses the translational rows. Larger chains use the full Jacobian. A Jacobi eigensolver obtains singular values from the task matrix times its transpose. Their active product gives manipulability, and the ratio of the largest to smallest active value gives the condition number.

The separate [SMA-BFGS studio](src/robotics/ik/smaBfgs/smaBfgsSolver.ts) uses the Slime Mould Algorithm for population-based search, followed by BFGS quasi-Newton refinement. The [solver notes](docs/SMA_BFGS_IK_SOLVER.md) describe the objective and convergence diagnostics.

</details>

### Why a reachable endpoint can still produce an invalid path

[Joint interpolation](src/robotics/trajectories/jointTrajectory.ts) scales the displacement between two configurations. For the [quintic profile](src/robotics/trajectories/scalarProfiles.ts), velocity and acceleration vanish at both endpoints.

$$
q(t)=q_0+(q_f-q_0)(10u^3-15u^4+6u^5),\qquad u=t/T.
$$

A [Cartesian move](src/robotics/trajectories/cartesianTrajectory.ts) instead interpolates position along a line and orientation with quaternion SLERP. Each IK solve starts from the previous configuration to encourage continuity. An intermediate pose can violate a joint limit even when both endpoints are reachable. KyntriX records failed sample indices and [blocks playback](src/state/robotStore.ts) of invalid paths.

## System architecture

```mermaid
flowchart TD
    Models["Robot JSON and custom DH input"] --> Store["Zustand robot store"]
    UI["React controls and studios"] <--> Store
    Store <--> IK["IK worker or synchronous solver"]
    Store --> Plan["Trajectory generation"]
    Plan --> IKCore["IK pipeline"]
    IK --> IKCore
    IKCore --> Math["DH, FK and Jacobian"]
    Store --> Math
    UI <--> WS["Workspace worker"]
    WS --> Math
    Math -->|Frame transforms| Scene["Three.js scene"]
    Store -->|Playback state| Scene
    Plan -->|Sampled states| Charts["Telemetry plots"]
```

- **Model loading.** The [catalog loader](src/data/robots/index.ts) bundles six definitions and loads others on demand. [RobotScene](src/simulation/RobotScene.ts) applies frame matrices to link nodes and supports both STL geometry and procedural skeletons.
- **Interactive solving.** The [store](src/state/robotStore.ts) dispatches IK requests to a Web Worker when available. Trajectory generation also calls the IK pipeline directly, so dense Cartesian paths can still occupy the main thread.
- **Workspace sampling.** A [dedicated worker](src/workers/workspaceWorker.ts) evaluates FK on a joint grid. With $r$ samples per joint and $n$ joints, the cost grows as $r^n$. The worker reduces resolution to fit a **500,000-point** default budget. For six joints, a requested 10 samples per joint becomes 8, yielding 262,144 configurations.

## Technology stack

| Technology | Role |
| --- | --- |
| TypeScript, React 19, Tailwind CSS 4 | Typed robot definitions, controls and analysis studios |
| Zustand | Shared joint state, solver results and playback controls |
| Three.js, WebGL | 3D rendering, camera controls, mesh transforms and target manipulation |
| Web Workers | Interactive IK and workspace sampling |
| KaTeX, Supabase | Mathematical notation and optional account services |
| Vite 8, Vite PWA plugin | Development server, production bundles and service worker |
| Vitest, jsdom, Oxlint | Numerical tests, browser-oriented tests and static checks |

## Getting started

Use Node.js 22.12 or newer on a supported LTS line, npm and a WebGL 2 browser. The core simulator runs without Supabase credentials.

```bash
git clone https://github.com/maddeladineshkumar/KyntriX.git
cd KyntriX
npm ci
npm run dev
```

Open the URL printed by Vite, normally [localhost:5173](http://localhost:5173). The default model is the six-axis PUMA 560.

| Command | Purpose |
| --- | --- |
| `npm test` | Run the Vitest suite once |
| `npm run lint` | Check source and tests with Oxlint |
| `npm run build` | Run the TypeScript project build and generate `dist/` |
| `npm run preview` | Serve the production build locally, normally on port 4173 |

The verified run passed **381 tests across 60 files**. Start with [FK/IK round trips](tests/ik/roundtrip.test.ts), [Jacobian checks](tests/kinematics/jacobian.test.ts), [trajectory tests](tests/trajectories) and [workspace sampling](tests/simulation/workspaceWorker.test.ts).

<details>
<summary>Optional services and deployment</summary>

For hosted authentication, see [.env.example](.env.example), the [Supabase client](src/lib/supabase.ts) and [database setup](supabase). Use only browser-safe values for Vite client variables. Keep local environment files out of version control.

For Vercel or Netlify, use `npm run build` and publish `dist/`. The [GitHub Pages workflow](.github/workflows/deploy.yml) runs installation, tests and the build on pushes to `main`. Select GitHub Actions as the Pages source to use it. Static hosting serves the frontend only.

</details>

## Project structure

| Path | What to look for |
| --- | --- |
| [src/data](src/data) · [public/models](public/models) | Robot schemas, catalog definitions and link geometry |
| [src/robotics](src/robotics) | Linear algebra, DH transforms, FK, IK and trajectory algorithms |
| [src/state](src/state) · [src/workers](src/workers) | Simulation state, persistence and background computation |
| [src/features](src/features) · [src/simulation](src/simulation) | React studios, scene graph, coordinate frames, traces and gizmos |
| [src/server](src/server) · [api](api) | Learning exercises, challenge scoring, analytics and API routing |
| [tests](tests) · [docs](docs) | Automated checks, design notes and validation reports |

For a deeper review, compare the [PUMA 560 verification report](docs/kinematics_report.md) with the [six-axis skeleton audit](docs/6DOF_DH_FK_IK_VALIDATION.md). The [requirements document](docs/PRD.md) records design goals.

## Limitations and future work

- **Kinematic scope.** A successful trajectory does not certify collision clearance, actuator torque or payload capacity. Collision checks and model-specific dynamic limits would be needed before considering hardware execution.
- **Sampled reachability.** Gaps in a workspace cloud can reflect grid spacing. Adaptive refinement near boundaries would help distinguish sparse coverage from unreachable regions.
- **Local convergence.** A failed numerical solve can depend on the seed. A useful extension would compare alternative seeds at failed waypoints and flag abrupt changes between IK branches.

## Author

**M. Dinesh Kumar** · [GitHub](https://github.com/maddeladineshkumar) · [LinkedIn](https://www.linkedin.com/in/maddeladineshkumar/)

KyntriX draws inspiration from RoboAnalyzer, developed at IIT Delhi.
