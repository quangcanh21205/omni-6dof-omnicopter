# Graph Report - Omni  (2026-12-20)

## Corpus Check
- 117 files · ~98,179 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 136 file(s) not represented in the graph (top: .mat 82, .csv 19, .l 17)
- WARNING: 136 of 253 files seen (54%) have no supported extractor and are missing from this graph entirely. It may look complete while representing only part of the codebase.

## Summary
- 458 nodes · 740 edges · 30 communities (18 shown, 12 thin omitted)
- Extraction: 96% EXTRACTED · 4% INFERRED · 0% AMBIGUOUS · INFERRED: 26 edges (avg confidence: 0.85)
- Token cost unavailable. The agent returned no token usage. The zeros in cost.json are placeholders.
- MATLAB coverage uses 18 checksum-matched source scans and three supplemental source scans. Graphify has no native MATLAB parser. Eleven code files had syntax warnings and 31 yielded no symbols.
- Graph health warning. The raw extraction had 125 dangling endpoint references. All exported edges resolve after graph construction. The undirected graph collapsed 15 repeated edges (also 15 in the directed diagnostic).

## Community Hubs (Navigation)
- Generated C++ Controller
- MATLAB MEX Runtime
- Omnicopter SITL Validation
- C++ Controller Interface
- Offboard Control Loop
- Simulink Dynamics and Tuning
- Model Verification Scenarios
- C++ MEX Gateway
- Omnidirectional Flight Research
- MEX Function Metadata
- Controller Equivalence Tests
- Rotor Allocation Research
- Flight Log Analysis
- Controller Infinity Constants
- Generated Infinity Constants
- BLHeli Motor Control
- Adaptive Trajectory Tracking
- Controller NaN Constants
- Generated NaN Constants
- Contact Inspection Control
- Rotor Axis Design
- ROS 2 Workspace Setup
- Scenario Execution
- SITL Launch Script
- MEX Build Script
- Platform Installation

## God Nodes (most connected - your core abstractions)
1. `Offboard6Dof` - 37 edges
2. `OmniCtrl` - 15 edges
3. `CtrlIn` - 14 edges
4. `build_omnicopter_sim()` - 12 edges
5. `Omnicopter 6-DoF project guide` - 10 edges
6. `Vec3` - 9 edges
7. `OmniCtrl::step()` - 9 edges
8. `run_mil_tests()` - 9 edges
9. `Eight-rotor 6-DoF Omnicopter` - 9 edges
10. `An omni-directional multirotor vehicle` - 8 edges

## Surprising Connections (you probably didn't know these)
- `8012 p1 inversion in SITL` --conceptually_related_to--> `Gazebo MulticopterMotorModel hypothesis`  [AMBIGUOUS]
  PROJECT_STATE.md → graphify-out/converted/Thuyet_Minh_Du_An_Omnicopter_6DoF_337d15a1.md
- `Python and generated C++ SITL results` --references--> `S1 smoothed steps (234 mm RMSE)`  [EXTRACTED]
  graphify-out/converted/Thuyet_Minh_Du_An_Omnicopter_6DoF_337d15a1.md → PROJECT_STATE.md
- `Python and generated C++ SITL results` --references--> `S2 roll hold with incomplete flip`  [EXTRACTED]
  graphify-out/converted/Thuyet_Minh_Du_An_Omnicopter_6DoF_337d15a1.md → PROJECT_STATE.md
- `Python and generated C++ SITL results` --references--> `SIL equivalence across S1–S3 (6.2e-15)`  [EXTRACTED]
  graphify-out/converted/Thuyet_Minh_Du_An_Omnicopter_6DoF_337d15a1.md → PROJECT_STATE.md
- `mexFunction()` --calls--> `omni_ctrl_codegen_terminate()`  [INFERRED]
  simulink/codegen/mex/omni_ctrl_codegen/interface/_coder_omni_ctrl_codegen_mex.c → simulink/codegen/mex/omni_ctrl_codegen/omni_ctrl_codegen_terminate.c

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **ROS 2 odometry to PX4 command flow** — simulink_readme_odometry, simulink_readme_step, simulink_readme_setpoints [EXTRACTED 1.00]

## Communities (30 total, 12 thin omitted)

### Community 0 - "Generated C++ Controller"
Cohesion: 0.08
Nodes (9): argInit_13x1_real_T(), argInit_3x1_real_T(), argInit_4x1_real_T(), argInit_real_T(), main(), main_omni_ctrl_codegen(), omni_ctrl_codegen_initialize(), omni_ctrl_codegen() (+1 more)

### Community 1 - "MATLAB MEX Runtime"
Cohesion: 0.09
Nodes (14): emlrt_marshallOut(), omni_ctrl_codegen_api(), mexFunction(), mexFunctionCreateRootTLS(), omni_ctrl_codegen_mexFunction(), emlrtGetRootTLSGlobal(), emlrtLockerFunction(), omni_ctrl_codegen_initialize() (+6 more)

### Community 2 - "Omnicopter SITL Validation"
Cohesion: 0.09
Nodes (39): Six-axis cascade controller, MATLAB MIL reference (3/3 passed), 8013 mp1 SITL airframe, ROS 2 offboard thrust and torque at 200 Hz, 8012 p1 inversion in SITL, S1 smoothed steps (234 mm RMSE), S2 roll hold with incomplete flip, S3 Lissajous tracking (25.8 mm RMSE) (+31 more)

### Community 3 - "C++ Controller Interface"
Cohesion: 0.08
Nodes (34): omni_ctrl_codegen_initialize(), omni_ctrl_codegen(), omni_ctrl_codegen_init(), CtrlIn, a_ref, p, p_ref, q (+26 more)

### Community 4 - "Offboard Control Loop"
Cohesion: 0.07
Nodes (22): Offboard6Dof, arm_, csv_, ctrl_, cyc_, have_odom_, last_cmd_, nav_ (+14 more)

### Community 5 - "Simulink Dynamics and Tuning"
Cohesion: 0.07
Nodes (22): addFcn(), addPidBank(), build_omnicopter_sim(), omni_alloc(), omni_ctrl_outer(), omni_disturbance(), omni_dynamics(), omni_esc() (+14 more)

### Community 6 - "Model Verification Scenarios"
Cohesion: 0.11
Nodes (24): S1 translation steps (PASS), Sequential XYZ translation steps, Position error decay following each step, Level attitude reference, Rotor thrust responses within plotted limits, S2 position hold during rotation (PASS), Fixed-position reference, Horizontal position excursions during rotation (+16 more)

### Community 7 - "C++ MEX Gateway"
Cohesion: 0.15
Nodes (8): emlrt_marshallOut(), omni_ctrl_codegen_api(), omni_ctrl_codegen_atexit(), omni_ctrl_codegen_initialize(), omni_ctrl_codegen_terminate(), mexFunction(), mexFunctionCreateRootTLS(), unsafe_omni_ctrl_codegen_mexFunction()

### Community 8 - "Omnidirectional Flight Research"
Cohesion: 0.10
Nodes (20): Arbitrary-attitude hover experiments, Control allocation, Decoupled translational and rotational dynamics, Design, Modeling and Control of an Omni-Directional Aerial Vehicle, Eight-rotor configuration optimization, Reversible motor-propeller actuators, Allocation feasibility analysis, Constrained optimal control allocation (+12 more)

### Community 9 - "MEX Function Metadata"
Cohesion: 0.15
Nodes (5): c_emlrtMexFcnResolvedFunctionsI(), emlrtMexFcnProperties(), emlrtMexFcnProperties(), emlrtMexFcnResolvedFunctionsInfo(), double_to_uint64_helper()

### Community 11 - "Controller Equivalence Tests"
Cohesion: 0.23
Nodes (7): minJerk(), omni_refgen(), omni_scenario(), omni_ctrl_codegen(), pid_be(), q2R(), qmul()

### Community 12 - "Rotor Allocation Research"
Cohesion: 0.18
Nodes (11): Design, Modeling, and Geometric Control on SE(3) of a Fully-Actuated Hexarotor for Aerial Interaction, Geometric tracking controller on SE(3), Minimum guaranteed force and torque, Rotor tilt optimization, Twist error dynamics, Coaxial propulsion arrangement, Control allocation matrix rank, Flat and non-flat hexarotor configurations (+3 more)

### Community 14 - "Controller Infinity Constants"
Cohesion: 0.32
Nodes (4): rtGetInf(), rtGetInfF(), rtGetMinusInf(), rtGetMinusInfF()

### Community 15 - "Generated Infinity Constants"
Cohesion: 0.32
Nodes (4): rtGetInf(), rtGetInfF(), rtGetMinusInf(), rtGetMinusInfF()

### Community 17 - "BLHeli Motor Control"
Cohesion: 0.33
Nodes (6): Demagnetization compensation, ESC telemetry, Extended DShot telemetry, Motor direction, Operation manual for BLHeli_32 ARM, Regenerative braking

### Community 18 - "Adaptive Trajectory Tracking"
Cohesion: 0.33
Nodes (6): Adaptive iterative learning control, Composite energy function analysis, Decoupled translational dynamics, Flight experiments, MATLAB and software-in-the-loop simulations, Trajectory Tracking Control of Fully Actuated Hexarotor UAVs With Adaptive Iterative Learning: From Theory to Application

### Community 21 - "Contact Inspection Control"
Cohesion: 0.40
Nodes (5): Admittance interaction control, Arm swing disturbance rejection, PID tracking comparison, Robust Sliding Mode and Admittance Control of Underactuated Aerial Manipulators for Contact-Based Inspection, Sliding mode motion control

### Community 22 - "Rotor Axis Design"
Cohesion: 0.90
Nodes (4): design_rotor_axes(), isoResiduals(), rotorTorques(), sph2unit()

## Ambiguous Edges - Review These
- `8012 p1 inversion in SITL` → `Gazebo MulticopterMotorModel hypothesis`  [AMBIGUOUS]
  graphify-out/converted/Thuyet_Minh_Du_An_Omnicopter_6DoF_337d15a1.md · relation: conceptually_related_to

## Knowledge Gaps
- **97 isolated node(s):** `p_ref`, `v_ref`, `a_ref`, `w_ref`, `q_ref` (+92 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 181 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **12 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Offboard6Dof` connect `Offboard Control Loop` to `ROS 2 Offboard Node`, `C++ Controller Interface`?**
  _High betweenness centrality (0.093) - this node is a cross-community bridge._
- **Are the 2 inferred relationships involving `OmniCtrl` (e.g. with `.compute_and_pub()` and `.loop()`) actually correct?**
  _`OmniCtrl` has 2 INFERRED edges - model-reasoned connections that need verification._
- **What connects `p_ref`, `v_ref`, `a_ref` to the rest of the system?**
  _97 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Generated C++ Controller` be split into smaller, more focused modules?**
  _Cohesion score 0.08246753246753247 - nodes in this community are weakly interconnected._
- **Why does `offboard_6dof_cpp executable` connect `Omnicopter SITL Validation` to `C++ Controller Interface`?**
  _High betweenness centrality (0.073) - this node is a cross-community bridge._
- **Should `MATLAB MEX Runtime` be split into smaller, more focused modules?**
  _Cohesion score 0.09049773755656108 - nodes in this community are weakly interconnected._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `8012 p1 inversion in SITL` and `Gazebo MulticopterMotorModel hypothesis`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._