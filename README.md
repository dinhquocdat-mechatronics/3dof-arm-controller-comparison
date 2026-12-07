# 3-DOF Robot Arm — GA-Tuned Fuzzy-PID vs PID, CTC and LQR

![MATLAB](https://img.shields.io/badge/MATLAB-Simulink-0076A8)
![GA](https://img.shields.io/badge/Global%20Optimization-GA-6a3d9a)
![Status](https://img.shields.io/badge/Mechatronics%20Project-HCMUTE%202026-8B0000)

Mechatronics course project (Đồ án Cơ điện tử), HCMUTE, 2026. A 3-DOF articulated arm (R⊥R∥R) with a
camera payload is modelled, then **four controllers — PID, Fuzzy-PID, computed-torque control (CTC) and
LQR — are tuned by a genetic algorithm and compared in Simulink over five scenarios**: nominal
pick-and-place, payload mismatch, sensor noise, an unseen circular path, and joint-space step moves.

![Pick-and-place animation, Fuzzy-PID](matlab/07_result/figures_final/Anim_S1_FuzzyPID.gif)

## Highlights

- Full model chain written and verified step by step: DH kinematics, analytic IK and Jacobian, symbolic
  Euler–Lagrange dynamics, Cartesian LSPB trajectories, Simulink plant, Simscape/URDF export.
- **Model checks:** M(q) symmetric positive definite, Ṁ − 2C skew-symmetric (residual 1.3·10⁻¹¹),
  energy conserved in free motion (drift 3.5·10⁻⁶ J over 3.98 J), and an independent cross-check with
  MATLAB Robotics System Toolbox (inverse dynamics agree within 4.8·10⁻⁵ N·m).
- **Gains tuned by GA** on one trajectory, then tested on trajectories the GA never saw.
- **20 closed-loop simulations** (4 controllers × 5 scenarios), 23 figures and 8 result tables generated
  automatically by one script.

## Robot

| Parameter | Value | Parameter | Value |
|---|---|---|---|
| d₁ (base to shoulder) | 0.257 m | m₁ (upper arm) | 0.605 kg |
| L₁ (upper arm) | 0.250 m | m₂ (forearm) | 0.245 kg |
| L₂ (forearm) | 0.175 m | camera payload (nominal / real) | 0.30 / 0.40 kg |
| Torque limits | 1.5 / 4.0 / 1.5 N·m | Control period | 1 ms |

Link lengths and masses are measured on the physical arm; centres of mass and inertias are estimated
(uniform-rod assumption) until the CAD model is final.

![Robot poses along the pick-and-place path](matlab/07_result/figures_final/Fig23_robot3D_poses.png)

## Controllers

| Controller | Structure | Tuned by GA |
|---|---|---|
| PID | independent joint PID with anti-windup | Kp, Ki, Kd per joint |
| Fuzzy-PID | Sugeno Fuzzy-PD (7×7 MacVicar-Whelan rules, 49 rules) + integral term | input scales K1, K2, output gain K3, Ki per joint |
| CTC | τ = M̂(q)(q̈_d + K_D ė + K_P e) + Ĉq̇ + Ĝ + F̂_v q̇, nominal model | ω_n, ζ |
| LQR | linearised at the home pose, u = u₀ − K(x − x_d), Riccati with S | Q weights |

GA cost: sum of joint RMS errors + 0.002 × torque total variation, on the pick-and-place path plus a
joint-space step path, with 5·10⁻⁴ rad measurement noise during training.

![Fuzzy surface](matlab/07_result/figures_final/Fig07_fuzzy_surface.png)

## Scenarios

| | Path | Condition |
|---|---|---|
| S1 | pick-and-place (Cartesian, LSPB 2-1-2) | nominal model |
| S2 | pick-and-place | real payload 0.40 kg, CTC and LQR still assume 0.30 kg |
| S3 | pick-and-place | encoder noise σ = 10⁻³ rad |
| S4 | circle (not used by the GA) | generalisation |
| S5 | joint-space moves 0 → 1 → −1 rad | transient response |

## Results

RMS tool-point error [mm]:

| | PID | Fuzzy-PID | CTC | LQR |
|---|---|---|---|---|
| S1 nominal | 0.37 | 0.46 | **0.016** | 0.48 |
| S2 payload +33 % | **0.45** | 0.56 | 25.5 | 1.15 |
| S3 sensor noise | 0.41 | 0.47 | **0.021** | 0.48 |
| S4 unseen circle | 0.59 | 0.70 | **0.020** | 0.92 |
| S5 joint steps | 1.27 | 1.55 | **0.069** | 5.32 |

![Summary of RMS errors](matlab/07_result/figures_final/Fig22_summary_RMS.png)

**What the comparison shows**

- **CTC is the most accurate whenever its model is right** (more than 20× smaller error than the others), and it
  also produces the smoothest torque under sensor noise (torque total variation 8.5 against 117–325).
- **CTC fails under payload mismatch**: with a 0.10 kg heavier camera it settles 25 mm off the path,
  because it has no integral action to remove the unmodelled gravity torque. PID and Fuzzy-PID, which
  include an integral term, are barely affected.
- **LQR is only valid near the operating point** where it was linearised: its error grows on the large
  joint moves of S5 (steady-state error about 0.75° on joint 2).
- **Fuzzy-PID did not beat a well-tuned PID** on tracking error in this study. It settles faster on
  joint 2 in S5 (0.78 s against 1.15 s) but tracks the Cartesian paths slightly worse.

![Payload robustness](matlab/07_result/figures_final/Fig19_S2_payload_robustness.png)

All tables are in [`matlab/07_result/tables`](matlab/07_result/tables) and all figures in
[`matlab/07_result/figures_final`](matlab/07_result/figures_final).

## Repository structure

```
matlab/
├── init_project.m          # add the project to the MATLAB path (run first)
├── go_batch.m              # run any script in a background MATLAB -batch process
├── 00_params/              # params.m: single source of robot parameters + test_M0
├── 01_kinematic/           # DH, FK, analytic IK, Jacobian + test_M1
├── 02_dynamic/             # MCQ.m symbolic derivation, M/C/G/T/V, dynamics + test_M2
├── 03_trajectory/          # LSPB 2-1-2, Cartesian paths, joint references
├── 04_ctrl/                # PID, Fuzzy-PD, Fuzzy-PID, CTC, LQR design, GA gains
├── 05_ga/                  # GA search space, cost, fast simulator, metrics, run_ga
├── 06_sim/                 # Simulink model, scenario runner, figures and tables
├── 07_result/              # tables (CSV) and figures (PNG, GIF)
└── 08_simscape/            # URDF export and Robotics System Toolbox validation
```

## How to run

MATLAB with Simulink, Control System Toolbox, Global Optimization Toolbox, Symbolic Math Toolbox,
Robotics System Toolbox (for the validation) and Simscape Multibody (for the URDF import).

```matlab
cd matlab
init_project
test_M0; test_M1; test_M2          % model unit tests (expect "PASS")
build_robot_sim                     % creates 06_sim/robot_sim.slx (once)
test_energy_sim                     % plant energy check in Simulink
run_compare                         % 4 controllers x 5 scenarios -> 07_result/compare_results.mat
make_figures                        % figures and tables
% optional: run_ga                  % re-run the GA (20-60 min per controller)
```

Or everything at once in a background process: `go_batch('06_sim/run_all.m')`.

The gains in `04_ctrl/gains_ga.m` were found with a Python port of `05_ga/sim_fast.m` (difference < 10⁻⁶);
`05_ga/run_ga.m` reproduces the search in MATLAB.

## Status and limitations

- Simulation only; the physical arm is used for dimensions and masses.
- Centres of mass and link inertias are estimates until the CAD model is complete.
- Next step: integral action for CTC, then implementation on the STM32-based controller.

## Author

**Dinh Quoc Dat** — Mechatronics Engineering, HCMUTE · Undergraduate researcher, RATECT Lab
datquocdinh.mechatronics@gmail.com · [LinkedIn](https://www.linkedin.com/in/dinh-quoc-dat-056329415/) ·
[GitHub](https://github.com/dinhquocdat-mechatronics)

---

*Tóm tắt (VI): Đồ án Cơ điện tử — mô hình hoá cánh tay robot 3 bậc tự do, so sánh 4 bộ điều khiển PID,
Fuzzy-PID, CTC và LQR (hệ số tối ưu bằng GA) qua 5 kịch bản mô phỏng trong Simulink. Hình và chú thích
trong thư mục kết quả dùng tiếng Việt.*

## License & use

© 2026 Dinh Quoc Dat. All rights reserved. This is a graded course project at HCMUTE: you may read the code
and cite it, but please do not copy, reuse or submit it as your own work. For any other use, contact the author.
