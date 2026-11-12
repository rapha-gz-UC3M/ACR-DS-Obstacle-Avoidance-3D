# 3D Obstacle Avoidance and Control using Dynamical Systems

**Final lab project · Robot Control Architectures · Universidad Carlos III de Madrid (academic year 2026-27)**

Reactive control of a 7-DOF arm (KUKA LWR 4+) with **autonomous dynamical systems** $\dot{x} = f(x)$ learned from demonstrations, with **3D obstacle avoidance by modulation** of the velocity field: no trajectory replanning, and global convergence to the attractor guaranteed by Lyapunov.

The project brings the course's two lab exercises together and takes them to 3D:
- **exercise 1** (*learning*): learning a stable LPV-DS with PC-GMM;
- **exercise 2** (*obstacle*): modulating the DS around obstacles with the reference-point matrix (CEM) of Huber et al.

Exercise 2 was in Python and 2D only. Here it has been ported to MATLAB and extended to 3D.

![MATLAB](https://img.shields.io/badge/MATLAB-R2016b%2B-orange) ![License](https://img.shields.io/badge/license-GPL--3.0-blue)

<p align="center">
  <img src="docs/img/demo_E3.gif" width="49%" alt="E3: capsule and concave L-shaped wall"/>
  <img src="docs/img/demo_E2.gif" width="49%" alt="E2: dynamic obstacle"/>
</p>
<p align="center"><i>Left: the arm goes around a tilted capsule and a concave L-shaped wall (E3). Right: it avoids a box that moves across the table while rotating (E2).</i></p>

**Report:** [`docs/memoria/memoria.pdf`](docs/memoria/memoria.pdf) (Spanish version: [`memoria_es.pdf`](docs/memoria/memoria_es.pdf)) · **Demo video:** [Google Drive folder](https://drive.google.com/drive/folders/1UEdFEteQnF_4jjAYp-ksQAhOEcohuSER) (UC3M accounts)

---

## Contents
1. [What it does](#what-it-does)
2. [Installation and usage](#installation-and-usage)
3. [Repository structure](#repository-structure)
4. [Mapping to the assignment](#mapping-to-the-assignment)
5. [Mathematical formulation](#mathematical-formulation)
6. [Scenarios and results](#scenarios-and-results)
7. [Visualisation: 3D viewer, videos and .glb models](#visualisation-3d-viewer-videos-and-glb-models)
8. [Limitations](#limitations)
9. [Use of generative AI and third-party code](#use-of-generative-ai-and-third-party-code)
10. [References](#references)

---

## What it does

```mermaid
flowchart LR
    A["3D demonstrations<br/>(KUKA LWR)"] --> B["PC-GMM"]
    B --> C["Stable LPV-DS f(x)<br/>(P-QLF)"]
    C --> D["CEM modulation<br/>M(x) = E D E⁻¹<br/>(exercise 2)"]
    O["3D obstacles<br/>Γ(x), n(x), reference point"] --> D
    K["Keyboard (interactive E2)<br/>arrows → obstacle velocity"] --> O
    D --> E["Smoothed, saturated ẋ_mod<br/>‖M f‖ ≤ ‖f‖, ‖dv/dt‖ ≤ a_max, ‖ẋ‖ ≤ v_max"]
    E --> F["Inverse kinematics<br/>q̇ = J† [ẋ_mod ; ω] + N q̇₀"]
    R["Orientation DS<br/>SO(3)"] --> F
    G["Repulsion of the<br/>arm body"] --> F
    F --> H["7-DOF LWR arm<br/>(Robotics Toolbox)"]
```

1. **Learns** a globally stable nonlinear dynamical system (LPV-DS) from real demonstrations recorded on a KUKA LWR (the *via-point* dataset from `ds-opt`).
2. **Models 3D obstacles** (spheres, ellipsoids, rounded boxes, capsules and concave shapes built by composition) through their distance function $\Gamma(x)$.
3. **Modulates** the DS velocity near the obstacles to go around them, also when they move or rotate, as in exercise 2:
   - reference-point matrix (CEM), which avoids the local minima of the original orthogonal matrix (OEM);
   - weighted interpolation of velocity magnitude and direction between obstacles.
4. **Controls the arm**, using the DS as the end-effector trajectory generator: differential inverse kinematics with real joint limits, orientation control in SE(3), and whole-arm avoidance thanks to its redundancy.
5. **Smooths the velocity**: the gripper does not speed up while skirting an obstacle (the magnitude of $M f$ never exceeds $\lVert f\rVert$) and the commanded velocity is acceleration-limited.
6. **Interactive mode:** in E2 you can move the dynamic obstacle with the **keyboard arrow keys** while the arm avoids it in real time.
7. **Extra:** passive impedance controller with the full robot dynamics, able to absorb external pushes.

---

## Installation and usage

### Requirements
- **MATLAB R2016b or later.**
- Toolboxes: **Statistics and Machine Learning** (`pdist`, for PC-GMM) and **Optimization** (`fmincon`, for the matrix P of the Lyapunov function). Without the Optimization Toolbox the code still works, with P = I.
- Nothing else to install: YALMIP, PENLAB, SeDuMi, ds-opt, phys-gmm and Robotics Toolbox 9.10 are included in [`third_party/`](third_party/README.md).

### Running
```bash
git clone https://github.com/rapha-gz-UC3M/ACR-DS-Obstacle-Avoidance-3D.git
```
1. Open MATLAB in the repository folder.
2. Run **`main.m`** (F5), or section by section with Ctrl+Enter. The script sets up the paths itself by calling `setup_paths.m`.
3. Figures, videos and 3D models are saved in `resultados/`.

### Options (section 1 of `main.m`)

| Option | Values | What it does |
|---|---|---|
| `DS_TIPO` | `'lpvds'` / `'lineal'` | Learned nonlinear DS or linear DS $\dot x = A(x - x^*)$ |
| `APRENDER_DS` | `true` / `false` | Learn the LPV-DS (PC-GMM + P-QLF) or use the pre-learned model from `ds-opt/models`. If learning fails, the pre-learned model is used automatically |
| `DATASET`, `TRAYECTORIAS`, `SUBMUESTREO` | | Demonstrations used (default `3D_viapoint_3.mat`, trajectories 1, 3, 5, 7 and 9) |
| `ESCENARIOS` | subset of `[0 1 2 3 4]` | Arm simulations to run |
| `ANIMAR` | `true` / `false` | 3D animation of each scenario |
| `ESTILO_ROBOT` | `'toolbox'` / `'solido'` | Arm drawn with the toolbox `robot.plot` or with cylinders of the real radius |
| `INTERACTIVO` | `true` / `false` | 3D viewer after each animation (rotate camera, pause, time slider) |
| `GUARDAR_VIDEO` | `true` / `false` | Record an `.mp4` of each animation |
| `EXPORTAR_GLB` | `true` / `false` | Export each scenario as an animated 3D `.glb` model + `.html` viewer |
| `E2_TECLADO` | `true` / `false` | At the end, E2 in real time: the moving obstacle is controlled with the arrow keys (see [Interactive E2](#interactive-e2-moving-the-obstacle-with-the-arrow-keys)) |
| `V_MAX` | m/s | Saturation of the end-effector Cartesian velocity |
| `METODO_MOD` | `'CEM'` / `'OEM'` | Modulation matrix: reference-point based (exercise 2, default) or orthogonal (Khansari-Zadeh & Billard, 2012) |

**Run time:** the kinematic scenarios (E0–E3) take a few seconds each. E4 integrates the full dynamics (`robot.accel`) and takes 1 to 3 minutes. With `INTERACTIVO = true` the script waits for you to press **Continue** in each viewer. With `E2_TECLADO = true`, the interactive E2 window stays open at the end until you press **Q**.

---

## Repository structure

File and function names are in Spanish (as in the course material); code comments, messages and figures are in English.

```
.
├── main.m                        Main script: reproduces ALL figures and simulations
├── setup_paths.m                 Adds src/ and third_party/ to the path
├── src/
│   ├── ds/                       Dynamical systems
│   │   ├── load_3D_demos.m           loading the 3D demonstrations
│   │   ├── learn_lpvds_3D.m          LPV-DS learning (PC-GMM + P-QLF)
│   │   ├── crear_ds_lineal.m         linear DS  ẋ = A(x − x*)
│   │   ├── integrar_ds.m             4th-order Runge-Kutta integration of a DS
│   │   ├── analizar_estabilidad.m    Lyapunov: analytical and empirical proof
│   │   └── ds_orientacion.m          orientation DS on SO(3)
│   ├── obstaculos/               Obstacle modelling and modulation
│   │   ├── crear_obstaculo.m         superellipsoid, capsule, composite (concave), reference point
│   │   ├── gamma_obstaculo.m         Γ(x), normal n(x), reference direction r(x) and distance
│   │   ├── estado_obstaculo.m        pose c(t), R(t) and velocities of moving/rotating obstacles
│   │   ├── mov_oscilante.m           back-and-forth trajectory x_obs(t)
│   │   ├── ds_modulado.m             CEM/OEM, interpolation between obstacles, saturation (port of exercise 2)
│   │   └── puntos_alrededor.m        starting points above/below/at the sides
│   ├── robot/                    Arm model
│   │   ├── crear_robot_lwr.m         KUKA LWR 4+ (D-H, dynamics, real limits)
│   │   ├── ik_dls.m                  numerical inverse kinematics (initial configuration)
│   │   ├── error_orientacion.m       axis-angle error log(R_d Rᵀ)
│   │   ├── puntos_brazo.m            points on the links
│   │   └── repulsion_brazo.m         repulsion of the arm body
│   ├── control/                  Controllers and simulation
│   │   ├── simular_robot_cinematico.m  q̇ = J† [ẋ_mod; ω] + N q̇₀, acceleration limit (E0–E3)
│   │   ├── controlador_pasivo_ds.m     DS-based passive impedance
│   │   └── simular_robot_ds.m          dynamic simulation (E4)
│   └── visualizacion/            Figures, animation and 3D export
│       ├── figura_trayectorias.m     nominal vs modulated DS from several points
│       ├── figura_oem_cem.m          OEM vs CEM comparison (local minima)
│       ├── graficas_escenario.m      summary figure of each scenario
│       ├── animar_simulacion.m       animation + interactive 3D viewer
│       ├── simulacion_interactiva.m  real-time E2 with the obstacle moved by keyboard
│       ├── dibujar_obstaculo.m  dibujar_brazo.m  dibujar_brazo_solido.m  dibujar_gmm3D.m
│       ├── exportar_glb.m            glTF 2.0 (.glb) exporter + HTML viewer
│       ├── mallas_obstaculo.m
│       └── guardar_figura.m          saves figures as PNG
├── third_party/
│   ├── README.md                 Origin and licences of the dependencies
│   └── exercise1_learning/       Lab package (unmodified)
├── docs/
│   ├── img/                      Figures and GIFs of this README (reference run)
│   └── memoria/                  Report as PDF and its LaTeX source (memoria.tex + img/)
├── resultados/                   Output of main.m (ignored by git)
├── LICENSE
└── README.md
```

---

## Mapping to the assignment

### Mandatory requirements (up to 8.0)

| Requirement | Implementation | Evidence |
|---|---|---|
| **2.1** Autonomous DS $\dot x = f(x)$ in $\mathbb{R}^3$ | `src/ds/learn_lpvds_3D.m` (nonlinear), `src/ds/crear_ds_lineal.m` (linear) | Fig. 1 |
| **2.1** Lyapunov stability, analytical and empirical | `src/ds/analizar_estabilidad.m` | Fig. 2 |
| **2.2** 3D obstacle with $\Gamma(x) \ge 1$ | `src/obstaculos/gamma_obstaculo.m`, `crear_obstaculo.m` | Fig. 3 |
| **2.2** Normal $n = \nabla\Gamma$ and orthonormal basis $[n, e_1, e_2]$ | `gamma_obstaculo.m` (gradient), `ds_modulado.m` (`base_tangente`) | |
| **2.3** $M(x) = E D E^{-1}$, $D = \mathrm{diag}(\lambda_1,\lambda_2,\lambda_3)$, $\dot x_{mod} = M f(x)$ | `src/obstaculos/ds_modulado.m`, with orthogonal $E$ (OEM) or reference-point $E$ (CEM) | Fig. 5 |
| **2.4** 3D scene with attractor, surface and ≥ 5 trajectories (above, below, sides) | `src/visualizacion/figura_trayectorias.m` | Fig. 3: 8 trajectories |
| **2.4** Arm control with $\dot q = J^\dagger(q)\,\dot x_{mod}$ | `src/control/simular_robot_cinematico.m` | Scenarios E0–E3 |

### Extras (up to +3.0)

| Level | Extra | Implementation | Evidence |
|---|---|---|---|
| L1 | Multiple obstacles: interpolation of magnitude and direction weighted by $\Gamma$ (exercise 2, extended to 3D) | `ds_modulado.m` | Fig. 4, E1, E3, E4 |
| L1 | Dynamic obstacle with a continuous trajectory $x_{obs}(t)$ that also rotates (linear and angular velocity) | `mov_oscilante.m`, `estado_obstaculo.m`, `ds_modulado.m` | E2 |
| L1 | Dynamic obstacle **controlled with the keyboard** in real time | `simulacion_interactiva.m` | Interactive E2 |
| L2 | Velocity saturation keeping the direction, with the **real LWR 4+ limits** | `ds_modulado.m`, `simular_robot_cinematico.m`, `simular_robot_ds.m` | velocity panel of E0–E4 |
| L2 | **Velocity smoothing**: no speed-ups while skirting obstacles ($\lVert M f\rVert \le \lVert f\rVert$) and limited Cartesian acceleration | `ds_modulado.m`, `simular_robot_cinematico.m` | Fig. 6 |
| L2 | Non-spherical geometries: box, **capsule** and **concave** shape by composition of ellipsoids, with a shared reference point | `crear_obstaculo.m`, `gamma_obstaculo.m` | Fig. 4, E3 |
| L3 | Whole-arm avoidance (not only the end effector) | `repulsion_brazo.m`, in the null space | "arm" curves of E1–E4 |
| L3 | SE(3) control (position + orientation) | `ds_orientacion.m` | θ curve of E0–E4 |
| (+) | Passive impedance control with full dynamics and an external disturbance | `controlador_pasivo_ds.m`, `simular_robot_ds.m` | E4 |

---

## Mathematical formulation

### 1. Stable dynamical system (LPV-DS)

```math
\dot{x} = f(x) = \sum_{k=1}^{K} \gamma_k(x)\,\big(A_k x + b_k\big), \qquad
\gamma_k(x) = \frac{\pi_k\,\mathcal{N}(x \mid \mu_k, \Sigma_k)}{\sum_j \pi_j\,\mathcal{N}(x \mid \mu_j, \Sigma_j)}
```

- The $\gamma_k$ come from a **PC-GMM**, a Bayesian non-parametric GMM with a "physically consistent" prior that clusters the points by position and by velocity direction.
- $A_k$ and $b_k$ are obtained with a semidefinite optimisation (YALMIP + PENLAB) subject to the **P-QLF** constraints:

```math
A_k^\top P + P A_k = Q_k \prec 0, \qquad b_k = -A_k x^* \qquad \forall k
```

**Stability (analytical).** With $V(x) = (x - x^*)^\top P\,(x - x^*)$ and $b_k = -A_k x^*$:

```math
\dot V = 2(x-x^*)^\top P f(x) = \sum_k \gamma_k(x)\,(x-x^*)^\top \big(A_k^\top P + P A_k\big)(x-x^*) < 0 \quad \forall x \neq x^*
```

because $\gamma_k \ge 0$ and $\sum_k \gamma_k = 1$. Hence $x^*$ is **globally asymptotically stable**.

**Stability (empirical).** `analizar_estabilidad.m` checks three things: that $\lambda_{max}(A_k^\top P + P A_k) < 0$ for every $k$, that $\dot V < 0$ at 4000 random points (Monte Carlo), and that $V(x(t))$ decreases to 0 along simulated trajectories.

### 2. Obstacles in $\mathbb{R}^3$

In obstacle coordinates, $\tilde x = R(t)^\top (x - c(t))$:

| Type | $\Gamma(x)$ |
|---|---|
| Ellipsoid / sphere ($p_i = 1$), rounded box ($p_i = 2$–$4$) | $\Gamma = \sum_{i=1}^{3} \lvert \tilde x_i / a_i \rvert^{2 p_i}$ |
| Capsule (segment $[P_1, P_2]$ and radius $r$) | $\Gamma = \left( d(x, [P_1 P_2]) / r \right)^2$ |
| Composite, e.g. concave L | $\Gamma = \min_i \Gamma_i(x)$ |

In every case $\Gamma < 1$ means inside, $\Gamma = 1$ on the surface and $\Gamma > 1$ outside. A **safety margin** (the gripper radius) is added to the semi-axes. It is the same function as `compute_modulation_matrix()` from exercise 2, plus the capsule and the composition.

- **Normal:** $n(x) = \nabla \Gamma / \lVert \nabla \Gamma \rVert$.
- **Orthonormal basis:** $[\,n,\ e_1,\ e_2\,]$, with $e_1 \perp n$ and $e_2 = n \times e_1$ (tangent plane).
- **Reference point** $x_r$ inside the obstacle (by default, the centre) and **reference direction** $r(x) = (x - x_r)/\lVert x - x_r \rVert$. The obstacle must be *star-shaped* with respect to $x_r$: from $x_r$ every direction crosses the boundary exactly once. In the concave L, $x_r$ is placed in the region shared by its two parts.

### 3. Modulation matrix

```math
\dot{x}_{mod} = M(x)\,\big(f(x) - \dot x_o\big) + \dot x_o, \qquad
M(x) = E(x)\,D(x)\,E(x)^{-1}
```

```math
D(x) = \mathrm{diag}\!\left(1 - \frac{1}{\Gamma^{1/\rho}},\ 1 + \frac{1}{\Gamma^{1/\rho}},\ 1 + \frac{1}{\Gamma^{1/\rho}}\right)
```

There are two ways to build $E$, the ones from the lab session:

| Matrix | $E(x)$ | Behaviour |
|---|---|---|
| **OEM** (*orthogonal eigenvector matrix*, Khansari-Zadeh & Billard 2012) | $[\,n,\ e_1,\ e_2\,]$, orthogonal | Works with spheres. With elongated obstacles **local minima** appear: on a flat face the flow slides to the point where $f \parallel n$ and stops there |
| **CEM** (*center-based eigenvector matrix*, Huber et al. 2019, exercise 2) — **default** | $[\,r,\ e_1,\ e_2\,]$, not orthogonal but full rank | Converges to the attractor from everywhere except a set of measure zero, for any *star-shaped* obstacle |

- The eigenvalue of the reference direction is 0 on the boundary, so the boundary cannot be crossed. The **tangential** ones (> 1) speed up the circumvention; see *Smooth speed* below.
- Far from the obstacle ($\Gamma \to \infty$), $M \to I$ and the learned DS is recovered.
- No "tail effect": if the component of $f$ along $r$ (in the basis $E$) is already positive, i.e. the robot is moving away, that direction is not compressed.
- If the robot does enter the margin ($\Gamma < 1$), a repulsive velocity along $r$ is added, as in exercise 2.

**Multiple obstacles (weighted interpolation, exercise 2).** The matrices are not multiplied. Each obstacle $k$ modulates $f$ separately, $\dot x_k = M_k f$, and **magnitude and direction are combined separately**:

```math
w_k = \frac{(\Gamma_k - 1)^{-2}}{\sum_j (\Gamma_j - 1)^{-2}}, \qquad
\lVert \dot x \rVert = \sum_k w_k \lVert \dot x_k \rVert, \qquad
\kappa = \sum_k w_k\, \kappa_k
```

If some $\Gamma_k \le 1$, that obstacle takes weight 1. The direction is interpolated in the space tangent to the unit sphere around $\hat f = f/\lVert f \rVert$ ("$\kappa$-space"):
- each $\dot x_k$ is represented by $\kappa_k = \arccos(\hat{\dot x}_k^\top \hat f)\, \hat t_k$, with $\hat t_k$ its direction projected onto the plane perpendicular to $\hat f$;
- the resulting direction is $\cos\lVert\kappa\rVert\,\hat f + \sin\lVert\kappa\rVert\, \kappa/\lVert\kappa\rVert$.

In the exercise 2 code this interpolation was only implemented in 2D; here it has been extended to 3D with a basis of the plane perpendicular to $\hat f$.

**Moving and rotating obstacles.** The velocity relative to the obstacle is modulated and then the obstacle velocity is added back:

```math
\dot x_o = \sum_k w_k\, e^{-(\Gamma_k - 1)/\sigma_k}\, \big(\dot c_k + \omega_k \times (x - c_k)\big)
```

**Smooth speed.** With $\lambda_t = 1 + 1/\Gamma^{1/\rho}$ the tangential component is multiplied by up to 2 on the boundary, and the gripper sped up right while skirting the obstacle. By default (`limitar_rapidez`) the **direction** of $M_k(f - \dot x_o)$ is kept but its magnitude is capped at $\lVert f - \dot x_o \rVert$. Only the speed changes, not the path, and impenetrability is preserved because the normal component is only reduced.

**Saturation.** If $\lVert \dot x \rVert > v_{max}$, it is scaled as $\dot x \leftarrow \dot x \, v_{max}/\lVert \dot x \rVert$, which keeps the direction. The trajectories in the figures are integrated with 4th-order Runge-Kutta, like `obs_avoidance_rk4()` in exercise 2.

### 4. Arm control (kinematic)

```math
\dot q = J^{\#}(q) \begin{bmatrix} \dot x_{mod} \\ \omega_{des} \end{bmatrix} + \big(I - J^{+} J\big)\,\dot q_0,
\qquad J^{\#} = J^\top (J J^\top + \lambda^2 I)^{-1}
```

- **Orientation (SE(3)):** $\omega_{des} = k_\omega\, \log(R^* R^\top)^\vee = k_\omega\,\theta\,k$. With $V_o = \theta^2$ this gives $\dot\theta = -k_\omega \theta$, i.e. exponential convergence.
- **Null space** (7 − 6 = 1 redundant DOF): $\dot q_0 = -K_n (q - q_{rest}) + \sum_i J_i^\top F_i$, where $F_i = k_{rep}(d_0 - d_i)\, n_i$ is the repulsion on link points closer than $d_0$ to an obstacle.
- **Acceleration limit:** the commanded velocity follows the DS velocity with $\lVert \dot v_{cmd} \rVert \le a_{max}$ = 1.5 m/s² (and 3 rad/s² in rotation): $v_{cmd,k} = v_{cmd,k-1} + \mathrm{sat}(\dot x_{mod} - v_{cmd,k-1},\ a_{max}\,\Delta t)$. The robot starts from rest, and sudden changes of the field when entering an obstacle's zone of influence are spread over time.
- **Real LWR 4+ limits:** if any $|\dot q_i| > \dot q_{i,max}$ (110, 110, 128, 128, 204, 184 and 184 °/s), the whole $\dot q$ is scaled by the same factor.

### 5. Extra: passive impedance control (full dynamics)

```math
\tau = J_p^\top \big(-D(x)\,(\dot x - \dot x_{mod})\big) + J_o^\top D_o(\omega_{des} - \omega) + N\,\tau_0 + g(q) + C(q,\dot q)\,\dot q
```

$D(x) = Q\,\mathrm{diag}(\lambda_1, \lambda_2, \lambda_2)\,Q^\top$ has $f/\lVert f \rVert$ as its first axis (Kronander & Billard, 2016). There is no stiffness towards a fixed trajectory: if the robot is pushed, the DS gives the new velocity from wherever it is. Torques are saturated with the real limits (176, 176, 100, 100, 100, 38 and 38 N·m), and $\ddot q$ = `robot.accel` is integrated.

---

## Scenarios and results

The robot's obstacles are placed **on the nominal trajectory** of the DS (at a percentage of its length), so they interfere whatever DS is learned. They rest on a table at z = 0.15 m and stick out 3 cm above that trajectory.

| Scenario | Control | Description |
|---|---|---|
| **E0** | kinematic | DS **without** modulation (baseline): the arm goes through the obstacles |
| **E1** | kinematic | Cylinder + box: multiple static obstacles |
| **E2** | kinematic | Box moving back and forth across the table (±12 cm, 5 s period) and rotating about its vertical axis (0.6 rad/s), crossing the path just as the gripper arrives |
| **E3** | kinematic | Tilted capsule + concave L-shaped wall (reference point at the inner corner) |
| **E4** | passive (dynamics) | Cylinder + box and a 25 N downward push for 0.3 s |

In every scenario the gripper starts pointing down and the orientation DS rotates it 90° about its axis while it moves.

### Learned dynamical system and stability

In the reference run, the LPV-DS was learned with PC-GMM + P-QLF and produced **K = 7** components. The Lyapunov condition holds for all of them: $\max_k \lambda_{max}(A_k^\top P + P A_k) = -10^{-3} < 0$. In addition, $\dot V < 0$ at **100 %** of the 4000 Monte Carlo points.

| Fig. 1 · Demonstrations, Gaussians and DS flow | Fig. 2 · Lyapunov stability |
|---|---|
| ![](docs/img/01_ds_aprendido.png) | ![](docs/img/02_estabilidad_lyapunov.png) |

### Obstacle avoidance (requirement 2.4 and extras L1–L2)

There are 8 starting points behind the obstacle: above, below, at the sides and diagonally. Dashed lines are the unmodulated DS, which goes through the obstacle; solid lines are the modulated DS, which goes around it and always reaches the attractor.

**Fig. 3a** · Ellipsoid with the learned DS
![](docs/img/03a_elipsoide_lpvds.png)

**Fig. 3b** · Ellipsoid with a linear DS (straight flow: the effect of $M(x)$ is easier to see)
![](docs/img/03b_elipsoide_ds_lineal.png)

**Fig. 4** · Capsule + concave L-shaped obstacle (composition of ellipsoids), combining two obstacles with the weighted interpolation
![](docs/img/04_capsula_y_concavo.png)

**Fig. 5** · OEM versus CEM (slides 20–22 of the session): thin ellipsoid perpendicular to the flow, linear DS $f = -(x - x^*)$ as in exercise 2, and 25 starting points behind the obstacle. With the orthogonal matrix, **5 of 25 trajectories get stuck** on the flat face (local minima, in red). With the reference-point matrix **all 25 arrive**.
![](docs/img/05_oem_vs_cem.png)

### Robot arm

Minimum clearance = distance to the **real** surface of the obstacle (< 0 means collision). For the arm, the link radius (6 cm) is subtracted. Results with the learned DS (K = 7) and CEM modulation.

| Scenario | Control | Reaches the attractor? | Duration | Min. gripper clearance | Min. arm clearance |
|---|---|---|---|---|---|
| E0 · no modulation | kinematic | yes | 10.5 s | **−3.7 / −6.7 cm (collision)** | **−0.8 / −5.9 cm (collision)** |
| E1 · cylinder + box | kinematic | yes | 8.5 s | 6.3 / 10.8 cm | 10.2 / 10.9 cm |
| E2 · moving and rotating box | kinematic | yes | 9.0 s | 4.6 cm | 4.6 cm |
| E3 · capsule + L-shaped wall | kinematic | yes | 8.8 s | 8.3 / 10.2 cm | 11.2 / 8.4 cm |
| E4 · passive + 25 N push | passive (dynamics) | yes | 9.4 s | 6.3 / 11.0 cm | 10.3 / 10.8 cm |

- Final orientation error ≤ 0.3° in every scenario.
- No joint reached its real velocity limit.
- In E4 the peak torque was 51.2 N·m, below the 176 N·m of joints 1–2.

| E0 · no modulation (baseline) | E1 · multiple static obstacles |
|---|---|
| ![](docs/img/E0_sin_modulacion.png) | ![](docs/img/E1_obstaculos_estaticos.png) |
| **E2 · moving and rotating obstacle** | **E3 · capsule + concave L-shaped wall** |
| ![](docs/img/E2_obstaculo_dinamico.png) | ![](docs/img/E3_capsula_pared_L.png) |
| **E4 · passive control + push** | |
| ![](docs/img/E4_control_pasivo.png) | |

Each figure shows:
- the 3D scene with several arm postures;
- the clearance of the gripper and of the arm to each obstacle;
- convergence in position, $V(x)$ and orientation;
- tracking of the DS velocity;
- joint velocities normalised by their real limit (or the torques, in E4).

### Velocity smoothing

The cap $\lVert M f \rVert \le \lVert f \rVert$ in the modulation and the acceleration limit in the controller remove the speed-ups while skirting obstacles. The path barely changes; in exchange, each scenario takes a little over one second longer, and in E2 the clearance drops from 7.6 to 4.6 cm (still positive), because the gripper follows the DS with a small lag.

| Scenario | Peak speed before → after | Peak acceleration before → after (t > 0.3 s) |
|---|---|---|
| E1 | 0.39 → 0.28 m/s | 1.87 → 0.85 m/s² |
| E2 | 0.50 → 0.46 m/s | 5.22 → 1.50 m/s² |
| E3 | 0.33 → 0.30 m/s | 1.40 → 0.82 m/s² |

In E2 the peak speed hardly drops because the velocity of the approaching obstacle adds to that of the DS: it is what is needed to get out of its way.

**Fig. 6** · Gripper speed (top) and acceleration (bottom) before (orange) and after (blue) smoothing
![](docs/img/06_suavizado_velocidad.png)

### Interactive E2: moving the obstacle with the arrow keys

With `E2_TECLADO = true`, a real-time window with scenario E2 opens at the end of `main.m`. Click on it and move the box with the **arrow keys** (relative to the camera: ↑ = into the screen). The arm avoids it on the fly with the same controller; the velocity you give the box enters the modulation as $\dot c$.

| Key | Action |
|---|---|
| ← ↑ → ↓ | Move the obstacle on the table (0.15 m/s, smooth start and stop) |
| A / D, W / S | Rotate the camera (in R2019a+ also with the mouse) |
| Space or P | Pause |
| R | Reset the arm to the initial posture |
| Q or Esc | Quit; `resultados/fig_E2_interactivo.png` is saved with clearances and speed |

In a 74 s session in MATLAB the box was moved to cut off the gripper in about a dozen passes, resetting the arm with R after each one; every time the arm went around it and continued to the target. In the session of the final `main.m` run the minimum clearance was 6.3 cm (gripper) and 6.4 cm (arm).

<p align="center"><img src="docs/img/demo_E2_teclado.gif" width="60%" alt="Interactive E2"/></p>

**Fig. 7** · Recorded test session: the box cuts off the gripper three times (minimum clearance 7.4 cm gripper, 5.6 cm arm)
![](docs/img/07_E2_interactivo.png)

---

## Visualisation: 3D viewer, videos and .glb models

| Output | How to view it |
|---|---|
| **Interactive E2** (`E2_TECLADO = true`) | Click on the figure and move the obstacle with the arrow keys. A/D and W/S rotate the camera, Space pauses, R resets the arm, Q quits |
| **Interactive viewer in MATLAB** (`INTERACTIVO = true`) | Drag with the mouse to rotate the camera (also during the animation), use the wheel to zoom. It has looping Play/Pause, a time slider, preset views, automatic orbit and speed from x0.25 to x2 |
| **Videos** `resultados/anim_E*.mp4` (`GUARDAR_VIDEO = true`) | If you rotate the camera during the first playback, the rotation is recorded |
| **Animated 3D models** `resultados/anim_E*.glb` + `anim_E*.html` (`EXPORTAR_GLB = true`) | Double-click the `.html` to open the scene in the browser (free camera, pause and speed). The `.glb` (glTF 2.0) also opens in Blender or at [gltf-viewer.donmccurdy.com](https://gltf-viewer.donmccurdy.com) |

The `.glb` exporter is written in plain MATLAB and needs no toolboxes. The files it produces pass the official Khronos validator without errors.

---

## Limitations

- **Safety of the arm body.** With the task in SE(3) (6 DOF) only 1 redundant DOF is left, so the arm repulsion is limited. A tall obstacle between the base and the gripper could touch the forearm.
- **"Floating" obstacles.** The modulation protects the gripper tip. If an obstacle does not reach the table, the DS could pass underneath it and the vertical tool shaft would go through it. That is why the robot's obstacles rest on the table.
- **Convergence with a nonlinear DS.** The CEM guarantees that the obstacle is not entered for any DS, but the convergence guarantees of Huber et al. (2019) are proven for the linear DS. With the learned LPV-DS a trajectory could stop next to an obstacle; in all our tests they reach the attractor. The exercise 2 guide warns about this and points to obstacle avoidance by rotation of nonlinear DS (Huber, Slotine and Billard), which would be the natural continuation.
- **Intersecting obstacles.** In exercise 2, several intersecting obstacles share a dynamic reference point (`obs_common_section.py`, `obs_dynamic_center_3d.py`). Here that case is handled with a single composite obstacle ($\Gamma = \min_i \Gamma_i$) with a fixed reference point in the shared region. The automatic computation of the dynamic centre has not been ported.
- **Deep concavities and saddle points.** Composition only works if the result is *star-shaped* with respect to $x_r$; a deep U is not. In addition, if $f(x)$ points exactly at $x_r$ there is a saddle line (a set of measure zero).
- **Strong disturbances.** Modulation acts on the *desired* velocity and is not a hard constraint: a strong push can drive the gripper into the margin.
- **Robot model.** The kinematics are the LWR 4+ D-H parameters, but the dynamics are approximate (not identified parameters). The velocity and torque limits are the ones commonly quoted for the LWR 4+ and should be checked against KUKA's official datasheet.

---

## Use of generative AI and third-party code

**Generative AI.** This project was developed in collaboration with **Claude (Anthropic; models Claude Opus 5.5 and Claude Fable 5.2)**, which was used to:
- generate and debug the MATLAB code: 3D port of the exercise 2 modulation (OEM/CEM, interpolation, moving obstacles), kinematic and passive control, velocity smoothing, interactive keyboard mode, 3D viewer and glTF exporter;
- formulate and review the mathematics (Lyapunov, $\Gamma$, $M = E D E^{-1}$);
- run test simulations (in Octave) and produce the figures and GIFs in `docs/img` from the same code; the numbers in the tables come from running `main.m` in MATLAB, which gives identical results;
- write this README and the report, and translate the project into English.

The authors defined the objectives and requirements, made the design decisions, ran and reviewed the results in MATLAB and are responsible for the submitted content.

**Third-party code** (included unmodified in [`third_party/`](third_party/README.md)):
- [ds-opt](https://github.com/nbfigueroa/ds-opt) and [phys-gmm](https://github.com/nbfigueroa/phys-gmm), by N. Figueroa (LASA-EPFL);
- YALMIP (J. Löfberg), PENLAB and SeDuMi;
- Robotics Toolbox for MATLAB 9.10 (P. Corke).

They come from the tutorial [epfl-lasa/icra19-lfd-tutorial-exercises](https://github.com/epfl-lasa/icra19-lfd-tutorial-exercises), used in the lab sessions. The 3D datasets are from `ds-opt`.

**Code the modulation is based on** (not included, only ported): the `exercise2_obstacle` package from the second lab, `dynamic_obstacle_avoidance`, by L. Huber ([hubernikus/dynamic_obstacle_avoidance_python](https://github.com/hubernikus/dynamic_obstacle_avoidance_python), GPL). `ds_modulado.m` reproduces in MATLAB and in 3D:
- `compute_modulation_matrix()` and `obs_avoidance_interpolation_moving()` (`linear_modulations.py`);
- `compute_weights()` (`modulation.py`);
- the handling of the linear and angular velocity of obstacles in the `Obstacle` class.

---

## References

1. S. M. Khansari-Zadeh and A. Billard, "Learning stable nonlinear dynamical systems with Gaussian mixture models", *IEEE Transactions on Robotics*, 27(5), 943–957, 2011.
2. S. M. Khansari-Zadeh and A. Billard, "A dynamical system approach to realtime obstacle avoidance", *Autonomous Robots*, 32(4), 433–454, 2012.
3. N. Figueroa and A. Billard, "A Physically-Consistent Bayesian Non-Parametric Mixture Model for Dynamical System Learning", *CoRL*, 2018.
4. L. Huber, A. Billard and J.-J. E. Slotine, "Avoidance of Convex and Concave Obstacles with Convergence ensured through Contraction", *IEEE Robotics and Automation Letters*, 4(2), 1462–1469, 2019.
5. K. Kronander and A. Billard, "Passive Interaction Control with Dynamical Systems", *IEEE RA-L*, 1(1), 106–113, 2016.
6. P. Corke, *Robotics Toolbox for MATLAB*, v9.10.
7. J. Löfberg, "YALMIP: A toolbox for modeling and optimization in MATLAB", *Proc. CACSD*, 2004.
8. L. Huber, J.-J. E. Slotine and A. Billard, "Avoidance of Concave Obstacles Through Rotation of Nonlinear Dynamics", *IEEE Transactions on Robotics*.
9. A. Prados, "Lab Session: Obstacle Avoidance applied to Dynamical Systems" and "Guide to exercise 2 (exercise2_obstacle)", *Robot Control Architectures*, UC3M, 2026.

---

## Authors

- Raphael García Zapata
- Ignacio González Meléndez
- Vasil Ivanov Stantchev Raev

Course *Robot Control Architectures* (Arquitecturas de Control de Robots), Bachelor's Degree in Robotics Engineering, Universidad Carlos III de Madrid. Instructors: Adrián Prados Carrasco and Luis Moreno Lorente.

## License

[GPL-3.0](LICENSE), for compatibility with the included dependencies (ds-opt, phys-gmm and PENLAB are GPL-3.0). Each component in `third_party/` keeps its own licence.
