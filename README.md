# RR Planar Manipulator – Kinematics Lab (MATLAB)

Interactive MATLAB app for a planar robot arm with two revolute joints (q1, q2) and two links (L1, L2).
It computes the **forward kinematics** with homogeneous transformation matrices and the **inverse kinematics**
in closed form, and the robot can be moved with the keyboard in **joint space** or in **task (Cartesian) space**.

## Requirements

- MATLAB **R2020b or newer** (uses `uifigure` app components)
- No toolboxes needed

## Run

1. Clone or download this repository.
2. In MATLAB, set the current folder to the repository folder.
3. Type:

```matlab
planar_arm_app
```

## Controls

| Input | Action |
|---|---|
| Switch **Joint / Task** or key **M** | Choose what the arrow keys control |
| Arrows in **Joint** mode | Right/Left: q1 ±1°, Up/Down: q2 ±1° |
| Arrows in **Task** mode | Right/Left: x_TCP ±0.01 m, Up/Down: y_TCP ±0.01 m (IK solved each step) |
| **Shift** + arrow | 5× larger step |
| **E** / "Flip elbow" | Switch elbow branch (q2 ≥ 0 ↔ q2 ≤ 0), TCP stays in place |
| **R** / "Home" | Back to the home pose (q1 = 30°, q2 = 45°) |
| *Joint space* tab | Sliders / fields for q1, q2; spinners for L1, L2 |
| *Task space* tab | Type a target (x, y) and press "Move TCP to target" |
| *Matrices* tab | Live homogeneous matrix 0T2, TCP pose, det J and singularity warning |

Click once on the plot before using the arrow keys. A target outside the workspace
(r > L1 + L2 or r < |L1 − L2|) is rejected: the robot does not move and the lamp turns red.

## Kinematics

**Forward kinematics** – chain of elementary homogeneous transformations (base → TCP):

```
0T1 = Rz(q1) · Tx(L1)
0T2 = Rz(q1) · Tx(L1) · Rz(q2) · Tx(L2)

x_TCP = L1 cos q1 + L2 cos(q1 + q2)
y_TCP = L1 sin q1 + L2 sin(q1 + q2)
phi   = q1 + q2
```

**Inverse kinematics** – closed form:

```
cos q2 = (x² + y² − L1² − L2²) / (2 L1 L2)            (law of cosines)
q2     = atan2(±√(1 − cos² q2), cos q2)               (two elbow branches)

k1 = L1 + L2 cos q2 ,   k2 = L2 sin q2
x = k1 cos q1 − k2 sin q1 ,   y = k2 cos q1 + k1 sin q1   (linear in cos q1, sin q1)

cos q1 = (k1 x + k2 y) / (x² + y²)
sin q1 = (k1 y − k2 x) / (x² + y²)
q1     = atan2(sin q1, cos q1)
```

**Singularities:** det J = L1 L2 sin q2 = 0 at q2 = 0° (stretched) and q2 = ±180° (folded).

## Files

- `planar_arm_app.m` – the complete app (GUI, forward and inverse kinematics)
- `README.md` – this file
