# Kinematics & Trajectory Planning Analysis

This document explains the mathematical model behind the 2D dual-cable positioning system implemented in `src/kinematics/` and `src/motion/`.

---

## 1. Coordinate System & Geometry

The vertical board has width $W = 100\text{ cm}$ and height $H = 50\text{ cm}$:

- Origin **C** $= (0, 0)$ at bottom-left
- Bottom-right **D** $= (W, 0) = (100, 0)$
- Top-left anchor **B** $= (0, H) = (0, 50)$
- Top-right anchor **A** $= (W, H) = (100, 50)$
- Mid-left target **L** $= (0, 25)$, Mid-bottom target **R** $= (50, 0)$, Center **HOME** $= (50, 25)$

Because the two winding spools sit near the upper corners of the acrylic chassis rather than at a single mathematical point, we model their fixed offsets from the robot center $(x, y)$ as:

- Left spool cable exit: $(x - d_x,\; y + d_y)$
- Right spool cable exit: $(x + d_x,\; y + d_y)$

---

## 2. Inverse Kinematics (Cartesian → Cable Lengths)

Assuming the chassis remains upright (gravity-stabilized with low center of mass from the Arduino Uno at the bottom edge), the Euclidean cable lengths from anchors **B** and **A** to their respective spools are:

$$L_{\text{left}}(x, y) = \sqrt{(x - d_x)^2 + \big(H - (y + d_y)\big)^2}$$

$$L_{\text{right}}(x, y) = \sqrt{\big(W - (x + d_x)\big)^2 + \big(H - (y + d_y)\big)^2}$$

### Cable Length to Motor Steps

Each 28BYJ-48 stepper motor is driven in **8-phase half-step mode** ($N_{\text{rev}} = 4096\text{ steps/rev}$ nominal) turning a cylindrical spool of diameter $D_{\text{spool}}$:

$$C_{\text{spool}} = \pi D_{\text{spool}}, \qquad K_{\text{steps/cm}} = \frac{N_{\text{rev}}}{C_{\text{spool}}}$$

$$S_{\text{left}} = \operatorname{round}\!\big(L_{\text{left}} \cdot K_{\text{steps/cm}}\big), \qquad S_{\text{right}} = \operatorname{round}\!\big(L_{\text{right}} \cdot K_{\text{steps/cm}}\big)$$

With $D_{\text{spool}} = 3.2\text{ cm}$, resolution is approximately **$407.4\text{ half-steps/cm}$** ($\approx 0.025\text{ mm/step}$ theoretical resolution).

---

## 3. Forward Kinematics (Cable Lengths → Cartesian Pose)

Forward kinematics is used for **Emergency Stop pose recovery** (syncing logical position directly from live step counters) and automated verification.

Define the effective baseline width $W_{\text{eff}} = W - 2d_x$ and effective top height $H_{\text{eff}} = H - d_y$. Let $u = x - d_x$ and $v = H_{\text{eff}} - y$:

$$L_{\text{left}}^2 = u^2 + v^2, \qquad L_{\text{right}}^2 = (W_{\text{eff}} - u)^2 + v^2$$

Subtracting the two circle equations eliminates $v^2$:

$$u = \frac{L_{\text{left}}^2 - L_{\text{right}}^2 + W_{\text{eff}}^2}{2 W_{\text{eff}}}, \qquad v = \sqrt{\max\!\left(0,\; L_{\text{left}}^2 - u^2\right)}$$

$$x = u + d_x, \qquad y = H_{\text{eff}} - v$$

---

## 4. Workspace Safety Clamping

To satisfy the dual requirements *"never exit the board"* and *"clean as close to boundaries as possible"*, every commanded target $(x, y)$ is clamped before IK evaluation:

$$x \in [x_{\min}, x_{\max}] = [M_{\text{left}},\; W - M_{\text{right}}], \qquad y \in [y_{\min}, y_{\max}] = [M_{\text{bottom}},\; H - M_{\text{top}}]$$

Compile-time `static_assert` checks enforce $M_{\text{left}}, M_{\text{right}} \ge d_x$ and $M_{\text{top}} \ge d_y$, mathematically preventing the spools from ever colliding with anchor nails **A** or **B** or encountering negative cable projections.

---

## 5. Segmented Linear Interpolation & Bresenham/DDA Synchronization

Because $(L_{\text{left}}, L_{\text{right}})$ is a **nonlinear** mapping of $(x, y)$, linearly ramping both motor step counts from start to finish across a wide horizontal pass causes the robot to sag downward along a curved arc.

To guarantee straight horizontal and vertical trajectories:
1. `MotionPlanner::moveTo()` divides each Cartesian move of length $d$ into $N = \lceil d / \Delta s \rceil$ micro-segments ($\Delta s = 1.0\text{ cm}$).
2. Each sub-segment computes exact **absolute** target step counts from IK (preventing cumulative floating-point drift).
3. Within each sub-segment, a synchronized **integer Bresenham / DDA loop** steps the major axis at constant `STEP_INTERVAL_US` (`1500 µs`) and fires the minor axis proportionally so both winches complete every micro-segment simultaneously.

---

## 6. Boustrophedon Sweep Parity Proof

Per the specification, Button 1 must sweep from **A (top-right)** to **B (top-left)**, then descend row by row in alternating directions, finishing at **D (bottom-right)** before returning to **HOME (50, 25)**.

Let $R$ be the total number of horizontal passes (`SWEEP_ROW_COUNT`), indexed $r \in \{0, 1, \dots, R-1\}$ from top ($y_{\max}$) to bottom ($y_{\min}$):
- Even rows ($r = 0, 2, \dots$) sweep **Right → Left** (ending at $x_{\min}$).
- Odd rows ($r = 1, 3, \dots$) sweep **Left → Right** (ending at $x_{\max}$).

Therefore, the final pass $r = R - 1$ finishes at **D** $= (x_{\max}, y_{\min})$ **if and only if $R$ is even and $R \ge 2$**. This invariant is enforced at compile time in `config.h`.
