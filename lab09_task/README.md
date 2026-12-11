# MPHY0054 Robotic Systems Engineering Lab 09

**Module lead:** Dr. Agostino Stilli
**TA team:** Chuang Lu, Tianchi Chen, Ziting Liang

---

## LAB 09 Learning Objectives

By completing this lab, students will learn to:

* **Understand Inverse Dynamics:** Translate the theoretical Equation of Motion ($\tau = B(q)\ddot{q} + C(q, \dot{q})\dot{q} + g(q)$) into executable code.
* **Compute Dynamic Matrices:** Manually implement the Inertia Matrix ($B$), Coriolis/Centrifugal terms ($C$), and Gravity Vector ($g$) for a 2-Link Planar Robot.
* **Verify Dynamics Implementation:** Use a provided "black-box" verification tool to check the accuracy of the calculated torques against a ground-truth physics model.

---

## Setup: MATLAB or MATLAB Online

This is a MATLAB exercise, independent of ROS 2 and colcon.
Open only this lab folder in MATLAB, or upload its `.m` and `.p` files to MATLAB Online.
Edit `student_inverse_dynamics.m` only inside its student region.
Run `dynamics_task` for the supplied example, then `check_dynamics` for 24 cases.
Use `which student_inverse_dynamics -all` to confirm MATLAB is using this folder.
Do not add another task/solution folder to the MATLAB path at the same time.
The source of the supplied P-code verifier is held separately by the TA team.

## Task Description: Inverse Dynamics of a 2-Link Planar Robot

**1. Objective**
The goal of this task is to manually implement the **Inverse Dynamics** of a 2-link planar robot. You will calculate the required joint torques ($\tau$) given the robot's configuration ($q$), velocity ($\dot{q}$), and acceleration ($\ddot{q}$).

You must implement the standard Equation of Motion:

$$
\tau = B(q)\ddot{q} + C(q, \dot{q})\dot{q} + g(q)
$$

**2. Robot Parameters & Notation**
In your MATLAB script, the parameters are stored in the `params` structure. Use the following notation mapping:

* **Link 1:** Mass ($m_1=1.0$), Length ($l_1=1.0$), Distance to CoM ($r_1=0.5$), Inertia ($I_1=0.1$).
* **Link 2:** Mass ($m_2=1.0$), Length ($l_2=1.0$), Distance to CoM ($r_2=0.5$), Inertia ($I_2=0.1$).
* **Gravity:** $g=9.81$ (Acting in negative Y).
* **Joint Variables:**
  * $q_1, q_2$: Joint angles (radians).
  * $\dot{q}_1, \dot{q}_2$: Joint velocities (`dq1`, `dq2`).
  * $\ddot{q}_1, \ddot{q}_2$: Joint accelerations (`ddq1`, `ddq2`).

---

## Mathematical Derivation & Code Instruction

You need to fill in the `student_inverse_dynamics` function in `student_inverse_dynamics.m`. Follow these mathematical steps to build your matrices.

### Step 1: The Inertia Matrix B(q)

The Inertia matrix is a symmetric $2 \times 2$ matrix representing the mass distribution of the robot. For a planar robot, the terms are derived using the Parallel Axis Theorem and the Law of Cosines.

* **Helper Term (Interaction):**
  The interaction between Link 1 and Link 2 depends on the angle of Joint 2. Define a helper variable:

  $$
  Interaction = 2 \cdot m_2 \cdot l_1 \cdot r_2 \cdot \cos(q_2)
  $$
* **Matrix Elements:**

  * **B11 (Total effective inertia at Joint 1):**

    $$
    B_{11} = I_1 + I_2 + m_1 r_1^2 + m_2 (l_1^2 + r_2^2) + Interaction
    $$
  * **B12 and B21 (Coupling inertia):**

    $$
    B_{12} = I_2 + m_2 (r_2^2 + l_1 r_2 \cos(q_2))
    $$

    *(Note: Since the matrix is symmetric, $B_{21} = B_{12}$)*
  * **B22 (Effective inertia at Joint 2):**

    $$
    B_{22} = I_2 + m_2 r_2^2
    $$
* **MATLAB Implementation:** Construct the matrix `B = [b11, b12; b21, b22];`

### Step 2: Coriolis and Centrifugal Terms C(q, dq)

These terms account for forces arising from rotation (centrifugal) and the coupling of velocities between joints (Coriolis). For a 2-link robot, these can be simplified using a single scalar term $h$.

* **The "h" term:**
  This term represents the variation of inertia with respect to the joint angle. It corresponds to the Christoffel symbols derived from the derivative of $B(q)$.

  $$
  h = -m_2 \cdot l_1 \cdot r_2 \cdot \sin(q_2)
  $$
* **The C Vector:**
  Instead of building a full $2 \times 2$ matrix, you can directly calculate the resulting vector $C(q, \dot{q})\dot{q}$:

  * **Element 1 (Effect on Joint 1):**

    $$
    C_1 = h \cdot \dot{q}_2^2 + 2 \cdot h \cdot \dot{q}_1 \cdot \dot{q}_2
    $$

    *(Physical meaning: Centrifugal force from joint 2 + Coriolis force)*
  * **Element 2 (Effect on Joint 2):**

    $$
    C_2 = -h \cdot \dot{q}_1^2
    $$

    *(Physical meaning: Centrifugal force from joint 1 acting on joint 2)*
* **MATLAB Implementation:** Construct the vector `C_term = [c1; c2];`

### Step 3: The Gravity Vector g(q)

The gravity vector is calculated by taking the partial derivative of the Total Potential Energy ($P$) with respect to each joint angle ($q_1, q_2$).
*Assumptions: $q=0$ corresponds to the horizontal X-axis, and gravity ($g$) acts in the negative Y direction.*

* **Potential Energy (P):**

  $$
  P = m_1 g r_1 \sin(q_1) + m_2 g (l_1 \sin(q_1) + r_2 \sin(q_1 + q_2))
  $$
* **Partial Derivatives (g_n = dP / dqn):**

  * **g1 (Gravity load on Joint 1):**

    $$
    g_1 = (m_1 r_1 + m_2 l_1) g \cos(q_1) + m_2 r_2 g \cos(q_1 + q_2)
    $$
  * **g2 (Gravity load on Joint 2):**

    $$
    g_2 = m_2 r_2 g \cos(q_1 + q_2)
    $$
* **MATLAB Implementation:** Construct the vector `G = [g1; g2];`

---

## Final Verification

Once you have computed `B`, `C_term`, and `G`, combine them to find the torque:

```matlab
tau = B * ddq + C_term + G
```


Run the script. The `dynamics_verifier` will check your calculated torque against the ground truth.

* If your implementation is  **correct** , the console will output:
  `SUCCESS: Your result matches the reference!`
* If  **incorrect** , check your signs (positive/negative) in the Gravity and Coriolis terms, as these are the most common sources of error.
