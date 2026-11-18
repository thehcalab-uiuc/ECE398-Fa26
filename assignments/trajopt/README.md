# Lab 9 - Trajectory Optimization

In this lab, you'll use what you learned about optimization to perform the task of trajectory optimization to help R2D2 choose controls that allow it to avoid obstacles.

## Trajectory Optimization & Direct Transcription

Trajectory optimization is common task in robotics and control. As the name suggests, it involves optimizing a trajectory to minimize some sort of cost. For example, you might want to find the trajectory that has minimum control effort or that avoids areas that are deemed costly (e.g., rough terrain).

There are several approaches to trajectory optimization. For this lab, we'll consider an approach known as *direct transcription*. This approach involves formulating a constrained optimization problem, where the variables to be optimized are the states *and* the controls. The dynamics of the system are handled via constraints (other aspects, such as obstacles, can also be handled as constraints).

In direct transcription, we consider the following optimization problem:
$$
\min_{\mathbf{x}_{0:T},\mathbf{u}_{0:T-1}} J(\mathbf{x}, \mathbf{u}) \ \ s.t. \ \ \mathbf{x}_{t+1}=f(\mathbf{x}_t, \mathbf{u}_t)
$$
where $J(\mathbf{x}, \mathbf{u})$ is a cost functional (i.e., objective function) that we seek to minimize. For example, if you want to minimize control effort, you might choose $J$ to be an expression that is large when the magnitude of $\mathbf{u}$ is large and that is small when the magnitude of $\mathbf{u}$ is small. If you recall the LQR problem from an earlier lab in the semester, you can view $J$ as playing a role similar to the term $\mathbf{x}^T Q \mathbf{x} + \mathbf{u}^T R \mathbf{u}$ in LQR.

Both our controls and states are optimization variables. Clearly, if we do an unconstrained minimization of $J$, we might get states that don't make sense with our system dynamics. Thus, we enforce dynamical viability through equality constraints on the dynamics: $\mathbf{x}_{t+1}=f(\mathbf{x}_t, \mathbf{u}_t)$ (i.e., we add the constraint that the states follow our dynamics). Beyond dynamics, we can also use constraints to help our trajectory optimization achieve desired behavior; for example, you can use constraints to bound your control inputs or to stay clear of obstacles.

## Direct Transcription for R2D2

For this assignment, you'll use the general direct transcription framework described above to help R2D2 optimize a trajectory that allows it to navigate between obstacles and reach a goal (while respecting constraints on dynamics).

Like in prior labs, we'll assume a simple unicycle dynamics model:
$$
\mathbf{x}_{t+1} = \begin{bmatrix}p_{t+1}^x\\p_{t+1}^y\\\theta_{t+1}^z\end{bmatrix} = f(\mathbf{x}_{t}, \mathbf{u}_{t}) = \begin{bmatrix}p_{t}^x - v_t (\Delta t) \sin(\theta_{t})\\p_{t}^y + v_t (\Delta t) \cos(\theta_{t})\\\theta_{t}^z + (\Delta t)\omega_t\end{bmatrix}
$$
where $\mathbf{u}_t=\begin{bmatrix}v_t & \omega_t\end{bmatrix}^T$.
This dynamics model will be used as an equality constraint for all states.

For our problem, our optimization objective function $J(\mathbf{x}, \mathbf{u})$ will simply penalize control effort. Specifically, we'll use:
$$
J(\mathbf{x}, \mathbf{u}) = \sum_{i \in \{0, ..., T-1\}}(\alpha_\text{lin} \ v_t^2 + \alpha_\text{ang} \ \omega_t^2) 
$$
where $\alpha_\text{lin}$ and $\alpha_\text{ang}$ are weights for the linear and angular velocity controls (in the code, they correspond to `weightLinVel` and `weightAngVel`)

Beyond this cost and the constraints for the dynamics, we also want to ensure that R2D2's trajectory optimization solution satisfies the criteria that it starts at the initial point and ends at the goal. Thus, we should add two constraints to enforce these conditions.

The start point constraint can be written as: $\mathbf{x}_0=\begin{bmatrix}p^x_\text{start} & p^y_\text{start} & \theta_\text{start}\end{bmatrix}^T$.
We don't care about the orientation for the goal, so we can just write the following for the goal point constraint: $p^x_T=p^x_\text{goal}$ and $p^y_T=p^y_\text{goal}$.

We have now an objective function that penalizes control effort, as well as equality constraints for the dynamics, for the initial state being at the start point, and for the final state being at the goal point. The formulation we have so far can provide a reasonable plan if there are no obstacles; to deal with obstacles, though, we need to go a bit further.

We'll assume we have a small number of cylindrical obstacles in the environment, and we'll further assume that the robot itself can be modeled as having a circular footprint with a radius $r_\text{robot}$ (while the exact robot footprint isn't circular, this is a fairly common simplification in robotics). Each of the $K$ cylindrical obstacles will have a radius denoted $r_k$ and position $(o^x_k, o^y_k)$ for $k \in \{1, ..., K\}$. To determine if the robot is colliding with an obstacle at time $t$, we can check whether $(p^x_t - o^x_k)^2 + (p^y_t - o^y_k)^2 < (r_\text{robot} + r_k)^2$. We can use this relationship to add additional (inequality) constraints to our optimization to enforce that the solution must not involve the robot colliding with obstacles.

Finally, we'll need to enforce one other constraint: staying within the bounds of our controls. Specifically, you should ensure that the controls are bounded such that $\forall t$, $v_t \in [0, v_\text{max}]$ and $\omega_t \in [-\omega_\text{max}, \omega_\text{max}]$ (in the code, the variables `V_MAX` and `W_MAX` represent $v_\text{max}$ and $\omega_\text{max}$, respectively).

To recap: we have an objective function (cost functional) that penalizes control effort, and we use equality constraints to enforce that the dynamics are satisfied and that the start and end state are as desired. We further enforce obstacle avoidance and satisfying control bounds via inequality constraints.

For actually solving the constrained optimization, various methods exist. In robotics, unless you are explicitly doing research on these methods, you typically will use a software package to perform this optimization for you. In our case, we'll use scipy's implementation of sequential least squares programming (SLSQP). This optimization algorithm can handle minimizing an objective function while satisfying both equality and inequality constraints. Scipy's implementation is sufficient for this assignment and in this course. However, you will notice that it is quite simple to use but it isn't the fastest (it can take a few seconds to run the optimization). In real-world robotics projects, you would likely use a more sophisticated optimization or optimal control library, such as CasADI, Ceres, or SymForce.

Note that in scipy, you encode constraints in a specific way. All equality constraints are written in the form $c(x)=0$, so if you had the constraint $x=2$, you'd actually write it as $x-2=0$. Similarly, inequality constraints in scipy are always written relative to zero, where the constraint is satisfied if $c(x)\geq0$ (i.e., the constraint $x\geq2$ would be encoded as $x-2\geq0$). For the control bounds, you don't need to create separate constraints for each control variable; instead, you can pass bounds on the variables via the `minimize` function's `bounds` parameter.

## What You Will Implement

You will implement the basic direct transcription trajectory optimization approach discussed above to help R2D2 navigate between obstacles and reach a goal.

Specifically, you will implement:
- `objectiveFunction` - computes the objective function given a state and control sequence
- `bounds` - defines the bounds on optimization variables
- `dynamicsConstraints` - defines the dynamics constraints
- `collisionConstraints` - defines the constraints for collision with obstacles
- `optimize` - runs the optimization

You can run the program as follows:
```
python3 assignments/trajopt/main.py
```

The simulation of the robot will assume R2D2 can directly and instanteously set its linear and angular velocity. This isn't entirely physically realistic.

To run with greater realism (where motors are simulated), you can run:
```
python3 assignments/trajopt/main.py --simMode controller
```
Note that when you run this second variant, R2D2 will likely not avoid obstacles well. Why might this be? How might we go about fixing this?
