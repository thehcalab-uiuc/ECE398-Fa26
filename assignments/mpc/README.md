# Lab 10 - Model Predictive Control

In this lab, you will implement a closed-loop controller using the Model Predictive Path Integral (MPPI) control strategy.

## Model-Predictive Control (MPC) - Background
Recall back to the prior trajectory optimization lab. In that lab, you implemented a trajectory optimization strategy that planned an (open-loop) state/control trajectory that avoided obstacles. As you saw in that lab, if you run the action trajectory with the assumption of perfectly following the controls, you will have found that R2D2 can achieve the desired trajectory; however, if you use a more realistic controller that simulates the motors, you found that R2D2 does not follow the planned trajectory perfectly (and often fails to complete the task successfully as a result).

What was the reason for this failure to perfectly follow our optimized trajectory? As you might expect, it has to do with the fact that the more realistic controller simulation means that R2D2 cannot immediately achieve desired linear and angular velocities (it may take a few timesteps to achieve desired velocities and it may over/undershoot). More generally, we can attribute this to the fact that we were following our optimized trajectory in an *open-loop* fashion: we computed the actions once and just followed them, but we didn't take into account any additional information about the robot to adjust the controls over time if we start deviating (due to errors or imperfections) from the desired states.

How might we resolve this issue to enable successful navigation in a more realistic setting? Clearly, the issue was due to the *open-loop* nature of how we were using the controls. Thus, we should be able to resolve this issue by using a *closed-loop* control method. But how might we close the loop? At a fairly high level, you could imagine that instead of simply optimizing controls to generate a desirable trajectory once, we could repeatedly perform this optimization: we could run the optimization at the start and execute an action, then after executing the action we measure the state and rerun the optimization starting from the new state, then execute the next action that we got from the second optimization (repeating this process until reach our desired end state). What I have just described is actually exactly what a very common type of control known as model-predictive control (MPC) does! 

Model-predictive control is a control strategy where you assume you have a dynamics model of your system and you find control actions at each timestep by solving an optimization problem that minimizes a cost over a finite time horizon; once a sequence of control actions has been found by solving the optimization problem, you apply the first control action of the sequence and then repeat the optimization loop at the next timestep. Specifically, it involves repeating the following steps in a loop (finishing once some stop criteria is satisified, such as reaching a goal):
1. Measure/estimate your current state $\mathbf{x}_0$
2. Solve the optimization problem $\min_{\mathbf{u}_{0:T-1}} J(\mathbf{x}_{0:T}, \mathbf{u}_{0:T-1})$, where $J$ is a cost function and the future states can be calculated using the dynamics model of your system.
3. Apply the first action $\mathbf{u}_{0}$ from your optimization solution.

Clearly, this closes the loop on control and therefore can prevent the issue we saw with open-loop trajectory optimization, as errors and imperfections can be corrected for by the controller as it receives feedback (rather than simply planning once and assuming all actions perfectly followed).

One complication with this approach, however, is that you might recall from our trajectory optimization lab that the optimization can be slow. For example, if solving the optimization takes several seconds (as was the case in the trajectory optimization lab), it might be infeasible to use this strategy for real-time control. While usually you *warm start* your solution in MPC (starting from the prior solution) and this can aid in speeding up the optimization, it still can be a quite computationally costly control strategy and in some applications could be too slow to be useful.

## MPPI for MPC
Model-predictive path integral (MPPI) control is a common incarnation of the MPC framework. This strategy is used extremely commonly in robotics, both in research and in industry. This method uses a sampling-based approach to the optimization.

At each timestep, rather than using a typical optimizer (e.g., scipy's `minimize`), you instead randomly sample a large number of control sequences, compute their associated costs, and then take a weighted sum of the sequences (where the weighting is calculated using the costs).

Assume that at a given timestep, you have the initial control sequence $\mathbf{u}_{0:T-1}$ (typically, this is a guess on the first timestep and a time-advanced version of the prior solution for other timesteps). You sample a new set of $N$ control sequences around this initial control sequence: for $i \in \{1,...,N\}$, $\mathbf{u}^{i}_{0:T-1}=\mathbf{u}_{0:T-1} + \mathbf{\epsilon}^i_{0:T-1}$, where each $\mathbf{\epsilon}^i_{0:T-1} \sim \mathcal{N}(\mathbf{\mu}, \mathbf{\Sigma})$. The parameters of the Gaussian noise define how noisy your samples are; in our case, the MPPI $N$ is given by `self._MPPI_N`, $\mathbf{\mu}$ is given by `self._MPPI_MU`, and $\mathbf{\Sigma}$ is given by `self._MPPI_SIGMA`.

For each of the $N$ sampled control sequences, you use the controls with the initial state $\mathbf{x}_0$ and the system dynamics function $\mathbf{x}_{t+1}=f(\mathbf{x}_t, \mathbf{u}_t)$ to calculate the simulated states $\mathbf{x}^{i}_{0:T}$ for each control sequence $\mathbf{u}^{i}_{0:T-1}$, which can then be used to calculate the cost $J^{i} = J(\mathbf{x}^{i}_{0:T}, \mathbf{u}^{i}_{0:T-1})$ corresponding to each control sequence.

The final (optimized) control sequence $\tilde{\mathbf{u}}_{0:T-1}$ can then be computed as a weighted sum of the random control sequences: $\tilde{\mathbf{u}}_{0:T-1} = \sum_i w^{i} \mathbf{u}^{i}_{0:T-1}$, where the weights are computed using the costs: $w^i = \frac{\exp(-J^i)}{\sum_{k \in \{1,...N\}} {\exp(-J^{k})}}$. The function used to calculate $w$ is sometimes called a *softmin* function and is closely related to the *softmax* function that you may see in courses on machine learning. Essentially, we're doing a "soft" version of taking the trajectory that had minimum cost.

The sampling-based approach of MPPI has some noteworthy advantages: it can be easily parallelized and it is derivative-free. MPPI being easily parallelizable is advantageous as it can enable fast computation, particularly if using GPUs (which excel at parallel computation). Similarly, the derivative-free nature of MPPI is very advantageous, as it means your system dynamics and cost function do not need to be differentiable.


### Optional Additional Reading
If you're interested in learning more about MPPI, we recommend the paper "Information Theoretic MPC for Model-Based Reinforcement Learning" (Williams et al., 2017).


## What You Will Implement
You will implement an MPPI controller that will navigate R2D2 to a goal in a closed-loop fashion.

You should assume the same unicycle dynamics model that was used in prior labs: 
$$
\mathbf{x}_{t+1} = \begin{bmatrix}p_{t+1}^x\\p_{t+1}^y\\\theta_{t+1}^z\end{bmatrix} = f(\mathbf{x}_{t}, \mathbf{u}_{t}) = \begin{bmatrix}p_{t}^x - v_t (\Delta t) \sin(\theta_{t})\\p_{t}^y + v_t (\Delta t) \cos(\theta_{t})\\\theta_{t}^z + (\Delta t)\omega_t\end{bmatrix}
$$
where $\mathbf{u}_t=\begin{bmatrix}v_t & \omega_t\end{bmatrix}^T$.

You will implement a function to simulate actions using this dynamics model. You will also implement a softmin function, a function to compute the cost of a given action (and simulated state) sequence, and a function to run the MPPI loop.

Specifically, you will implement the following functions:
- `simulateActions` - simulates actions using a unicycle dynamics model
- `softmin` - calculates the softmin of a numpy array
- `costFunction` - computes the cost for an array of state-action trajectories
- `controlTick` - executes the MPPI controller tick

While the `simulateActions` function and `softmin` functions will be checked using the autograder, you have freedom in how you write `costFunction` and how you go about writing `controlTick`, with the only requirement being that your final implementation reaches the goal in our test cases (`world1.json` and `world2.json`).

You can run the implementation with:
```
python3 assignments/mpc/main.py --worldFile assignments/mpc/world1.json
```
You can change the worldFile parameter to use a different world file.

In addition, there are various other command line settings that can be specified; for more information, you can use:
```
python3 assignments/mpc/main.py --help
```

If you tweak settings like `horizon`, `N`, `sigma`, etc., make sure to edit them in the Implementation object's constructor parameters list (since those will be used during grading; any command line arguments you specify when running from the command line or in the `main.py` file will be ignored).
