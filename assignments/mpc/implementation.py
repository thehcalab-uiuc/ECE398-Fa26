#
# This is the file you will be modifying.
#


import pybullet
import numpy as np


V_MAX = 1.0
W_MAX = 1.0


class Implementation:
    def __init__(self,
        robot, start, goal, obstacles,
        # Feel free to change these:
        # -------------------------------
        horizon=60, N=512, mu=0.0, sigma=0.4, smoothing=0.5,
        # -------------------------------
        # Do not change these:
        controlDeltaTime=0.1, robotRadius=0.5, goalThreshold=0.5
    ):
        self._robot = robot
        self._elapsed = 0.0
        self._controlTimer = 0.0

        self._MPPI_N = N # number of MPPI trajectories
        self._MPPI_MU = mu # mean value for MPPI random sampling
        self._MPPI_SIGMA = sigma # stdev value for MPPI random sampling
        self._SMOOTHING_BETA = smoothing # Smoothing setting for MPPI

        self.start = start # will be [x,y]
        self.goal = goal # will be [x,y]
        self.obstacles = obstacles # will be list of {'position': [x,y], 'radius': radius}
        self.robotRadius = robotRadius # radius of robot as float
        self.goalThreshold = goalThreshold # goal reached radius threshold as float
        self.controlDeltaTime = controlDeltaTime # time between control ticks
        self.horizon = horizon # number of control steps to consider
        self.actions = self.initializeActions()

        self.positions = [] # store pose results
        self.reachedGoal = False
        self.done = False

    def getGroundtruthRobotPose(self):
        """ Get the groundtruth position of the robot (in world frame)
        
        DO NOT MODIFY

        :returns: tuple of 2 np.arrays (length 3 and a 3x3) corresponding to position and rotation matrix
        """
        robotWorldPosition, robotWorldRotation = self._robot.getBaseTransform()
        robotWorldRotationM = np.array(pybullet.getMatrixFromQuaternion(robotWorldRotation)).reshape(3, 3)
        return np.array(robotWorldPosition), robotWorldRotationM

    def initializeActions(self):
        """ Initializes the control actions
        
        DO NOT MODIFY
        
        :returns: initial control actions as numpy array (horizon,2)
        """
        return np.concatenate([0.5*np.ones((self.horizon,1)), np.zeros((self.horizon,1))], axis=1)
    
    # Your implementation!
    # -----------------------------------------------------------------------
    def simulateActions(self, start, goal, actions, controlDeltaTime):
        """ Simulate robot control actions, assuming a simple unicycle model.
        
        This function should work on "batched" actions, where you can provide N action sequences to simulate (use N=1 for one trajectory).

        :param start: start point state consisting of (x,y,theta), specified as np.array of shape: (3,)
        :param goal: goal point consisting of (x,y), specified as np.array of shape: (2,)
        :param actions: actions as sequence of (linearX,angularZ), specified as np.array of shape: (N,horizon,2)
        :param controlDeltaTime: time between actions (time between control ticks)
        :returns: tuple containing
            - simulated states (excluding start), specified as np.array of shape: (N,horizon,3)
            - boolean array specifying whether goal was reached (true=got to goal at or before current step), specified as np.array of shape: (N,horizon)
        """
        N = actions.shape[0] # number of trajectories
        horizon = actions.shape[1] # time horizon

        states = np.zeros((N, horizon+1, 3))
        reachedGoal = np.zeros((N, horizon+1), dtype=bool) # mask

        states[:,0,:] = start[None,:]
        reachedGoal[:,0] = np.linalg.norm(states[:,0,0:2] - goal) < self.goalThreshold

        for index in range(1, horizon+1):
            # TODO:
            # Simulate the dynamics using simple Euler integration
            # ----------------------------------------------
            # Your answer here
            states[:,index,:] = states[:,index-1,:]
            # ----------------------------------------------

            # Clamp angle
            states[:,index,2] = np.arctan2(np.sin(states[:,index,2]), np.cos(states[:,index,2]))
            # Check if at goal
            if goal is not None:
                reachedGoal[:,index] = np.logical_or(reachedGoal[:,index-1], np.linalg.norm(states[:,index,0:2] - goal) < self.goalThreshold)

        return (states[:,1:,:], reachedGoal[:,1:])

    def softmin(self, costs):
        """ Computes a softmin of the costs
        
        If costs is an array of cost values c_i, then the softmin s_i is given by s_i = exp(-c_i) / (sum_k {exp(-c_k)})

        :param costs: costs to compute the softmin of, as np.array with shape (N,)
        :return: softmin of the costs
        """
        # We set the costs to large value if they are NaN or inf
        costs = np.nan_to_num(costs, nan=1e9, posinf=1e9, neginf=1e9)
        # Softmin is invariant to additive shifts, so we can subtract min for stability
        costs = costs - costs.min()
        # TODO:
        # Compute the softmin.
        # Your answer here
        return np.ones_like(costs) / np.sum(np.ones_like(costs))
    
    def costFunction(self, start, goal, actions, obstacles, controlDeltaTime, goalWeight=1.0, obstacleWeight=100.0, actionWeight=1.0):
        """ Compute the cost function for MPPI control that allows you to achieve desired behavior of reaching the goal and avoiding obstacles.
        
        You are free to add additional inputs/parameters to the function and tweak it as needed to get the desired behavior. You can also modify the weights for each term as needed.

        One possible solution would be:
        - A goal cost as squared distance from goal for each timestep.
        - An obstacle cost with the number of obstacle intersections for a given trajectory (i.e., number of states the robot is less than obstacleRadius+robotRadius from the obstacle).
        - An action cost as a squared penalty.
        - Timesteps at or after the robot has reached the goal should not be included in the cost computation.
        However, you are free to implement it differently so long as it enables successful navigation.
        You should consider your design choices carefully and try to make your controller reach the goal as gracefully as possible!
        
        :param start: start point state consisting of (x,y,theta), specified as np.array of shape: (3,)
        :param goal: goal point consisting of (x,y), specified as np.array of shape: (2,)
        :param actions: actions as sequence of (linearX,angularW), specified as np.array of shape: (N,horizon,2)
        :param obstacles: obstacles as list of {'position': [x,y], 'radius': radius}
        :param controlDeltaTime: time between actions
        :param goalWeight: weight for goal term
        :param obstacleWeight: weight for obstacle term
        :param actionWeight: weight for action term
        :returns: cost for each action trajectory, as np.array with shape (N,)
        """
        # TODO:
        # Compute the cost for the MPPI controller
        # Your answer here
        goalCost = np.zeros((actions.shape[0]))
        obstacleCost = np.zeros((actions.shape[0]))
        actionCost = np.zeros((actions.shape[0]))
        return goalWeight * goalCost +  obstacleWeight * obstacleCost + actionWeight * actionCost

    def controlTick(self, controlDeltaTime):
        """ Tick the controller
        
        :param controlDeltaTime: time between actions
        """
        # Get the robot's pose in SE3
        robotPositionSE3, robotRotationSE3 = self.getGroundtruthRobotPose()

        # Get the top-view robot pose and rotation
        robotPoseXY = robotPositionSE3[0:2]
        robotYaw = np.arctan2(robotRotationSE3[1,0], robotRotationSE3[0,0])

        # Get the start and goal
        start = np.concatenate([robotPoseXY, robotYaw[None]])
        goal = np.array(self.goal)

        # Roll the prior actions
        actions = np.roll(self.actions, -1, axis=0)
        actions[-1] = actions[-2]

        if self.reachedGoal or np.linalg.norm(robotPoseXY - goal) < self.goalThreshold:
            # Don't do anything exciting if we're at the goal
            self.actions = np.zeros_like(actions)
            self._robot.sendCommand(self.actions[0][0], self.actions[0][1])
            self.reachedGoal = True
        else:
            # TODO:
            # Create noisy actions.
            # Hint: you should sample around the prior action sequence and your noise should be drawn from a normal distribution with mean self._MPPI_MU and standard deviation self._MPPI_SIGMA
            # ----------------------------------------------
            # Your answer here
            noisyActions = np.zeros((self._MPPI_N, self.horizon, 2))
            # -----------------------------------------------------------------------
            
            # Smooth the noisy actions
            for index in range(1, noisyActions.shape[1]):
                noisyActions[:,index] = self._SMOOTHING_BETA * noisyActions[:,index] + (1.0 - self._SMOOTHING_BETA) * noisyActions[:,index-1]
            noisyActions[:,:,0] = np.clip(noisyActions[:,:,0],  0.0, V_MAX)
            noisyActions[:,:,1] = np.clip(noisyActions[:,:,1], -W_MAX, W_MAX)

            # TODO:
            # Compute the actions for the controller to use
            # Hint: you need to compute the cost function, then use the costs to compute weights for each noisy action sequence.
            # The final action sequence is the weighted sum of noisy sequences.
            # ----------------------------------------------
            # Your answer here
            self.actions = actions
            # ----------------------------------------------
            self._robot.sendCommand(self.actions[0][0], self.actions[0][1])
    # -----------------------------------------------------------------------

    def onTick(self, deltaTime):
        """ This function is called on each tick of the clock
        
        DO NOT MODIFY

        :param deltaTime: time between ticks
        """
        # Control the robot
        # -----------------------------------------------------------
        if self._controlTimer >= self.controlDeltaTime:
            self.controlTick(self.controlDeltaTime)
            self._controlTimer = 0.0
        self._controlTimer += deltaTime
        # -----------------------------------------------------------

        # Record positions
        self.positions.append(self.getGroundtruthRobotPose()[0])

        # Finish if we reached goal
        if self.reachedGoal:
            self.done = True

        self._elapsed += deltaTime
