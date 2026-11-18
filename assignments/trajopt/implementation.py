#
# This is the file you will be modifying.
#


import numpy as np
from scipy.optimize import minimize


V_MAX = 1.0
W_MAX = 1.0


class Implementation:
    def __init__(self, start, goal, obstacles, robotRadius=0.6, deltaTime=0.1, Nsteps=100):
        self.start = start # will be [x,y]
        self.goal = goal # will be [x,y]
        self.obstacles = obstacles # will be list of {'position': [x,y], 'radius': radius}
        self.robotRadius = robotRadius # radius of robot as float
        self.deltaTime = deltaTime # time between control ticks
        self.Nsteps = Nsteps # number of control steps to consider
        self.results = None # stores results

    def combineStateAction(self, states, actions):
        """ Utility function that combines states and actions into one optVarVector
        
        This function is needed as scipy assumes all optimization variables are in one single vector.

        DO NOT MODIFY

        :param states: states (N+1,3)
        :param actions: actions (N,2)
        :returns: combined optVarVector containing states and actions (N*5+3)
        """
        return np.concatenate([states.flatten(), actions.flatten()])

    def uncombineStateAction(self, optVarVector):
        """ Utility function that uncombines optVarVector into states and actions 
        
        This function is needed as scipy assumed all optimization variables are in one single vector.

        DO NOT MODIFY

        :param optVarVector: optVarVector of combined states and actions (N*5+3)
        :returns: tuple of states (N+1,3) and actions (N,2) 
        """
        l = optVarVector.shape[0]
        if (l - 3) % 5 != 0 or (l - 3) // 5 <= 0:
            raise ValueError("Invalid optVarVector")
        N = (l - 3) // 5
        states = optVarVector[:3*(N+1)].reshape(N+1, 3)
        actions = optVarVector[3*(N+1):].reshape(N, 2)
        return (states, actions)

    def initialGuess(self):
        """ Compute a very naive initial guess for optimization variables (states and actions)
        
        DO NOT MODIFY

        :returns: tuple containing initial states (N+1,3) and initial actions (N,2)
        """
        guessStates = np.zeros((self.Nsteps+1, 3))
        for n in range(self.Nsteps + 1):
            # Linear interpolation
            guessStates[n,0] = self.start[0] + (n/self.Nsteps) * (self.goal[0] - self.start[0])
            guessStates[n,1] = self.start[1] + (n/self.Nsteps) * (self.goal[1] - self.start[1])
        guessActions = np.zeros((self.Nsteps, 2))
        guessActions[:,0] = (self.goal[1] - self.start[1]) / (self.Nsteps * self.deltaTime)
        return (guessStates, guessActions)
    
    # Your implementation
    # -----------------------------------------------------------------------
    def objectiveFunction(self, optVarVector, weightLinVel=1.0, weightAngVel=1.0):
        """ Compute the value of the optimization objective function
        
        The objective function should be:
            sum_{i in {1,...,N}} (weightLinVel*(v_i)^2 + weightAngVel*(w_i)^2)
        
        :param optVarVector: vector of optimization variables (N*5+3)
        :param weightLinVel: weighting for linear velocity
        :param weightAngVel: weighting for angular velocity
        :returns: objective function value
        """
        # TODO:
        # Compute and return the objective function value
        # Your answer here
        return 0.0

    def bounds(self):
        """ Return the array of boundaries on optimization variables
        
        Each state should have (-inf, inf) bounds.
        Each each control variable should be bounded:
            Linear velocity: (0, V_MAX)
            Angular velocity: (-W_MAX, W_MAX)
        
        :returns: list of bounds (length is N*5+3), where each bound is tuple (low, high) (low or high can be None if unspecified/unbounded)
        """
        # Specify bounds
        bounds = []
        for n in range(3*(self.Nsteps+1)):
            # TODO: adjust as needed
            # Bounds for state components
            # Your answer here
            bounds.append((None, None))
        for n in range(self.Nsteps):
            # TODO: adjust as needed
            # Bounds for control components
            # Your answer here
            bounds.append((None, None))
            bounds.append((None, None))
        return bounds

    def dynamicsConstraints(self, optVarVector):
        """ Return the array of constraints that correspond to the dynamics

        Each dynamics constraint should be an equality constraint.
        The constraint is satisfied if x[n+1] matches f(x[n], u[n]), where f simulates the dynamics of the robot (unicycle model) at x[n] with control u[n].
        You should also implement constraints for the initial state and final state.
        
        :param optVarVector: vector of optimization variables (N*5+3)
        :returns: a list of constraint values
        """
        states, actions = self.uncombineStateAction(optVarVector)
        constraints = []

        # TODO:
        # Specify initial state constraint. First state should be self.start with 0 yaw rotation.
        # Your answer here
        constraints.extend([])

        # Dynamics
        for n in range(actions.shape[0]):
            # TODO:
            # Specify dynamics constraints
            # Your answer here
            constraints.extend([])

        # TODO:
        # Specify terminal state constraint. Final state should have position be self.goal (ignore yaw rotation).
        # Your answer here
        constraints.extend([])

        return np.array(constraints)

    def collisionConstraints(self, optVarVector):
        """ Return the aray of constraints that correspond to the obstacle avoidance
        
        Each obstacle in the map should generate a constraint.
        The collision constraints should be in the form of inequality constraints.
        The constraint is satisfied when the constraint value is non-negative.

        :param optVarVector: vector of optimization variables (N*5+3)
        :returns: a list of constraint values
        """
        states, actions = self.uncombineStateAction(optVarVector)
        constraints = []
        for obstacle in self.obstacles:
            # TODO:
            # Add the collision constraint.
            # Hint: you should consider the squared distance from the state to the obstacle. The distance should exceed (robotRadius + obstacleRadius)^2 if constraint satisfied
            # Your answer here
            constraints.extend([])
        return np.array(constraints)

    def optimize(self):
        """ Computes the optimization solution
        
        The function minimize() from scipy.optimize should be used.

        :returns: results from optimization, with an additional field for x0 (the initial guess)
        """
        # TODO:
        # Call the minimization function appropriately and return results from optimization.
        # Your answer here
        initialOptVarVector = np.zeros((self.Nsteps*5 + 3)) # TODO: set this to the correct value. Hint: one of the functions in this py file could prove helpful.
        result = minimize(
            fun=lambda x: 0.0, # TODO: set appropriately (Hint: the lambda is just a "dummy function", you should do something like fun=self.SOME_FUNCTION_YOU_IMPLEMENTED)
            x0=np.zeros((self.Nsteps*5 + 3)), # TODO: set appropriately with the start point
            method='SLSQP', # DO NOT MODIFY
            bounds=[(None, None) for i in range(self.Nsteps*5 + 3)], # TODO: set appropriately to implement the variable bounds
            constraints=[], # TODO: set appropriately to encode optimization constraints
            options={'maxiter': 10000, 'ftol': 1e-7, 'disp': True} # DO NOT MODIFY
        )
        # DO NOT MODIFY
        result.x0 = initialOptVarVector
        return result
    # -----------------------------------------------------------------------
