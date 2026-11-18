import pybullet
import numpy as np
from robot.simulation import Simulation
from robot.urdf_object import URDFObject
from robot.r2d2 import R2D2


def robotSetCommand(simMode, robot, linear, angular):
    """ Set a robot's motion command """
    if simMode == 'immediate':
        # Force velocity to immediately achieve desired, and force robot to always be upright
        robotWorldPosition, robotWorldRotation = robot.getBaseTransform()
        robotWorldRotationM = np.array(pybullet.getMatrixFromQuaternion(robotWorldRotation)).reshape(3, 3)
    
        pybullet.resetBasePositionAndOrientation(robot._objectID, robotWorldPosition, pybullet.getQuaternionFromEuler([0.0, 0.0, np.arctan2(robotWorldRotationM[1,0], robotWorldRotationM[0,0])]))
        pybullet.resetBaseVelocity(
            objectUniqueId=robot._objectID,
            linearVelocity=(robotWorldRotationM @ np.array([0.0, linear, 0.0])).tolist(),
            angularVelocity=(robotWorldRotationM @ np.array([0.0, 0.0, angular])).tolist(),
        )
    elif simMode == 'controller':
        # Use default controller
        robot.sendCommand(linear, angular)
    else:
        raise ValueError("Invalid sim mode")
    

def simulate(implementation, simMode='immediate', deltaTime=1.0/240.0, maxTime=100.0):
    """ Simulate the robot navigation """
    simulation = Simulation(deltaTime)

    floor = URDFObject("plane.urdf", fixedBase=True)
    if simMode == 'immediate':
        robot = URDFObject('r2d2.urdf', position=(implementation.start[0], implementation.start[1], 0.5), rotation=pybullet.getQuaternionFromEuler([0, 0, 0.0]), fixedBase=False)
    elif simMode == 'controller':
        robot = R2D2(position=(implementation.start[0], implementation.start[1], 0.5), rotation=pybullet.getQuaternionFromEuler([0, 0, 0.0]))
    else:
        raise ValueError("Invalid sim mode")
    robot.setJointMotor(8, 'position', -0.35) # Set arm to retracted

    for obstacle in implementation.obstacles:
        position = obstacle['position']
        radius = obstacle['radius']
        height = 1.0
        collision = pybullet.createCollisionShape(shapeType=pybullet.GEOM_CYLINDER, radius=radius, height=height)
        visuals = pybullet.createVisualShape(shapeType=pybullet.GEOM_CYLINDER, radius=radius, length=height, rgbaColor=[0.9, 0.75, 0.1, 1.0])
        cylinder = pybullet.createMultiBody(baseMass=0.0, baseCollisionShapeIndex=collision, baseVisualShapeIndex=visuals, basePosition=[position[0], position[1], height/2.0])

    states, controls = implementation.uncombineStateAction(implementation.result.x)
    controlsTimes = implementation.deltaTime * np.arange(controls.shape[0])

    currentTime = 0.0
    executionTime = 0.0
    for i in range(int(maxTime / deltaTime)):
        if currentTime > 1.0:
            # Main functionality after a second to prevent issues with initialization
            if executionTime > controlsTimes.max(): # Done - set to 0 velocity and quit
                robotSetCommand(simMode, robot, 0.0, 0.0)
                break

            # Set control
            control = controls[np.where(executionTime - controlsTimes >= 0.0, executionTime - controlsTimes, float('inf')).argmin()]
            robotSetCommand(simMode, robot, control[0], control[1])
            executionTime += deltaTime

        robot.tick(deltaTime)
        simulation.step()
        currentTime += deltaTime
    
    simulation.cleanup()
