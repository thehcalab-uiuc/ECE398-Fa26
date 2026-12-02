import sys
sys.path.append('./')

import json
import pybullet
import random
import argparse
import numpy as np
from robot.simulation import Simulation
from robot.urdf_object import URDFObject
from robot.r2d2 import R2D2
from assignments.mpc.utils import plotResults
from assignments.mpc.implementation import Implementation


DELTA_TIME = 1.0 / 240.0
MAX_TIME_SECONDS = 120.0


def run(implementationClass, worldFile, headless=False, controlDeltaTime=0.1, horizon=60, N=512, mu=0.0, sigma=0.4, smoothing=0.5):
    """ Runs the main program """

    random.seed(123)
    np.random.seed(123)

    simulation = Simulation(DELTA_TIME, headless=headless, realtime=False if headless else True)
    floor = URDFObject("plane.urdf", fixedBase=True)

    # Load world file
    world = None
    with open(worldFile, 'r') as f:
        world = json.load(f)
    start, goal = world['start'], world['goal']
    obstacles = world['obstacles']

    # Create obstacles
    for obstacle in obstacles:
        position = obstacle['position']
        radius = obstacle['radius']
        height = 1.0
        collision = pybullet.createCollisionShape(shapeType=pybullet.GEOM_CYLINDER, radius=radius, height=height)
        visuals = pybullet.createVisualShape(shapeType=pybullet.GEOM_CYLINDER, radius=radius, length=height, rgbaColor=[0.9, 0.75, 0.1, 1.0])
        cylinder = pybullet.createMultiBody(baseMass=0.0, baseCollisionShapeIndex=collision, baseVisualShapeIndex=visuals, basePosition=[position[0], position[1], height/2.0])

    # Robot
    robot = R2D2(position=(start[0], start[1], 0.5), rotation=pybullet.getQuaternionFromEuler([0, 0, 0]))
    robot.setJointMotor(8, 'position', -0.35) # Set arm to retracted

    # Run implementation
    implementation = implementationClass(robot, start, goal, obstacles, horizon=horizon, N=N, mu=mu, sigma=sigma, smoothing=smoothing, controlDeltaTime=controlDeltaTime)
    currentTime = 0.0
    for i in range(int(MAX_TIME_SECONDS / DELTA_TIME)):
        if currentTime > 1.0:
            # Main functionality after a second to prevent issues with initialization
            implementation.onTick(deltaTime=DELTA_TIME)
            
        robot.tick(DELTA_TIME)
        simulation.step()
        currentTime += DELTA_TIME

        if implementation.done:
            break

    if implementation.reachedGoal:
        print("\nGoal was reached!\n")
    else:
        print("\nGoal was not reached.\n")

    # Get final position
    implementation.finalPosition = robot.getBaseTransform()[0][0:2]

    simulation.cleanup()

    if headless == False:
        plotResults(implementation)

    return implementation


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--worldFile", type=str, default='assignments/mpc/world1.json')
    parser.add_argument("--controlDeltaTime", type=float, default=0.1)
    parser.add_argument("--horizon", type=int, default=60)
    parser.add_argument("--N", type=int, default=512)
    parser.add_argument("--mu", type=float, default=0.0)
    parser.add_argument("--sigma", type=float, default=0.4)
    parser.add_argument("--smoothing", type=float, default=0.5)
    args = parser.parse_args()
    implementation = run(
        Implementation, args.worldFile, headless=False,
        controlDeltaTime=args.controlDeltaTime,
        horizon=args.horizon,
        N=args.N,
        mu=args.mu,
        sigma=args.sigma,
        smoothing=args.smoothing
    )
