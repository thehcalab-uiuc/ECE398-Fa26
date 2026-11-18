import sys
sys.path.append('./')

import json
import random
import argparse
import numpy as np
from assignments.trajopt.implementation import Implementation
from assignments.trajopt.simulate import simulate
from assignments.trajopt.utils import plotResults


def run(implementationClass, worldFile, headless=False):
    """ Runs the main program """

    random.seed(123)
    np.random.seed(123)

    with open(worldFile, 'r') as fp:
        world = json.load(fp)
    
    implementation = implementationClass(start=world['start'], goal=world['goal'], obstacles=world['obstacles'])
    implementation.result = implementation.optimize()

    return implementation


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--worldFile", type=str, default='assignments/trajopt/world.json')
    parser.add_argument("--simMode", type=str, default='immediate')
    args = parser.parse_args()
    implementation = run(Implementation, args.worldFile)
    plotResults(implementation, show=True)
    simulate(implementation, args.simMode)
