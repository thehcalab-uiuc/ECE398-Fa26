import io
import base64
import numpy as np
import matplotlib.pyplot as plt


def plotResults(implementation, show=True):
    """ Print and plot the trajectory optimization results """

    result = implementation.result
    statesInit, actionsInit = implementation.uncombineStateAction(result.x0)
    states, actions = implementation.uncombineStateAction(result.x)

    print()
    print("Optimization succeeded: {} ({})".format(result.success, result.message))
    print("Cost: {} -> {}".format(implementation.objectiveFunction(result.x0), result.fun))
    print()
    d = implementation.dynamicsConstraints(result.x0)
    print("Dynamics constraint (initial): {}".format(np.max(np.abs(d)) if len(d) > 0 else float('nan')))
    d = implementation.collisionConstraints(result.x0)
    print("Collision constraint (initial): {}".format(np.min(d) if len(d) > 0 else float('nan')))
    print()
    d = implementation.dynamicsConstraints(result.x)
    print("Dynamics constraint (initial): {}".format(np.max(np.abs(d)) if len(d) > 0 else float('nan')))
    d = implementation.collisionConstraints(result.x)
    print("Collision constraint (initial): {}".format(np.min(d) if len(d) > 0 else float('nan')))
    print()
    print("Final position (initial): [{:.3f}, {:.3f}] (goal = {})".format(*statesInit[-1][:2].tolist(), implementation.goal))
    print("Final position (optimized): [{:.3f}, {:.3f}] (goal = {})".format(*states[-1][:2].tolist(), implementation.goal))

    fig = plt.figure(figsize=(10,4))
    ax = fig.subplots(1,1)
    ax.plot(statesInit[:,1], statesInit[:,0], 'r--', label='Initial')
    ax.plot(states[:,1], states[:,0], 'b-', label='Optimized')

    ax.plot([implementation.start[1]], [implementation.start[0]], 'm.', label='Start', markersize=20)
    ax.plot([implementation.goal[1]], [implementation.goal[0]], 'g.', label='Goal', markersize=20)

    for obstacle in implementation.obstacles:
        ax.add_patch(plt.Circle((obstacle['position'][1], obstacle['position'][0]), radius=obstacle['radius'], color='orange', alpha=0.5))

    ax.set_aspect('equal')
    ax.set_xlabel('y (m)')
    ax.set_ylabel('x (m)')
    ax.invert_yaxis()
    ax.set_title('Trajectory optimization results')

    ax.grid()
    ax.legend()
    plt.tight_layout()

    if show:
        plt.show()
    else:
        buf = io.BytesIO()
        plt.savefig(buf, format="jpg")
        buf.seek(0)
        plt.close()
        b64_string = base64.b64encode(buf.read()).decode("utf-8")
        return "data:image/jpg;base64,{}".format(b64_string)
