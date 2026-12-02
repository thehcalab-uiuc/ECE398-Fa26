import io
import base64
import numpy as np
import matplotlib.pyplot as plt


def plotResults(implementation, show=True):
    """ Plot a visualization of the MPC results """

    positions = np.array(implementation.positions)
    reachedGoal = implementation.reachedGoal

    fig = plt.figure(figsize=(10,4))
    ax = fig.subplots(1,1)
    ax.plot(positions[:,1], positions[:,0], 'r-', label='Path')

    ax.plot([implementation.start[1]], [implementation.start[0]], 'm.', label='Start', markersize=20)
    ax.plot([implementation.goal[1]], [implementation.goal[0]], 'g.', label='Goal', markersize=20)

    for obstacle in implementation.obstacles:
        ax.add_patch(plt.Circle((obstacle['position'][1], obstacle['position'][0]), radius=obstacle['radius'], color='orange', alpha=0.5))

    ax.add_patch(plt.Circle(
        (implementation.goal[1], implementation.goal[0]),
        (implementation.goalThreshold),
        color='green',
        fill=True,
        alpha=0.25,
        linestyle='--',
        linewidth=2,
    ))

    ax.plot([implementation.finalPosition[1]], [implementation.finalPosition[0]], 'rx')    

    ax.set_aspect('equal')
    ax.set_xlabel('y (m)')
    ax.set_ylabel('x (m)')
    ax.invert_yaxis()
    ax.set_title('MPPI navigation results ({})'.format('reached goal' if reachedGoal else "didn't reach goal"))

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
