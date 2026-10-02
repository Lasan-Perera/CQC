import numpy as np
import gp7_links as gl
import raw_fk as rf

G = np.array([0.0, 0.0, -9.81])


def gravity_torque(q):
    pivots, frames = rf.joint_pivots_and_link_frames(q)
    coms = rf.link_com_positions(q)
    masses = [l['mass'] for l in gl.LINKS[1:]]

    tau = np.zeros(6)
    for i in range(6):
        o_i, z_i = pivots[i]
        V = np.zeros(3)
        for k in range(i, 6):
            V += masses[k] * (np.array(coms[k]) - o_i)
        tau[i] = -np.dot(G, np.cross(z_i, V))
    return tau
