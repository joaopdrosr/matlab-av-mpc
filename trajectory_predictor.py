"""
Trajectory Predictor Module for CARLA Simulation
Predicts where the cars around the ego may go, using the Trajectron++ server

Each car gets 1 to MAX_GROUPS groups of similar futures. The planner treats
every group as one obstacle.
"""

import numpy as np
from sklearn.mixture import GaussianMixture
from threadpoolctl import threadpool_limits

from trajectron_client import TrajectronClient, carla_map, carla_snapshot, to_carla

SENSING_RANGE = 150.0  # m, must be larger than OBSTACLE_LOOKAHEAD in settings.m
NUM_SAMPLES = 10000    # fewer samples make the number of groups jump around


class TrajectoryPredictor:
    def __init__(self, world, ego, port, model, max_groups):
        self.world = world
        self.ego = ego
        self.max_groups = int(max_groups)
        self.client = TrajectronClient("localhost", int(port), model=model)
        self.client.set_map(**carla_map(world.get_map()))

    def update(self):
        """Sends the current cars. Call it at every planner step: the model needs 2 s of history."""
        ids, xy, headings, types = carla_snapshot(self.world)
        distance = np.linalg.norm(np.array(xy) - xy[ids.index(self.ego.id)], axis=1)
        near = np.flatnonzero(distance < SENSING_RANGE)
        self.now = {ids[i]: xy[i] for i in near}
        self.client.update([ids[i] for i in near], [xy[i] for i in near],
                           [headings[i] for i in near], [types[i] for i in near],
                           t=self.world.get_snapshot().timestamp.elapsed_seconds)

    def predict(self, car_ids, dt, steps):
        """
        For each car, a list of groups, the most likely first. A group has:
            prob  share of the sampled trajectories
            path  mean path [steps, 2] in CARLA x, y, at t = 0, dt, 2*dt, ...
        """
        prediction = self.client.predict(num_samples=NUM_SAMPLES)
        times = dt * np.arange(int(steps))
        return [self._groups(prediction[car], self.now[car], times) for car in car_ids]

    def _groups(self, car, now, times):
        group = find_groups(car.samples[:, -1], self.max_groups)
        groups = []
        for g in np.unique(group):
            mean = np.vstack([now, car.samples[group == g].mean(axis=0)])
            t = np.append(0.0, car.t)
            path = np.column_stack([np.interp(times, t, mean[:, 0]), np.interp(times, t, mean[:, 1])])
            groups.append({"prob": float(np.mean(group == g)), "path": to_carla(path)})
        return sorted(groups, key=lambda g: -g["prob"])


def find_groups(ends, max_groups):
    """
    Group number of each trajectory, from where it ends. Fits a Gaussian mixture
    with 1, 2, ... groups and keeps the one with the lowest score: BIC plus a
    penalty for groups that overlap (known as ICL).
    """
    best_score = np.inf
    with threadpool_limits(1):  # small problem: one thread is faster
        for k in range(1, max_groups + 1):
            gmm = GaussianMixture(k, random_state=0).fit(ends)
            p = gmm.predict_proba(ends)
            overlap = -np.sum(p * np.log(p + 1e-12))
            score = gmm.bic(ends) + 2 * overlap
            if score < best_score:
                best_score, group = score, p.argmax(axis=1)
    return group
