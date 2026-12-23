"""
Trajectory Predictor Module for CARLA Simulation
Predicts where the cars around the ego may go, using the Trajectron++ server

Each car gets one box per planner step. How big it is depends on `bound`:
    "samples"   covers the sampled futures
    "gaussian"  chance constraint, with the mean and variance of the samples
    "cvar"      CVaR constraint, with the samples themselves
"""

from statistics import NormalDist

import numpy as np

from trajectron_client import TrajectronClient, carla_map, carla_snapshot, to_carla

SENSING_RANGE = 150.0  # m, must be larger than OBSTACLE_LOOKAHEAD in settings.m


class TrajectoryPredictor:
    def __init__(self, world, ego, port, model, num_samples, bound, coverage, risk, dt, steps):
        """
        coverage: for "samples", the share of them inside the box, along the path
                  and across it. 1.0 keeps every sample.
        risk:     for "gaussian" and "cvar", the risk level of each side of the box,
                  for each car and each step (0.05 = 5%).
        """
        self.world = world
        self.ego = ego
        self.num_samples = int(num_samples)
        self.bound = str(bound)
        self.coverage = coverage
        self.risk = risk
        self.times = dt * np.arange(int(steps))   # 0, dt, 2*dt, ...
        self.client = TrajectronClient("localhost", int(port), model=model, horizon_sec=dt * int(steps))
        self.client.set_map(**carla_map(world.get_map()))
        self.started = False

    def update(self):
        """Sends the current cars. Call it at every planner step: the model needs 2 s of history."""
        ids, xy, headings, types = carla_snapshot(self.world)
        distance = np.linalg.norm(np.array(xy) - xy[ids.index(self.ego.id)], axis=1)
        near = np.flatnonzero(distance < SENSING_RANGE)
        self.now = {ids[i]: (xy[i], headings[i]) for i in near}
        now = self.world.get_snapshot().timestamp.elapsed_seconds
        cars = [ids[i] for i in near]
        xy, headings, types = [xy[i] for i in near], [headings[i] for i in near], [types[i] for i in near]

        if not self.started:
            # Without a past, the model thinks every car is standing still.
            # Give each one 2 s of driving at its current speed.
            speed = [self.world.get_actor(car).get_velocity() for car in cars]
            speed = np.array([[v.x, -v.y] for v in speed])    # the model's y points left
            for ago in np.arange(2.0, 0.0, -0.1):
                self.client.update(cars, xy - ago * speed, headings, types, t=now - ago)
            self.started = True
        self.client.update(cars, xy, headings, types, t=now)

    def predict(self, car_ids):
        """
        For each car, a matrix with one row per planner step:
            x, y         centre of the box, in CARLA coordinates
            half_length  how far the futures spread along the path, in m
            half_width   how far they spread across it, in m
        """
        prediction = self.client.predict(num_samples=self.num_samples)
        return [self._boxes(prediction[car], *self.now[car]) for car in car_ids]

    def _boxes(self, car, now, heading):
        paths = add_start(car.samples, now)
        t = np.append(0.0, car.t)
        previous = np.array(now)
        boxes = []
        for time in self.times:
            points = positions_at(time, t, paths)
            mean = points.mean(axis=0)

            # Direction of the path. A car that barely moves keeps its heading.
            step = mean - previous
            if np.linalg.norm(step) > 0.5:
                heading = np.arctan2(step[1], step[0])
            previous = mean
            along = np.array([np.cos(heading), np.sin(heading)])
            across = np.array([-along[1], along[0]])

            s_min, s_max = self._limits((points - mean) @ along)
            d_min, d_max = self._limits((points - mean) @ across)
            centre = mean + along * (s_min + s_max) / 2 + across * (d_min + d_max) / 2
            boxes.append([*to_carla(centre), (s_max - s_min) / 2, (d_max - d_min) / 2])
        return np.array(boxes)

    def _limits(self, offsets):
        """Lower and upper side of the box in one direction. offsets: one per sample, mean 0."""
        if self.bound == "samples":
            tail = (1 - self.coverage) / 2
            return np.quantile(offsets, [tail, 1 - tail])
        if self.bound == "gaussian":
            z = NormalDist().inv_cdf(1 - self.risk)
            return -z * offsets.std(), z * offsets.std()
        if self.bound == "cvar":
            worst = max(1, int(self.risk * len(offsets)))
            offsets = np.sort(offsets)
            return offsets[:worst].mean(), offsets[-worst:].mean()
        raise ValueError(f"unknown bound: {self.bound}")


def add_start(samples, now):
    """Puts the current position in front of every sampled path."""
    start = np.tile(now, (len(samples), 1, 1))
    return np.concatenate([start, samples], axis=1)


def positions_at(time, t, paths):
    """Position on every path at one time, between the model's own time steps."""
    i = max(np.searchsorted(t, time), 1)
    f = (time - t[i - 1]) / (t[i] - t[i - 1])
    return (1 - f) * paths[:, i - 1] + f * paths[:, i]
