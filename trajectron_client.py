"""Client for the Trajectron++ server. One file; needs only numpy.

Copy it next to your SUMO / CARLA scripts: it runs in whatever Python the simulator
uses, while the model runs in its own Python 3.9 process (uv run trajectron-server).

    from trajectron_client import TrajectronClient

    p = TrajectronClient("localhost", dt=0.05)   # dt = your simulation step
    p.load_map("C:/sumo/town.net.xml")           # the vehicle models need a map
    while running:
        ids, xy, heading = ...                   # every agent at this tick
        pred = p.step(ids, xy, heading)          # = p.update(...) then p.predict()
        pred.most_likely                         # [N, T, 2]
        pred[ids[0]].most_likely                 # [T, 2] for one agent

World frame: metres, right-handed; headings in radians, counter-clockwise from +x.
sumo_snapshot() and carla_snapshot() at the bottom convert from the simulators.

Wire format (also implemented by matlab/TrajectronClient.m and trajectron_server):
every message is a 16-byte header + payload, little-endian.

    header      "TPP", uint8 version, uint8 type, uint8 status (0 ok, 1 error: payload is
                the message), uint16 0, uint32 request id, uint32 payload length
    HELLO       -> JSON {models, session}
    CONFIGURE   JSON settings -> JSON session settings
    LOAD_MAP    JSON {"path"} -> JSON map stats
    SET_MAP     uint32 count, then per element: uint8 kind (0 lane, 1 road area, 2 ped area);
                lane: uint32 n_left, n_right, float32 left[n_left,2], right[n_right,2];
                others: uint32 n, float32 polygon[n,2]               -> JSON map stats
    UPDATE      float64 t, uint32 N, uint32 has_heading, int64 ids[N], float32 xy[N,2],
                float32 heading[N] (if has_heading), uint8 types[N]  -> empty
    PREDICT     uint32 num_samples, uint32 flags (1 modes, 2 cov), int64 seed (-1 random)
                -> uint32 N, T, K, S, flags (256 = no map loaded); float32 t[T];
                   int64 ids[N]; float32 most_likely[N,T,2]; if flags & 1: probs[N,K],
                   modes[N,K,T,2]; if flags & 2: cov[N,K,T,3] (xx, xy, yy);
                   if S: samples[N,S,T,2]
    STEP        UPDATE payload + PREDICT payload -> PREDICT reply
    RESET, PING empty -> empty
"""

import json
import math
import socket
import struct
import time

import numpy as np

VERSION = 1
HEADER = struct.Struct("<3sBBBHII")
HELLO, CONFIGURE, LOAD_MAP, SET_MAP, UPDATE, PREDICT, STEP, RESET, PING = range(1, 10)
UNKNOWN, VEHICLE, PEDESTRIAN, BICYCLE, MOTORCYCLE = range(5)  # = trajdata.AgentType
TYPE_NAMES = {"unknown": 0, "vehicle": 1, "car": 1, "pedestrian": 2, "walker": 2,
              "person": 2, "bicycle": 3, "motorcycle": 4}
WANT_MODES, WANT_COV, NO_MAP = 1, 2, 256


class TrajectronError(RuntimeError):
    """The server refused a request; the message says why."""


class Prediction:
    """Predictions for every agent the model predicts.

    ids [N], t [T] (s after now), most_likely [N,T,2], probs [N,K] (high to low),
    modes [N,K,T,2], cov [N,K,T,2,2], samples [N,S,T,2], no_map.
    probs/modes need modes=True, cov needs cov=True, samples need num_samples > 0.
    pred[agent_id] gives the same fields for one agent.
    """

    def __init__(self, **fields):
        self.__dict__.update(fields)

    def __len__(self):
        return len(self.ids)

    def __iter__(self):
        return (self[a] for a in self.ids)

    def __contains__(self, agent_id):
        return agent_id in self.ids

    def __getitem__(self, agent_id):
        i = self.ids.index(agent_id)
        one = lambda a: None if a is None else a[i]
        return Prediction(id=agent_id, t=self.t, most_likely=self.most_likely[i], probs=one(self.probs),
                          modes=one(self.modes), cov=one(self.cov), samples=self.samples[i])

    def __repr__(self):
        return "Prediction(%d agents, %d steps)" % (len(self.ids), len(self.t))


class TrajectronClient:
    """A session on the server. Agents, map and settings live on the server.

    dt: your simulation step. update() without t advances time by dt. Any value works:
    the server resamples to the model's step (0.5 s for nuScenes).
    Extra keyword arguments go to configure().
    """

    def __init__(self, host="localhost", port=4747, dt=None, timeout=60.0, **settings):
        self.dt, self.t = dt, None
        self._rid = 0
        self._wire = {}  # your id -> int64 sent to the server
        self._yours = {}  # int64 -> your id
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        hello = self._json(HELLO, b"")
        self.models, self.config = hello["models"], hello["session"]
        if settings:
            self.configure(**settings)

    # -------------------------------------------------- setup

    def configure(self, **settings):
        """Changes this session's settings; returns all of them. All optional:

        model        a name from .models (default: nuScenes base)
        output_dt    step of the returned paths in s; 0 = the model's own (0.5 s)
        horizon_sec  how far ahead; default = training horizon (6 s for nuScenes)
        max_modes    how many modes to return, most likely first (0 = all 25).
                     Samples always use all modes.
        adapt        adaptive models: adapt to each agent's history (default True)
        """
        self.config = self._json(CONFIGURE, json.dumps(settings).encode())
        return self.config

    def load_map(self, path):
        """Uses a SUMO .net.xml that is on the server's machine."""
        return self._json(LOAD_MAP, json.dumps({"path": str(path)}).encode())

    def set_map(self, lanes=(), road_areas=(), ped_areas=()):
        """Sends your own map. lanes: (left_edge, right_edge) pairs of [n, 2] point lists
        along the lane; road_areas, ped_areas: polygons [n, 2]. World frame, metres."""
        f32 = lambda pts: np.asarray(pts, "<f4").reshape(-1, 2).tobytes()
        parts = [struct.pack("<I", len(lanes) + len(road_areas) + len(ped_areas))]
        for left, right in lanes:
            parts += [struct.pack("<BII", 0, len(left), len(right)), f32(left), f32(right)]
        for kind, polygons in ((1, road_areas), (2, ped_areas)):
            for poly in polygons:
                parts += [struct.pack("<BI", kind, len(poly)), f32(poly)]
        return self._json(SET_MAP, b"".join(parts))

    def clear_map(self):
        return self._json(SET_MAP, b"")

    def reset(self):
        """Forgets all agents (keeps map and settings)."""
        self._call(RESET, b"")
        self.t = None

    # -------------------------------------------------- every tick

    def update(self, ids, positions, headings=None, types=VEHICLE, t=None):
        """Sends every agent present now; agents left out are forgotten.

        ids        anything hashable (SUMO's strings, CARLA's ints, ...)
        positions  [N, 2] metres
        headings   [N] radians, or None to infer from motion (give them for vehicles)
        types      one for all or one per agent: VEHICLE, PEDESTRIAN, ... or "car", "walker"
        t          simulation time in s (default: last t + dt)
        """
        self._call(UPDATE, self._update_bytes(ids, positions, headings, types, t))

    def predict(self, num_samples=0, modes=False, cov=False, seed=None):
        """Predicts every agent the model can (vehicles and pedestrians), in one pass."""
        return self._read_prediction(self._call(PREDICT, self._predict_bytes(num_samples, modes, cov, seed)))

    def step(self, ids, positions, headings=None, types=VEHICLE, t=None,
             num_samples=0, modes=False, cov=False, seed=None):
        """update() and predict() in one round trip."""
        payload = self._update_bytes(ids, positions, headings, types, t) + \
            self._predict_bytes(num_samples, modes, cov, seed)
        return self._read_prediction(self._call(STEP, payload))

    def ping(self, repeats=200):
        """Median round trip of an empty message, in ms."""
        times = []
        for _ in range(repeats):
            t0 = time.perf_counter()
            self._call(PING, b"")
            times.append(time.perf_counter() - t0)
        return 1e3 * float(np.median(times))

    def close(self):
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # -------------------------------------------------- internals

    def _update_bytes(self, ids, positions, headings, types, t):
        ids = list(ids)
        n = len(ids)
        if t is None:
            if self.t is not None and self.dt is None:
                raise ValueError("pass t=... or create the client with dt=...")
            t = 0.0 if self.t is None else self.t + self.dt
        self.t = float(t)
        wire = []
        for a in ids:
            if a not in self._wire:
                w = a if isinstance(a, (int, np.integer)) and not isinstance(a, bool) and a >= 0 \
                    else -1 - len(self._wire)  # non-integer ids get negative numbers
                self._wire[a], self._yours[int(w)] = int(w), a
            wire.append(self._wire[a])
        if isinstance(types, (int, str)):
            types = [types] * n
        types = [TYPE_NAMES[x.lower()] if isinstance(x, str) else int(x) for x in types]
        out = struct.pack("<dII", self.t, n, headings is not None) + np.asarray(wire, "<i8").tobytes() \
            + np.asarray(positions, "<f4").reshape(n, 2).tobytes()
        if headings is not None:
            out += np.asarray(headings, "<f4").reshape(n).tobytes()
        return out + np.asarray(types, "u1").tobytes()

    @staticmethod
    def _predict_bytes(num_samples, modes, cov, seed):
        flags = (WANT_MODES if modes else 0) | (WANT_COV if cov else 0)
        return struct.pack("<IIq", num_samples, flags, -1 if seed is None else seed)

    def _read_prediction(self, buf):
        n, T, K, S, flags = struct.unpack_from("<5I", buf)
        off = 20

        def take(dtype, *shape):
            nonlocal off
            a = np.frombuffer(buf, dtype, int(np.prod(shape)), off).reshape(shape)
            off += a.nbytes
            return a.astype(np.float64) if dtype == "<f4" else a

        t = take("<f4", T)
        ids = [self._yours.get(int(w), int(w)) for w in take("<i8", n)]
        most_likely = take("<f4", n, T, 2)
        probs = modes = cov = None
        if flags & WANT_MODES:
            probs, modes = take("<f4", n, K), take("<f4", n, K, T, 2)
        if flags & WANT_COV:
            c = take("<f4", n, K, T, 3)
            cov = np.stack([c[..., 0], c[..., 1], c[..., 1], c[..., 2]], -1).reshape(n, K, T, 2, 2)
        samples = take("<f4", n, S, T, 2)
        return Prediction(ids=ids, t=t, most_likely=most_likely, probs=probs, modes=modes,
                          cov=cov, samples=samples, no_map=bool(flags & NO_MAP))

    def _call(self, kind, payload):
        self._rid = (self._rid + 1) % 2**32
        self.sock.sendall(HEADER.pack(b"TPP", VERSION, kind, 0, 0, self._rid, len(payload)) + payload)
        _magic, _v, _kind, status, _r, rid, length = HEADER.unpack(self._recv(HEADER.size))
        body = self._recv(length)
        if rid != self._rid:
            raise TrajectronError("out of sync with the server")
        if status:
            raise TrajectronError(body.decode("utf-8", "replace"))
        return body

    def _json(self, kind, payload):
        return json.loads(self._call(kind, payload))

    def _recv(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("server closed the connection")
            buf += chunk
        return bytes(buf)


# ====================================================================== simulators


def sumo_snapshot(traci):
    """(ids, positions, headings, types) of every vehicle and person in SUMO, for update().

    SUMO gives the front bumper; positions are moved back half a length to the centre
    (nuScenes boxes are centred). SUMO angles are degrees clockwise from north.
    """
    ids, xy, heading, types = [], [], [], []
    two_wheelers = {"bicycle": BICYCLE, "motorcycle": MOTORCYCLE, "moped": MOTORCYCLE}
    for v in traci.vehicle.getIDList():
        x, y = traci.vehicle.getPosition(v)
        h = math.radians(90 - traci.vehicle.getAngle(v))
        half = traci.vehicle.getLength(v) / 2
        ids.append(v)
        xy.append((x - half * math.cos(h), y - half * math.sin(h)))
        heading.append(h)
        types.append(two_wheelers.get(traci.vehicle.getVehicleClass(v), VEHICLE))
    for p in traci.person.getIDList():
        ids.append("person:" + p)
        xy.append(traci.person.getPosition(p))
        heading.append(math.radians(90 - traci.person.getAngle(p)))
        types.append(PEDESTRIAN)
    return ids, xy, heading, types


# CARLA is left-handed (y points right). These helpers flip y, like CARLA's SUMO
# co-simulation does; to_carla() flips predictions back. Not yet tested with CARLA.


def carla_snapshot(world):
    """(ids, positions, headings, types) of every vehicle and walker in CARLA, for update()."""
    ids, xy, heading, types = [], [], [], []
    for pattern, kind in (("vehicle.*", VEHICLE), ("walker.pedestrian.*", PEDESTRIAN)):
        for a in world.get_actors().filter(pattern):
            tf = a.get_transform()
            yaw, box = math.radians(tf.rotation.yaw), a.bounding_box.location
            # Box centre. Not tf.transform(box): that would change the car's own bounding box.
            x = tf.location.x + box.x * math.cos(yaw) - box.y * math.sin(yaw)
            y = tf.location.y + box.x * math.sin(yaw) + box.y * math.cos(yaw)
            ids.append(a.id)
            xy.append((x, -y))
            heading.append(-yaw)
            types.append(kind)
    return ids, xy, heading, types


def to_carla(points):
    """Predicted points [..., 2] back to CARLA coordinates."""
    a = np.array(points, dtype=np.float64)
    a[..., 1] *= -1
    return a


def carla_map(carla_map, step=2.0):
    """Map from a carla.Map, for client.set_map(**carla_map(world.get_map())).

    Each driving-lane piece between two waypoints `step` m apart becomes a lane (inside
    junctions: road area without lines, like nuScenes); sidewalks become ped areas.
    """
    import carla

    def edges(wp):
        c, r, w = wp.transform.location, wp.transform.get_right_vector(), wp.lane_width / 2
        return (c.x - r.x * w, -(c.y - r.y * w)), (c.x + r.x * w, -(c.y + r.y * w))

    lanes, roads, peds = [], [], []
    for wp in carla_map.generate_waypoints(step):  # driving lanes
        for nxt in wp.next(step):
            (l0, r0), (l1, r1) = edges(wp), edges(nxt)
            if wp.is_junction:
                roads.append([l0, l1, r1, r0])
            else:
                lanes.append(([l0, l1], [r0, r1]))
        side = wp.get_right_lane()
        if side is not None and side.lane_type == carla.LaneType.Sidewalk:
            for nxt in side.next(step):
                (l0, r0), (l1, r1) = edges(side), edges(nxt)
                peds.append([l0, l1, r1, r0])
    return {"lanes": lanes, "road_areas": roads, "ped_areas": peds}
