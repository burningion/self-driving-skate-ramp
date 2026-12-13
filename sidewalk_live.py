"""
The self-steering, live: front colour pictures -> the small sidewalk network (on the
GPU, through TensorRT) -> the sidewalk's edges -> where the ramp is on it
(autosteer.Estimator) -> which way the steering should be tapped (autosteer.Controller).

camera.py runs one Autosteer and feeds it pictures, the gyro and the control loop's
state. In "shadow" mode it only watches: what it would do is shown on the web page
and written into the recording, and nothing is sent to the actuator. In "on" mode
its taps are sent to control_steering.py, which decides whether to use them (arm switch held,
driving, the driver not steering: see the top of control_steering.py).

It needs a folder (camera.py: AUTOSTEER_DIR) holding
    sidewalk_net.onnx       from train_sidewalk.py
    camera_pose.json        from sidewalk_geometry.py (any recent run's)
    steering_model.json     from steering_replay.py
and optionally, when driving with the skate ramp mounted (--with-ramp):
    steering_model_ramp.json  from steering_replay.py --ramp (else ramp_params defaults)
    ramp_mask.json          {"width": 640, "height": 480, "polygons": [[[x, y], ...], ...]}
the outlines of those parts in the picture. Nothing inside them is taken for sidewalk
and they are never taken for a sidewalk's edge. They show in red on the live view;
camera.py's /front.png is a clean full-size picture to draw them from. Redo it when
the jack's driving height changes; delete it when the ramp is off.
The first start after a new sidewalk_net.onnx takes a few minutes: the network is
converted for this machine's GPU (sidewalk_net.engine, kept beside it).

Try it on an exported run, against what sidewalk_geometry.py found from the big model's labels:
    python sidewalk_live.py FOLDER RUN_DIR
"""
import ctypes
import json
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque

from multiprocessing.connection import Connection

import numpy as np
import pandas as pd

from autosteer import DEG, Controller, Estimator, Params, RollTracker, ramp_params
from sidewalk_geometry import Ground, find_edges, to_geometry

TRTEXEC = "/usr/src/tensorrt/bin/trtexec"
VISION_HZ = 10              # pictures looked at per second (the camera makes 30)
MIN_WIDTH_M, MAX_WIDTH_M = 0.7, 2.5     # two edges further apart or closer than this are not a sidewalk
WIDTHS_KEPT, WIDTHS_NEEDED = 150, 15    # the usual width is the median of the last so many two-edge pictures
CONTROL_GAP_S = 0.5         # the control loop silent for this long: start the estimate afresh
TAP_ADDR = ("127.0.0.1", 47801)     # control_steering.py listens here for the taps (its AUTOSTEER_ADDR)
PICTURES_STALE_S = 0.5      # no picture looked at for this long: send no taps (the driver steers)
RAMP_MASK = "ramp_mask.json"
RAMP_MODEL = "steering_model_ramp.json"
RAMP_MARGIN_PX = 8          # the ramp's outlines are grown by this for the edge finding: the ramp shakes on the jack
STREET_EDGE_M = 1.0         # in "street" follow mode, ride this far left of the right road/grass edge (m)


def ramp_hidden(folder, h, w, margin=0):
    """ramp_mask.json -> bool (h, w), True where the ramp is in the picture. None if the folder has no such file."""
    path = os.path.join(os.path.expanduser(folder), RAMP_MASK)
    if not os.path.isfile(path):
        return None
    import cv2
    with open(path) as f:
        m = json.load(f)
    scale = (w / m["width"], h / m["height"])
    out = np.zeros((h, w), np.uint8)
    cv2.fillPoly(out, [np.round(np.array(p, float) * scale).astype(np.int32) for p in m["polygons"]], 1)
    if margin:
        out = cv2.dilate(out, np.ones((2 * margin + 1, 2 * margin + 1), np.uint8))
    return out.astype(bool)


class Net:
    """sidewalk_net.onnx on the GPU. mask(bgr picture) -> bool array, True where it sees sidewalk."""

    def __init__(self, onnx, say=print):
        import tensorrt as trt
        engine = os.path.splitext(onnx)[0] + ".engine"
        if not os.path.isfile(engine) or os.path.getmtime(engine) < os.path.getmtime(onnx):
            say("converting the sidewalk network for this GPU (a few minutes, once)")
            tmp = engine + ".partial"
            r = subprocess.run([TRTEXEC, f"--onnx={onnx}", "--fp16", f"--saveEngine={tmp}", "--skipInference"],
                               capture_output=True, text=True)
            if r.returncode or not os.path.isfile(tmp):
                raise RuntimeError("trtexec failed: " + (r.stdout + r.stderr)[-400:])
            os.replace(tmp, engine)
        self._logger = trt.Logger(trt.Logger.WARNING)
        with open(engine, "rb") as f:
            self._engine = trt.Runtime(self._logger).deserialize_cuda_engine(f.read())
        if self._engine is None:
            raise RuntimeError(f"could not load {engine} (delete it to have it converted again)")
        self._ctx = self._engine.create_execution_context()
        names = [self._engine.get_tensor_name(i) for i in range(self._engine.num_io_tensors)]
        shapes = [tuple(self._engine.get_tensor_shape(n)) for n in names]
        if len(names) != 2 or len(shapes[0]) != 4 or shapes[0][:2] != (1, 3):
            raise RuntimeError(f"unexpected network: {dict(zip(names, shapes))}")
        self.h, self.w = shapes[0][2:]
        cuda = self._cuda = ctypes.CDLL("libcudart.so")
        cuda.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        cuda.cudaMemcpy.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
        self._host = [np.zeros(s, np.float32) for s in shapes]
        self._dev = []
        for a in self._host:
            p = ctypes.c_void_p()
            if cuda.cudaMalloc(ctypes.byref(p), a.nbytes):
                raise RuntimeError("no GPU memory for the sidewalk network")
            self._dev.append(p)

    def mask(self, bgr):
        if bgr.shape[:2] != (self.h, self.w):
            import cv2
            bgr = cv2.resize(bgr, (self.w, self.h), interpolation=cv2.INTER_AREA)
        inp, out = self._host
        inp[0] = bgr[:, :, ::-1].transpose(2, 0, 1)                 # BGR -> RGB, channels first
        inp *= 1 / 255.0
        cuda, (d_in, d_out) = self._cuda, self._dev
        if (cuda.cudaMemcpy(d_in, inp.ctypes.data, inp.nbytes, 1)                    # 1 = host to device
                or not self._ctx.execute_v2([d_in.value, d_out.value])
                or cuda.cudaMemcpy(out.ctypes.data, d_out, out.nbytes, 2)):          # 2 = device to host
            raise RuntimeError("the sidewalk network failed to run")
        return out[0, 0] > 0.5


class Geometry:
    """A sidewalk mask -> offset from the centre line and heading, for the front camera."""

    def __init__(self, pose, folder=None):
        self.pose = dict(pose)
        self._down0 = np.asarray(pose["down"], float)
        self.ground = Ground(**pose)
        self.top = self.ground.top_row()
        self.widths = deque(maxlen=WIDTHS_KEPT)
        self.folder = folder                # where ramp_mask.json is, if anywhere
        self._hidden = (None, None)         # (picture size, where the ramp is in a picture that size)

    def _ground_for_roll(self, roll_rad=0.0):
        """Rotate the baseline 'down' vector by dynamic roll (+ = rolled left)."""
        if abs(roll_rad) <= 1e-4:
            return self.ground, self.top
        c, s = float(np.cos(roll_rad)), float(np.sin(roll_rad))
        d0 = self._down0
        down = [c * d0[0] - s * d0[1], s * d0[0] + c * d0[1], float(d0[2])]
        g = Ground(**{**self.pose, "down": down})
        return g, g.top_row()

    def hidden(self, shape):
        if self._hidden[0] != shape:
            self._hidden = (shape, ramp_hidden(self.folder, *shape, RAMP_MARGIN_PX) if self.folder else None)
        return self._hidden[1]

    def visible(self, mask):
        """The mask without what is behind the ramp's own parts."""
        hidden = self.hidden(mask.shape)
        return mask if hidden is None else mask & ~hidden

    def measure(self, mask, roll_rad=0.0, right_edge_m=None):
        """{"edges": 0, 1 or 2, "offset": m, "heading": rad, "width": m or None, "why": why not, if edges is 0}"""
        ground, top = self._ground_for_roll(roll_rad)
        lines = pd.DataFrame([{"frame": 0, "paved_frac": float(mask.mean()),
                               **find_edges(mask, top, self.hidden(mask.shape))}])
        if right_edge_m:
            with np.errstate(invalid="ignore"):
                g = to_geometry(lines, ground, False, right_edge_m=right_edge_m)[0].iloc[0]
            edges, why = int(g.edges), str(g.why)
            if not edges:
                return {"edges": 0, "offset": np.nan, "heading": np.nan, "width": None, "why": why}
            return {"edges": edges, "offset": float(g.offset_m), "heading": float(g.heading_rad),
                    "width": None, "why": ""}
        usual = float(np.median(self.widths)) if len(self.widths) >= WIDTHS_NEEDED else None
        with np.errstate(invalid="ignore"):
            g = to_geometry(lines, ground, False, usual)[0].iloc[0]
        edges, why = int(g.edges), str(g.why)
        if edges == 2 and not MIN_WIDTH_M < g.width_m < MAX_WIDTH_M:
            edges, why = 0, "edges not a sidewalk's width apart"
        elif edges == 2:
            self.widths.append(float(g.width_m))
        elif edges == 1 and usual is None:
            edges, why = 0, "one edge, and the sidewalk's width isn't known yet"
        if not edges:
            return {"edges": 0, "offset": np.nan, "heading": np.nan, "width": usual, "why": why}
        return {"edges": edges, "offset": float(g.offset_m), "heading": float(g.heading_rad),
                "width": float(g.width_m) if edges == 2 else usual, "why": ""}


def load(folder):
    """(onnx path, front camera pose, Params) from the folder, or raises FileNotFoundError naming what is missing."""
    folder = os.path.expanduser(folder)
    paths = [os.path.join(folder, n) for n in ("sidewalk_net.onnx", "camera_pose.json", "steering_model.json")]
    for p in paths:
        if not os.path.isfile(p):
            raise FileNotFoundError(f"no {p}")
    with open(paths[1]) as f:
        pose = json.load(f)["front"]
    params = Params()
    with open(paths[2]) as f:
        for k, v in json.load(f).items():
            if hasattr(params, k):
                setattr(params, k, v)
    return paths[0], pose, params


def load_ramp_params(folder, base):
    """Load steering_model_ramp.json if present in folder; else derive top-heavy defaults from base."""
    params = ramp_params(base)
    path = os.path.join(os.path.expanduser(folder), RAMP_MODEL)
    if os.path.isfile(path):
        with open(path) as f:
            for k, v in json.load(f).items():
                if hasattr(params, k):
                    setattr(params, k, v)
        return params, path
    return params, None


class Autosteer(threading.Thread):
    """
    picture(), gyro() and control() are called from camera.py's threads as things arrive;
    none of them waits. The network and the edge finding run in a process of their own
    (serve(), below), so that they never hold up the cameras or the recording; this
    thread passes pictures to it. The estimate advances in control(), once per message
    from the control loop (50 a second).
    """

    def __init__(self, folder, mode="shadow", say=print, log=None, stop=None):
        super().__init__(name="autosteer", daemon=True)
        self.folder, self.say, self.log = folder, say, log or (lambda t, values: None)
        self.stop = stop or threading.Event()
        self.mode = mode if mode in ("off", "shadow") else "shadow"     # "off", "shadow" or "on"; never starts "on"
        self.follow = "sidewalk"            # "sidewalk" (centre between edges) or "street" (STREET_EDGE_M from right edge)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._looked_at = -1e9              # when a picture was last looked at (with or without a result)
        self.problem = "starting"           # why it can't work, or None once it can
        self.mask = None                    # the newest mask, for drawing on the live view
        self.hidden = None                  # where the ramp is in the picture (ramp_mask.json), for the live view
        self._lock = threading.Lock()
        self._new = threading.Condition(self._lock)
        self._picture = None                # (time, roll_rad, bgr) waiting to be looked at
        self._last_picture = 0.0
        self._seen = []                     # measurements waiting for control() to use them
        self._gyro = [0.0, 0.0, 0]          # yaw_sum, roll_sum, count since the last control message
        self._accel = [0.0, 0.0, 0]         # ax_sum, ay_sum, count since the last control message
        self._p = self._p_ramp = None
        self._with_ramp = False
        self._est = self._ctl = None
        self._roll = RollTracker()
        self._roll_dyn = 0.0                # latest dynamic roll (+ = rolled left), snapshotted per picture
        self._last = {"t": 0.0, "steer": 0}
        self._view = {}                     # for the web page
        self._rate = 0.0

    # ---- called from camera.py ----
    def set_mode(self, mode):
        if mode not in ("off", "shadow", "on"):
            return False
        with self._lock:
            self.mode = mode
            self._est = None                # start afresh when switched on
            self._seen = []
            self._view, self.mask = {}, None
        return True

    def set_follow(self, follow):
        if follow not in ("sidewalk", "street"):
            return False
        with self._lock:
            if follow != self.follow:
                self.follow = follow
                self._est = None            # drop old sidewalk/street lock: steer straight until new edge agrees
                self._seen = []
                self._view = {}
        return True

    def picture(self, t, bgr):
        """A front colour picture. Takes a copy of one in three; the rest cost nothing."""
        if self.mode == "off" or self.problem or t - self._last_picture < 1.0 / VISION_HZ - 0.01:
            return
        self._last_picture = t
        with self._new:
            self._picture = (t, self._roll_dyn, bgr.copy())
            self._new.notify()

    def gyro(self, yaw_rate, roll_rate=0.0):
        """rad/s about the camera's y axis (+ = turning right) and z axis (+ = rolling right)."""
        g = self._gyro
        g[0] += yaw_rate
        g[1] += roll_rate
        g[2] += 1

    def accel(self, ax, ay):
        """m/s2 along the camera's x (right) and y (down) axes, for dynamic roll compensation."""
        a = self._accel
        a[0] += ax
        a[1] += ay
        a[2] += 1

    def control(self, msg):
        """One state message from control_steering.py."""
        if self._p is None or self.mode == "off":
            return
        t = msg.get("t", time.time())
        with_ramp = bool(msg.get("with_ramp"))
        vesc = [v["erpm"] for v in (msg.get("vesc") or {}).values() if v]
        erpm = float(np.mean(vesc)) if vesc else 0.0
        with self._lock:
            seen, self._seen = self._seen, []
            (yaw_tot, roll_tot, ng), self._gyro = self._gyro, [0.0, 0.0, 0]
            (ax_tot, ay_tot, na), self._accel = self._accel, [0.0, 0.0, 0]
            dt = t - self._last["t"]
            if self.mode == "on" and self._last["t"] and dt > 5.0:
                self.mode = "shadow"        # control_steering.py was restarted: ON has to be asked for again
                self.say("autosteer -> shadow (control_steering.py had stopped)")
            if with_ramp != self._with_ramp:
                self._with_ramp = with_ramp
                self._est = None
                self.say(f"autosteer -> {'ramp' if with_ramp else 'no-ramp'} steering profile")
            p = self._p_ramp if with_ramp else self._p
            if self._est is None or not 0 < dt < CONTROL_GAP_S:
                self._est, self._ctl, self._roll, dt = Estimator(p), Controller(p), RollTracker(), 0.02
            est, ctl = self._est, self._ctl
            est.predict(dt, erpm, self._last["steer"])
            yaw_rate = yaw_tot / ng if ng else 0.0
            roll_rate = roll_tot / ng if ng else 0.0
            ax = ax_tot / na if na else None
            ay = ay_tot / na if na else None
            if ng or na:
                self._roll_dyn = self._roll.update(dt, est.v, yaw_rate - est.gyro_bias if ng else 0.0, roll_rate, ax, ay)
                est.roll(self._roll.roll_rate)
            if ng:
                est.gyro(yaw_rate)
            for z in seen:
                z["used"] = est.vision(z["offset"], z["heading"], z["edges"])
            tap = ctl.step(est, dt)
            seeing = time.monotonic() - self._looked_at < PICTURES_STALE_S
            if self.mode == "on" and seeing and self.problem is None and "seq" in msg:
                try:
                    self._sock.sendto(json.dumps({"steer": int(tap), "seq": msg["seq"]}).encode(), TAP_ADDR)
                except OSError:
                    pass
            self._last = {"t": t, "steer": int(msg.get("steer") or 0)}
            now = {"offset": float(est.x[0]), "heading": float(est.x[1]), "steer": float(est.x[2]),
                   "sure": bool(est.sure), "want": int(ctl.want(est)), "target": float(ctl.aim(est)),
                   "speed": float(est.v), "blind_s": float(est.blind_s),
                   "tap": int(tap), "steering": bool(msg.get("auto")),
                   "roll_dyn": float(self._roll_dyn), "with_ramp": bool(with_ramp),
                   "street_mode": bool(self.follow == "street")}
            self._view.update(now, at=time.monotonic())
        for z in seen:                      # into the recording, at the picture's own time
            self.log(z["t"], {"seen_edges": z["edges"], "seen_offset": z["offset"], "seen_heading": z["heading"],
                              "seen_used": float(z["used"]), **{k: float(v) for k, v in now.items()}})

    def status(self):
        """For the web page."""
        with self._lock:
            if self.mode == "on" and time.monotonic() - self._view.get("at", time.monotonic()) > 5.0:
                self.mode = "shadow"        # control_steering.py has stopped: ON has to be asked for again
                self.say("autosteer -> shadow (control_steering.py has stopped)")
            v, mode, follow, problem, with_ramp = dict(self._view), self.mode, self.follow, self.problem, self._with_ramp
            p = (self._p_ramp if with_ramp else self._p) if self._p else None
        out = {"mode": mode, "follow": follow, "available": problem is None}
        if problem:
            out["text"] = f"autosteer: {problem}"
        elif mode == "off":
            out["text"] = "autosteer off"
        else:
            side = lambda x, unit, n: f"{abs(x):.{n}f} {unit} {'right' if x > 0 else 'left'}"
            edge_lbl = "right edge" if follow == "street" else f"{v.get('seen_edges', 0)} edge{'s' * (v.get('seen_edges') != 1)}"
            seen = (f"camera: {side(v['seen_offset'] * 100, 'cm', 0)}, {side(v['seen_heading'] / DEG, 'deg', 1)}"
                    f" ({edge_lbl})" if v.get("seen_edges")
                    else f"camera: no result ({v.get('seen_why') or 'no pictures yet'})")
            tags = [mode]
            if follow == "street":
                tags.append(f"street {STREET_EDGE_M:.1f}m")
            if with_ramp:
                tags.append("ramp")
            lines = [f"autosteer ({', '.join(tags)}, {self._rate:.0f} pictures/s)", seen]
            if time.monotonic() - v.get("at", -1e9) > 1.0:
                lines.append("estimate: waiting for control_steering.py")
            elif not v["sure"]:
                where = "the right edge" if follow == "street" else "the sidewalk"
                lines.append(f"estimate: not sure where {where} is; steers straight")
            else:
                roll_txt = f", roll comp {v.get('roll_dyn', 0.0) / DEG:+.1f} deg" if abs(v.get("roll_dyn", 0.0)) >= 0.5 * DEG else ""
                ref = f"of {STREET_EDGE_M:.1f}m line" if follow == "street" else "of centre"
                lines.append(f"estimate: {side(v['offset'] * 100, 'cm', 0)} {ref}, pointing {side(v['heading'] / DEG, 'deg', 1)},"
                             f" steering {side(v['steer'] / DEG, 'deg', 1)}{roll_txt}")
            if mode == "on" and time.monotonic() - v.get("at", -1e9) <= 1.0:
                lines.append("STEERING" if v["steering"] else "not steering now: hold the arm switch and drive, without steering")
            elif time.monotonic() - v.get("at", -1e9) <= 1.0:
                lines.append("would tap: " + {-1: "◀ left", 0: "nothing", 1: "right ▶"}[v["want"]]
                             if p and abs(v["speed"]) >= p.min_speed else "would tap: nothing (not moving)")
            out["text"] = "\n".join(lines)
            out.update({k: v[k] for k in ("offset", "heading", "steer", "sure", "want", "steering") if k in v})
        return out

    # ---- this thread ----
    def run(self):
        try:
            load(self.folder)               # says what is missing, if anything
            ours, theirs = socket.socketpair()
            child = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--serve", self.folder, str(theirs.fileno())],
                                     pass_fds=[theirs.fileno()])
            theirs.close()
            conn = Connection(ours.detach())
            while not conn.poll(1.0):       # converting a new network takes minutes
                if self.stop.is_set() or child.poll() is not None:
                    raise RuntimeError("the sidewalk network's process ended")
                self.problem = "starting (a new network takes about five minutes to prepare)"
            kind, text = conn.recv()
            if kind != "ready":
                raise RuntimeError(text)
            _, _, self._p = load(self.folder)
            self._p_ramp, ramp_path = load_ramp_params(self.folder, self._p)
            if ramp_path:
                text += f", ramp model ({RAMP_MODEL})"
        except Exception as e:
            self.problem = str(e)
            self.say(f"autosteer not available: {e}")
            return
        self.problem = None
        self.say(f"autosteer ready ({self.mode}): {text}")
        times = deque(maxlen=20)
        try:
            while not self.stop.is_set():
                with self._new:
                    if self._picture is None:
                        self._new.wait(0.5)
                    pic, self._picture = self._picture, None
                if pic is None or self.mode == "off":
                    continue
                t, roll_rad, bgr = pic
                if not times:
                    self.hidden = ramp_hidden(self.folder, *bgr.shape[:2])
                with self._lock:
                    follow = self.follow
                right_edge_m = STREET_EDGE_M if follow == "street" else 0.0
                conn.send_bytes(struct.pack("<dfHHf", t, roll_rad, *bgr.shape[:2], right_edge_m) + bgr.tobytes())
                if not conn.poll(3.0):
                    raise RuntimeError("the sidewalk network stopped answering")
                z, bits = conn.recv()
                times.append(time.monotonic())
                self._looked_at = times[-1]
                with self._lock:
                    if self.mode == "off" or self.follow != follow:
                        continue
                    self.mask = np.unpackbits(np.frombuffer(bits, np.uint8))[:bgr.shape[0] * bgr.shape[1]].reshape(bgr.shape[:2]).astype(bool)
                    if len(times) > 1:
                        self._rate = (len(times) - 1) / (times[-1] - times[0])
                    self._view.update(seen_edges=z["edges"], seen_offset=z["offset"], seen_heading=z["heading"], seen_why=z["why"])
                    if z["edges"]:
                        self._seen.append({"t": t, **z})
                        del self._seen[:-5]     # control_steering.py not running: don't pile them up
        except Exception as e:
            self.problem = f"stopped: {e}"
            self.say(f"autosteer stopped: {e!r}")
        finally:
            conn.close()                    # the other process ends when this closes
            try:
                child.wait(3)
            except subprocess.TimeoutExpired:
                child.kill()


def serve(folder, fd):
    """The other process: pictures in, (measurement, mask) out, until the connection closes."""
    conn = Connection(fd)
    try:
        os.nice(5)                          # the cameras and the recording go first
        onnx, pose, _ = load(folder)
        net, geometry = Net(onnx, lambda text: print(text, flush=True)), Geometry(pose, folder)
        masked = geometry.hidden((net.h, net.w)) is not None     # also: a ramp_mask.json that can't be read stops it here
    except Exception as e:
        conn.send(("problem", str(e)))
        return
    conn.send(("ready", onnx + (f", the ramp masked off ({RAMP_MASK})" if masked else "")))
    while True:
        try:
            data = conn.recv_bytes()
        except EOFError:
            return
        t, roll_rad, h, w, right_edge_m = struct.unpack_from("<dfHHf", data)
        mask = geometry.visible(net.mask(np.frombuffer(data, np.uint8, offset=20).reshape(h, w, 3)))
        conn.send((geometry.measure(mask, roll_rad, right_edge_m or None), np.packbits(mask).tobytes()))


def main():
    """Run the network and the geometry over an exported run's colour pictures and compare with geometry.parquet."""
    import cv2
    folder, run = sys.argv[1], os.path.expanduser(sys.argv[2]).rstrip("/")
    onnx, pose, _ = load(folder)
    net, geometry = Net(onnx), Geometry(pose, folder)
    ref = pd.read_parquet(os.path.join(run, "geometry.parquet")).set_index("frame")
    rows, spent = [], []
    for frame in ref.index[::2]:
        img = cv2.imread(os.path.join(run, "color", f"{frame:06d}.jpg"))
        if img is None:
            continue
        t0 = time.perf_counter()
        z = geometry.measure(net.mask(img))
        spent.append(time.perf_counter() - t0)
        rows.append((int(ref.edges[frame]), z["edges"], z["offset"] - ref.offset_m[frame], z["heading"] - ref.heading_rad[frame]))
    r = np.array(rows, float)
    both = (r[:, 0] > 0) & (r[:, 1] > 0)
    print(f"{len(r)} pictures, {np.median(spent) * 1000:.0f} ms each ({np.percentile(spent, 95) * 1000:.0f} ms at worst twentieth)")
    print(f"a result from the big model's labels on {100 * (r[:, 0] > 0).mean():.0f}%, live on {100 * (r[:, 1] > 0).mean():.0f}%"
          f" (only the big: {int(((r[:, 0] > 0) & ~both).sum())}, only live: {int(((r[:, 1] > 0) & ~both).sum())})")
    d = np.abs(r[both])
    print(f"where both: offset differs by {np.median(d[:, 2]) * 100:.1f} cm typically, {np.percentile(d[:, 2], 90) * 100:.1f} cm at the worst tenth;"
          f" heading by {np.median(d[:, 3]) / DEG:.1f} deg, {np.percentile(d[:, 3], 90) / DEG:.1f} deg")


if __name__ == "__main__":
    if sys.argv[1] == "--serve":
        serve(sys.argv[2], int(sys.argv[3]))
    else:
        main()
