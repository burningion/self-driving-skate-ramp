#!/usr/bin/env python3
"""
RealSense D455 (front) + USB webcam (rear) -> H.264 (WebRTC via MediaMTX) + MJPEG fallback,
with IMU overlay, over Tailscale. The live view is front and rear side by side, labelled.

Also records runs. While control_steering.py is running and "start recording" has been pressed
on the web page, everything is written at full rate to one Rerun file in RUN_DIR: front colour and
left infrared (JPEG), front depth (16-bit PNG, lossless), the rear camera (JPEG), raw IMU, and the
control loop's state. The recording ends when "stop recording" is pressed, or a few seconds after
control_steering.py stops. The web page shows the file name. (REC_AUTOSTART = True records every
session of control_steering.py from its start, without the button.)

Run with the project venv (.venv/bin/python camera.py): it has rerun-sdk, and
falls through to the system pyrealsense2.
"""
import glob, json, math, os, queue, shutil, socket, threading, time, signal, subprocess
import cv2, numpy as np, pyrealsense2 as rs
import rerun as rr
import rerun.blueprint as rrb
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from sidewalk_live import Autosteer

# ---------- settings ----------
W, H, CAM_FPS = 640, 480, 30   # capture mode (must be supported by the camera)
OUT_SCALE  = 0.5               # output size (0.5 -> 640x240, front and rear side by side); keep dimensions even
OUT_FPS    = 10
LIVE_VIEW  = "ir"              # what the live stream shows for the front camera at startup: "ir" or "color".
                               # Switchable from the web page; both are always recorded (and so is depth).
REAR_CAM   = "auto"            # rear-facing webcam: "auto" = the first USB camera that isn't the RealSense,
                               # or a device path like "/dev/video0", or None for no rear camera.
REAR_W, REAR_H, REAR_FPS = 640, 480, 30
# Exposure. While idle, camera.py keeps adjusting the exposure of the rear camera and the front colour
# camera itself (the front infrared/depth pair uses the RealSense's own auto-exposure). When a recording
# starts, all of them are frozen where they are, and released again when it ends.
AE_TARGET    = 110             # average brightness to aim for (0-255) ...
AE_HIGHLIGHT = 0.05            # ... but go darker if more than this fraction of the picture would be blown out
AE_MAX_EXPOSURE = 300          # longest exposure, in units of 0.1 ms. Above ~330 the cameras can't hold 30 fps
LOCK_EXPOSURE = True           # False = keep adjusting during recordings
AE_RESET_S   = 3.0             # "reset exposure" on the web page: adjust for this long mid-recording, then lock again
EMITTER    = False             # IR dot projector. Off = clean infrared image, but weaker depth on
                               # plain surfaces in dim light. On = the infrared image is covered in dots.
USE_IMU    = True
IMU_HZ     = 200
H264_KBPS  = 400               # cellular-friendly; raise for more detail
RTSP_URL   = "rtsp://127.0.0.1:8554/cam"
JPEG_Q     = 60                # MJPEG fallback only
PORT       = 8080
STATE_ADDR = ("127.0.0.1", 47800)   # control_steering.py sends its state here (UDP JSON)
RUN_DIR    = os.path.expanduser("~/ramp-runs")
REC_AUTOSTART = False          # True = start recording as soon as control_steering.py starts; False = only from the web page's button
REC_IDLE_S = 5.0               # close the recording this long after control_steering.py goes quiet
REC_MIN_FREE_GB = 20           # don't start a recording with less disk than this (a run is roughly 35 GB per hour)
REC_JPEG_Q = 90
AUTOSTEER_DIR = os.path.expanduser("~/ramp-autosteer")   # the sidewalk network and what goes with it (see sidewalk_live.py)
AUTOSTEER  = "shadow"          # at startup: "shadow" = work out the steering, show and record it, send nothing; or "off".
                               # Switchable from the web page, which can also turn it "on": then the taps go to
                               # control_steering.py. It never starts "on".

# ---------- shared state ----------
stop = threading.Event()
cond = threading.Condition()
latest_jpg, frame_id = None, 0
mjpeg_clients = 0
mjpeg_lock = threading.Lock()
live_view = LIVE_VIEW          # changed by POST /view (the toggle on the web page)

imu_lock = threading.Lock()
imu = {"available": False, "accel": [0, 0, 0], "gyro": [0, 0, 0], "roll": 0.0, "pitch": 0.0}

exposure_locked = threading.Event()   # set while a recording is open (if LOCK_EXPOSURE)
relock_at = 0.0                       # after a reset from the web page: when to lock again (time.monotonic())

control_lock = threading.Lock()
control = {"msg": None, "at": 0.0}    # newest state packet from control_steering.py

front_shot = {"want": False, "png": None, "id": 0}   # GET /front.png: one full-size front colour picture, nothing drawn on it
front_shot_cond = threading.Condition()

stats_lock = threading.Lock()
stats = {"video": 0, "rear": 0, "imu": 0, "h264": 0, "mjpeg": 0, "rec": 0, "rec_drop": 0}

def bump(key, n=1):
    with stats_lock:
        stats[key] += n

# ---------- H.264 output (ffmpeg -> MediaMTX) ----------
class H264Out:
    def __init__(self, w, h, fps):
        self.w, self.h, self.fps = w, h, fps
        self.frame, self.proc = None, None
        self.cv = threading.Condition()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def push(self, img):              # never blocks the camera loop; drops old frames
        with self.cv:
            self.frame = img
            self.cv.notify()

    def _start(self):
        cmd = ["/home/stankley/ffmpeg-static/ffmpeg-7.0.2-arm64-static/ffmpeg", "-loglevel", "error",
               "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{self.w}x{self.h}",
               "-r", str(self.fps), "-i", "-",
               "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
               "-profile:v", "baseline", "-pix_fmt", "yuv420p",
               "-g", str(self.fps * 2),
               "-b:v", f"{H264_KBPS}k", "-maxrate", f"{int(H264_KBPS * 1.5)}k",
               "-bufsize", f"{int(H264_KBPS * 1.5)}k",
               "-f", "rtsp", "-rtsp_transport", "tcp", RTSP_URL]
        print("starting ffmpeg ->", RTSP_URL, flush=True)
        return subprocess.Popen(cmd, stdin=subprocess.PIPE)

    def _run(self):
        while not stop.is_set():
            if self.proc is None or self.proc.poll() is not None:
                if self.proc is not None:
                    print("ffmpeg exited with", self.proc.returncode, "- is mediamtx running? retrying", flush=True)
                    stop.wait(2)
                    if stop.is_set():
                        break
                self.proc = self._start()
            with self.cv:
                self.cv.wait_for(lambda: self.frame is not None or stop.is_set(), timeout=1)
                img, self.frame = self.frame, None
            if img is None:
                continue
            try:
                self.proc.stdin.write(img.tobytes())
                self.proc.stdin.flush()
                bump("h264")
            except (BrokenPipeError, OSError):
                self.proc.kill()
        if self.proc and self.proc.poll() is None:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            self.proc.terminate()

# ---------- run recorder (Rerun) ----------
VESC_FIELDS = ("erpm", "current_motor", "current_in", "v_in", "duty", "tach", "temp_fet")
IMU_AXES = ("x", "y", "z")

class Recorder(threading.Thread):
    """
    One thread owns the Rerun file. Everything else hands it (kind, time, data)
    through a queue and never waits: if the disk can't keep up, camera frames
    are dropped and counted rather than stalling capture.

    Every item is stamped with wall-clock time (seconds since the epoch) on the
    "time" timeline. The camera and IMU stamps come from the RealSense itself,
    which keeps them aligned to this machine's clock.
    """

    MAX_QUEUED_FRAMES = 60           # front and rear together

    def __init__(self):
        super().__init__(name="recorder")
        self.q = queue.Queue()
        self.rec = None
        self.file = None                 # file name of the open recording, for the web page
        self.last_file = None            # the recording closed most recently
        self.paused = not REC_AUTOSTART  # not recording until the web page says so; back to this when control_steering.py goes quiet
        self._last_msg = {}
        self.calibration = None          # set by capture() once the camera is open
        self._frames_queued = 0
        self._frames_lock = threading.Lock()
        self._last_control = -1e9
        self._motors = ()
        self._last_state = None

    # ---- called from other threads ----
    def frame(self, t, color, depth, ir):
        if self._reserve():
            self.q.put(("frame", t, tuple(None if a is None else a.copy() for a in (color, depth, ir))))

    def rear(self, t, img):
        if self._last_msg.get("with_ramp"):      # control_steering.py --with-ramp: the ramp covers this camera
            return
        if self._reserve():
            self.q.put(("rear", t, img))

    def note(self, text):
        """A line for the recording's log (and ours), e.g. the exposure a camera was locked at."""
        print(text, flush=True)
        if self.rec is not None:
            self.q.put(("note", time.time(), text))

    def _reserve(self):
        """True if a camera frame may be queued; counts a drop if the recorder is behind."""
        if self.rec is None:
            return False
        with self._frames_lock:
            if self._frames_queued >= self.MAX_QUEUED_FRAMES:
                bump("rec_drop")
                return False
            self._frames_queued += 1
        return True

    def imu(self, kind, t, xyz):
        if self.rec is not None:
            self.q.put((kind, t, xyz))

    def control(self, msg):
        self.q.put(("control", msg.get("t", time.time()), msg))

    def auto(self, t, values):
        """What the self-steering saw and would do (sidewalk_live.py), as autosteer/<name>."""
        if self.rec is not None:
            self.q.put(("auto", t, values))

    # ---- recorder thread ----
    def run(self):
        while not stop.is_set():
            try:
                kind, t, data = self.q.get(timeout=0.5)
            except queue.Empty:
                kind = None
            now = time.monotonic()
            if kind == "control":
                self._last_control, self._last_msg = now, data
            active = now - self._last_control < REC_IDLE_S
            if not active:
                self.paused = not REC_AUTOSTART      # the next run of control_steering.py starts as the setting says
            want = active and not self.paused
            if want and self.rec is None:
                self._open(self._last_msg)
            elif not want and self.rec is not None:
                self._close()
            if self.rec is not None and LOCK_EXPOSURE and now >= relock_at:
                exposure_locked.set()        # also re-locks after a reset from the web page
            if kind in ("frame", "rear"):
                with self._frames_lock:
                    self._frames_queued -= 1
            if self.rec is None or kind is None:
                continue
            try:
                self.rec.set_time("time", timestamp=t)
                if kind == "frame":
                    self._log_frame(*data)
                elif kind == "rear":
                    self._log_jpeg("camera/rear", data)
                elif kind == "note":
                    self.rec.log("camera/exposure", rr.TextLog(data))
                elif kind == "control":
                    self._log_control(data)
                elif kind == "auto":
                    for name, value in data.items():
                        self.rec.log(f"autosteer/{name}", rr.Scalars(float(value)))
                else:
                    self.rec.log(f"imu/{kind}", rr.Scalars(data))
            except Exception as e:
                print("recorder error:", repr(e), flush=True)
        self._close()

    def _open(self, msg):
        free_gb = shutil.disk_usage(os.path.dirname(RUN_DIR)).free / 1e9
        if free_gb < REC_MIN_FREE_GB:
            if self._last_state != "full":
                self._last_state = "full"
                print(f"NOT recording: only {free_gb:.0f} GB free", flush=True)
            return
        os.makedirs(RUN_DIR, exist_ok=True)
        run = time.strftime("%Y-%m-%d_%H-%M-%S")
        rec = rr.RecordingStream("skate_ramp", recording_id=run)
        rec.save(os.path.join(RUN_DIR, run + ".rrd"))
        self._motors = tuple(msg.get("vesc") or ("back", "front"))
        with_ramp = bool(msg.get("with_ramp"))   # no rear pictures in this run
        self._last_state = None

        # things that don't change during a run
        cal = self.calibration
        if cal:
            rec.log("camera/calibration", rr.TextDocument(json.dumps(cal, indent=1), media_type="text/plain"), static=True)
            # the left infrared imager is the depth camera's viewpoint: same intrinsics
            for name, k in (("color", cal["color"]), ("depth", cal["depth"]), ("ir", cal["depth"])):
                rec.log(f"camera/{name}", rr.Pinhole(focal_length=[k["fx"], k["fy"]], principal_point=[k["ppx"], k["ppy"]],
                                                     resolution=[k["width"], k["height"]]), static=True)
        for path in ("imu/accel", "imu/gyro"):
            rec.log(path, rr.SeriesLines(names=IMU_AXES), static=True)
        for path in ["control/erpm_cmd"] + [f"vesc/{f}" for f in VESC_FIELDS]:
            rec.log(path, rr.SeriesLines(names=self._motors), static=True)
        rec.send_blueprint(rrb.Blueprint(
            rrb.Horizontal(
                rrb.Vertical(
                    rrb.Horizontal(rrb.Spatial2DView(origin="camera/color", name="front color"),
                                   rrb.Spatial2DView(origin="camera/ir", name="front infrared")),
                    rrb.Horizontal(rrb.Spatial2DView(origin="camera/depth", name="front depth"),
                                   *([] if with_ramp else [rrb.Spatial2DView(origin="camera/rear", name="rear")])),
                    rrb.TextLogView(name="state", contents=["control/state", "camera/exposure"]),
                ),
                rrb.Vertical(
                    rrb.TimeSeriesView(name="controller", contents=["control/r1", "control/stick", "control/steer", "control/steer_raw", "control/jack"]),
                    rrb.TimeSeriesView(name="speed (ERPM)", contents=["control/erpm_cmd", "vesc/erpm"]),
                    rrb.TimeSeriesView(name="autosteer: offset (m, + right)", contents=["autosteer/offset", "autosteer/seen_offset"]),
                    rrb.TimeSeriesView(name="autosteer: taps it wants (+ right)", contents=["autosteer/want", "control/steer"]),
                    rrb.TimeSeriesView(name="motor current (A)", contents=["vesc/current_motor"]),
                    rrb.TimeSeriesView(name="gyro (rad/s)", contents=["imu/gyro"]),
                    rrb.TimeSeriesView(name="accel (m/s2)", contents=["imu/accel"]),
                ),
            ),
            collapse_panels=True))
        self.rec, self.file = rec, run + ".rrd"
        print("recording ->", os.path.join(RUN_DIR, self.file), "(with ramp: no rear camera)" if with_ramp else "", flush=True)

    def _close(self):
        if self.rec is None:
            return
        exposure_locked.clear()
        rec, self.rec = self.rec, None
        rec.flush()
        rec.disconnect()
        print("recording closed:", self.file, flush=True)
        self.file, self.last_file = None, self.file

    def _log_jpeg(self, path, img):
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, REC_JPEG_Q])
        if ok:
            self.rec.log(path, rr.EncodedImage(contents=jpg.tobytes(), media_type="image/jpeg"))

    def _log_frame(self, color, depth, ir):
        for name, img in (("color", color), ("ir", ir)):
            if img is not None:
                self._log_jpeg(f"camera/{name}", img)
        if depth is not None:
            # RLE strategy: lossless, ~5 ms a frame (default PNG settings take ~35 ms)
            ok, png = cv2.imencode(".png", depth, [cv2.IMWRITE_PNG_STRATEGY, cv2.IMWRITE_PNG_STRATEGY_RLE])
            if ok:
                meter = 1.0 / self.calibration["depth_scale"] if self.calibration else 1000.0
                self.rec.log("camera/depth", rr.EncodedDepthImage(blob=png.tobytes(), media_type="image/png", meter=meter))
        bump("rec")

    def _log_control(self, m):
        log = self.rec.log
        log("control/r1", rr.Scalars(float(m.get("r1", False))))
        for key in ("stick", "steer", "steer_raw", "jack", "speed", "auto", "with_ramp"):
            log(f"control/{key}", rr.Scalars(float(m.get(key, 0))))
        radio = m.get("radio")          # link quality (%) and signal (dBm), as the receiver reports them
        if radio:
            log("control/radio_lq", rr.Scalars(float(radio["lq"])))
            log("control/radio_rssi", rr.Scalars(float(radio["rssi"])))
        cmd = m.get("erpm_cmd") or {}
        log("control/erpm_cmd", rr.Scalars([float(cmd.get(mo, 0)) for mo in self._motors]))
        vesc = m.get("vesc") or {}
        if all(vesc.get(mo) for mo in self._motors):
            for f in VESC_FIELDS:
                log(f"vesc/{f}", rr.Scalars([float(vesc[mo][f]) for mo in self._motors]))
        teensy = m.get("teensy")
        if teensy:
            log("teensy/steer", rr.Scalars(float(teensy["steer"])))
            log("teensy/jack", rr.Scalars(float(teensy["jack"])))
        state = (m.get("state"), tuple(m.get("faults") or ()), tuple(m.get("held") or ()))
        if state != self._last_state:
            self._last_state = state
            text = state[0] + (": " + "; ".join(state[1]) if state[1] else "") + (f"  [{' '.join(state[2])}]" if state[2] else "")
            log("control/state", rr.TextLog(text, level="WARN" if state[0] == "FAULT" else "INFO"))

recorder = Recorder()
autosteer = Autosteer(AUTOSTEER_DIR, AUTOSTEER, say=lambda text: print(text, flush=True), log=recorder.auto, stop=stop)

def exposure_state():
    """For the web page: "auto" (adjusting freely), "locked", or "adjusting" (a reset during a recording)."""
    if exposure_locked.is_set():
        return "locked"
    return "adjusting" if recorder.rec is not None and LOCK_EXPOSURE else "auto"

def reset_exposure():
    """Mid-recording: let exposure adjust to the light as it is now for AE_RESET_S, then lock it again."""
    global relock_at
    if recorder.rec is not None and LOCK_EXPOSURE:
        relock_at = time.monotonic() + AE_RESET_S
        exposure_locked.clear()

def frame_time(fr):
    """Seconds since the epoch. The RealSense aligns its stamps to this machine's clock ("global time")."""
    if fr.get_frame_timestamp_domain() == rs.timestamp_domain.global_time:
        return fr.get_timestamp() / 1000.0
    return time.time()

# ---------- control loop state (from control_steering.py) ----------
def listen_control():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(STATE_ADDR)
    sock.settimeout(0.5)
    while not stop.is_set():
        try:
            data = sock.recv(65535)
            msg = json.loads(data)
        except (socket.timeout, ValueError):
            continue
        with control_lock:
            control["msg"], control["at"] = msg, time.monotonic()
        recorder.control(msg)
        try:
            autosteer.control(msg)
        except Exception as e:
            print("autosteer error:", repr(e), flush=True)

def control_snapshot():
    with control_lock:
        msg, age = control["msg"], time.monotonic() - control["at"]
    if msg is None or age > 1.0:
        msg = {"state": "OFFLINE", "faults": ["control_steering.py is not running"]}
    return dict(msg, recording=recorder.file, last_recording=recorder.last_file, rec_paused=recorder.paused,
                view=live_view, exposure=exposure_state(), autosteer=autosteer.status())

# ---------- IMU (opened directly on the motion sensor) ----------
def on_motion(fr):
    try:
        m = fr.as_motion_frame()
        d = m.get_motion_data()
        v = [d.x, d.y, d.z]
        recorder.imu("accel" if m.get_profile().stream_type() == rs.stream.accel else "gyro", frame_time(m), v)
        with imu_lock:
            if m.get_profile().stream_type() == rs.stream.accel:
                a = imu["accel"] = [0.9 * o + 0.1 * n for o, n in zip(imu["accel"], v)]
                ax, ay, az = a  # RealSense frame: x right, y down, z forward
                imu["roll"]  = math.degrees(math.atan2(-ax, -ay))
                imu["pitch"] = math.degrees(math.atan2(az, math.hypot(ax, ay)))
                autosteer.accel(d.x, d.y)
            else:
                imu["gyro"] = [math.degrees(x) for x in v]
                autosteer.gyro(d.y, d.z)
        bump("imu")
    except Exception as e:
        print("imu callback error:", e)

def start_imu(dev):
    for s in dev.query_sensors():
        profs = s.get_stream_profiles()
        accel = [p for p in profs if p.stream_type() == rs.stream.accel and p.format() == rs.format.motion_xyz32f]
        gyro  = [p for p in profs if p.stream_type() == rs.stream.gyro  and p.format() == rs.format.motion_xyz32f]
        if accel and gyro:
            a = min(accel, key=lambda p: abs(p.fps() - IMU_HZ))
            g = min(gyro,  key=lambda p: abs(p.fps() - IMU_HZ))
            s.open([a, g])
            s.start(on_motion)
            print(f"IMU started: accel {a.fps()} Hz, gyro {g.fps()} Hz")
            with imu_lock:
                imu["available"] = True
            return s
    print("no motion sensor found")
    return None

def stop_imu(s):
    try:
        s.stop(); s.close()
    except Exception as e:
        print("imu stop error:", e)

# ---------- exposure ----------
class AutoExposure:
    """
    Sets one camera's exposure time and gain from its own pictures: aims for an average
    brightness of AE_TARGET, but darker when that would blow out more than AE_HIGHLIGHT
    of the picture. Does nothing while exposure_locked is set, so the camera stays at
    whatever it had settled on when the recording started.
    """
    EVERY = 6                        # frames between adjustments (a change takes ~4 frames to show)

    def __init__(self, name, apply, exposure, gain, exposure_range, gain_range):
        self.name, self.apply = name, apply           # apply(exposure, gain) sets them on the camera
        self.e_min, self.e_max = exposure_range[0], min(exposure_range[1], AE_MAX_EXPOSURE)
        self.g_min, self.g_max = gain_range
        self.g_step = max(1, (self.g_max - self.g_min) // 16)
        self.exposure = int(min(max(exposure, self.e_min), self.e_max))
        self.gain = int(min(max(gain, self.g_min), self.g_max))
        self._n, self._locked = 0, False
        self.apply(self.exposure, self.gain)

    def update(self, img):
        """Call with every frame (BGR)."""
        locked = exposure_locked.is_set()
        if locked != self._locked:
            self._locked = locked
            if locked:
                recorder.note(f"{self.name} exposure locked: {self.exposure / 10:g} ms, gain {self.gain}")
            else:
                print(f"{self.name} exposure unlocked", flush=True)
        self._n += 1
        if locked or self._n % self.EVERY:
            return
        small = img[::8, ::8]
        mean = max(float(small.mean()), 1.0)
        # the brightness that only AE_HIGHLIGHT of the picture is above, in each pixel's brightest channel
        bright = float(np.percentile(small.max(axis=2), 100 * (1 - AE_HIGHLIGHT)))
        ratio = min(AE_TARGET / mean, 0.7 if bright >= 250 else 235 / max(bright, 1.0))
        if 0.92 < ratio < 1.09:
            return
        ratio = min(max(ratio, 0.5), 2.0)
        exposure, gain = self.exposure, self.gain
        if ratio > 1:                # brighter: lengthen the exposure first, then add gain
            # Exposure only moves in whole steps, and in sunlight it is down at 2 or 3, where one step
            # is +50%: too bright, so it would step back down, and up again, for ever. When the next
            # step up would overshoot like that, creep up on the gain instead.
            if exposure < self.e_max and (exposure + 1) / exposure <= ratio * 1.1:
                exposure = min(self.e_max, max(exposure + 1, int(exposure * ratio)))
            elif gain < self.g_max:
                gain = min(self.g_max, gain + self.g_step)
            elif exposure < self.e_max and ratio >= 1.25:      # out of gain: take the coarse step
                exposure, gain = exposure + 1, self.g_min
        else:                        # darker: drop the gain first, then shorten the exposure
            if gain > self.g_min:
                gain = max(self.g_min, gain - self.g_step)
            else:
                exposure = max(self.e_min, min(exposure - 1, round(exposure * ratio)))
        if (exposure, gain) != (self.exposure, self.gain):
            self.exposure, self.gain = exposure, gain
            self.apply(exposure, gain)

# ---------- rear camera (USB webcam, via V4L2) ----------
rear_lock = threading.Lock()
rear = {"img": None, "at": 0.0}       # newest rear frame, for the live view

def find_rear_cam():
    if REAR_CAM != "auto":
        return REAR_CAM
    for path in sorted(glob.glob("/dev/v4l/by-id/*-video-index0")):
        name = os.path.basename(path).lower()
        if "realsense" not in name and "intel" not in name:
            return path
    return None

def capture_rear():
    """Reads the rear webcam at full rate. Keeps retrying if it is missing or gets unplugged."""
    cap, ae, missing_said = None, None, False
    while not stop.is_set():
        if cap is None:
            dev = find_rear_cam()
            if dev:
                cap = cv2.VideoCapture(os.path.realpath(dev), cv2.CAP_V4L2)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, REAR_W)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, REAR_H)
                cap.set(cv2.CAP_PROP_FPS, REAR_FPS)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                if cap.isOpened():
                    print(f"rear camera: {os.path.basename(dev)} ({os.path.realpath(dev)}) "
                          f"{int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} "
                          f"@ {cap.get(cv2.CAP_PROP_FPS):.0f} fps", flush=True)
                    missing_said = False
                    def apply(exposure, gain, cap=cap):
                        cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
                        cap.set(cv2.CAP_PROP_GAIN, gain)
                    start = cap.get(cv2.CAP_PROP_EXPOSURE), cap.get(cv2.CAP_PROP_GAIN)   # where the camera's own auto-exposure was
                    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)                                # 1 = manual: we set it from here on
                    ae = AutoExposure("rear camera", apply, *start, (3, 2047), (0, 255))
                else:
                    cap.release()
                    cap = None
            if cap is None:
                if not missing_said:
                    missing_said = True
                    print("rear camera not found" if not dev else f"rear camera {dev} would not open", "- will keep trying", flush=True)
                stop.wait(2)
                continue
        ok, img = cap.read()
        if not ok:
            print("rear camera lost - will keep trying", flush=True)
            cap.release()
            cap = None
            stop.wait(1)
            continue
        bump("rear")
        ae.update(img)
        recorder.rear(time.time(), img)
        with rear_lock:
            rear["img"], rear["at"] = img, time.monotonic()
    if cap is not None:
        cap.release()
    print("rear camera stopped")

def rear_frame():
    """The newest rear frame, or None if there hasn't been one in the last second."""
    with rear_lock:
        return rear["img"] if time.monotonic() - rear["at"] < 1.0 else None

def label(img, text, x, align_right=False):
    """Draws a caption at the top of the live view; x is its left edge (or right edge with align_right)."""
    font, scale = cv2.FONT_HERSHEY_SIMPLEX, 0.45
    (tw, th), _ = cv2.getTextSize(text, font, scale, 1)
    if align_right:
        x -= tw
    cv2.rectangle(img, (x - 4, 2), (x + tw + 4, th + 10), (0, 0, 0), -1)
    cv2.putText(img, text, (x, th + 6), font, scale, (255, 255, 255), 1, cv2.LINE_AA)

# ---------- front camera (RealSense) ----------
FRONT_STALL_S = 10             # no pictures from the RealSense for this long: reset it and exit (systemd restarts us)

def set_option(sensor, option, value):
    """Sets a RealSense option. These occasionally fail with a USB error while streaming, so retry; never raises."""
    for _ in range(3):
        try:
            sensor.set_option(option, value)
            return True
        except RuntimeError as e:
            err = e
            time.sleep(0.05)
    print(f"could not set {option} = {value}: {err}", flush=True)
    return False

def lock_infrared(sensor, frame):
    """
    Freeze the infrared/depth pair where its auto-exposure is now. Just switching auto-exposure off does
    not do that: the camera jumps to its manual exposure setting (8.5 ms by default), which in sunlight
    is a pure white picture and no depth at all. So copy what auto-exposure had settled on, read from the
    frame, into the manual settings (setting those also switches auto-exposure off).
    """
    md = rs.frame_metadata_value
    if not (frame.supports_frame_metadata(md.actual_exposure) and frame.supports_frame_metadata(md.gain_level)):
        if not getattr(lock_infrared, "warned", False):
            lock_infrared.warned = True
            print("front infrared/depth: the camera does not report its exposure, so it can't be locked - "
                  "leaving it on auto", flush=True)
        return False
    exposure, gain = frame.get_frame_metadata(md.actual_exposure), frame.get_frame_metadata(md.gain_level)   # microseconds
    e_range, g_range = sensor.get_option_range(rs.option.exposure), sensor.get_option_range(rs.option.gain)
    if not (set_option(sensor, rs.option.exposure, min(max(exposure, e_range.min), e_range.max))
            and set_option(sensor, rs.option.gain, min(max(gain, g_range.min), g_range.max))
            and set_option(sensor, rs.option.enable_auto_exposure, 0)):
        return False
    recorder.note(f"front infrared/depth exposure locked: {exposure / 1000:g} ms, gain {gain}")
    return True

class InfraredLockCheck:
    """
    Makes sure the infrared picture looks the same after its exposure is locked as before.
    In bright sun auto-exposure settles on a very short exposure (0.02 - 0.04 ms), and the same
    number written back as a manual exposure has given a pure white picture and no depth for the
    whole recording. So: compare the picture's brightness a few frames after the lock with what
    it was; while it is much brighter, shorten the manual exposure; and if even the shortest
    exposure is too bright, give the camera back its auto-exposure for this recording.
    """
    WAIT = 6                         # frames for a change of exposure to show

    def __init__(self, sensor):
        self.sensor = sensor
        self.wanted = None           # brightness before the lock; None = nothing to check
        self.gave_up = False         # this recording stays on auto-exposure

    def locked(self, before):
        """Call when lock_infrared has succeeded, with the picture it locked on."""
        try:                         # reading options can fail with a USB error, like setting them
            self.exposure = self.sensor.get_option(rs.option.exposure)
            self.e_min = self.sensor.get_option_range(rs.option.exposure).min
        except RuntimeError:
            return                   # can't check this time
        self.wanted, self.left, self.changed = float(before.mean()), self.WAIT, False

    def released(self):
        self.wanted, self.gave_up = None, False

    def frame(self, ir):
        """Call with every infrared picture while locked. Returns False if the lock was given up."""
        if self.wanted is None:
            return True
        self.left -= 1
        if self.left > 0:
            return True
        now = float(ir.mean())
        if now <= self.wanted * 1.4 + 10:
            if self.changed:
                recorder.note(f"front infrared/depth exposure lock corrected to {self.exposure / 1000:g} ms "
                              f"(brightness {now:.0f}, was {self.wanted:.0f} before the lock)")
            self.wanted = None
            return True
        if self.exposure > self.e_min:
            self.exposure = max(self.e_min, self.exposure // (4 if now > 240 else 2))
            if set_option(self.sensor, rs.option.exposure, self.exposure):
                self.left, self.changed = self.WAIT, True
                return True
        set_option(self.sensor, rs.option.enable_auto_exposure, 1)
        recorder.note(f"front infrared/depth exposure lock failed (brightness {now:.0f}, was {self.wanted:.0f} before the lock): left on auto")
        print("front infrared/depth: the locked exposure came out too bright - left on auto for this recording", flush=True)
        self.wanted, self.gave_up = None, True
        return False

def read_calibration(profile):
    def intrinsics(stream):
        k = profile.get_stream(stream).as_video_stream_profile().get_intrinsics()
        return {"width": k.width, "height": k.height, "fx": k.fx, "fy": k.fy, "ppx": k.ppx, "ppy": k.ppy,
                "model": str(k.model), "coeffs": list(k.coeffs)}
    ext = profile.get_stream(rs.stream.depth).get_extrinsics_to(profile.get_stream(rs.stream.color))
    dev = profile.get_device()
    return {"camera": dev.get_info(rs.camera_info.name), "serial": dev.get_info(rs.camera_info.serial_number),
            "color": intrinsics(rs.stream.color), "depth": intrinsics(rs.stream.depth),
            "depth_to_color": {"rotation": list(ext.rotation), "translation": list(ext.translation)},
            "depth_scale": dev.first_depth_sensor().get_depth_scale()}

def capture():
    global latest_jpg, frame_id
    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.color, W, H, rs.format.bgr8, CAM_FPS)
    cfg.enable_stream(rs.stream.depth, W, H, rs.format.z16, CAM_FPS)
    cfg.enable_stream(rs.stream.infrared, 1, W, H, rs.format.y8, CAM_FPS)   # 1 = left imager
    profile = pipe.start(cfg)
    dev = profile.get_device()
    stereo, rgb = dev.first_depth_sensor(), dev.first_color_sensor()
    set_option(stereo, rs.option.emitter_enabled, 1 if EMITTER else 0)
    set_option(stereo, rs.option.enable_auto_exposure, 1)
    def apply(exposure, gain):
        set_option(rgb, rs.option.exposure, exposure)
        set_option(rgb, rs.option.gain, gain)
    start = rgb.get_option(rs.option.exposure), rgb.get_option(rs.option.gain)
    set_option(rgb, rs.option.enable_auto_exposure, 0)   # we set the colour exposure from here on
    # Gain no lower than 64 (the camera's default): below that the colour sensor clips short of white
    # (at gain 0 a fully blown-out picture reads as flat grey, 118), which looks correctly exposed to AutoExposure.
    ae = AutoExposure("front colour", apply, *start, (1, 10000), (64, 128))
    ir_locked, ir_check = False, InfraredLockCheck(stereo)
    print("front camera:", dev.get_info(rs.camera_info.name), dev.get_info(rs.camera_info.serial_number))
    recorder.calibration = read_calibration(profile)
    motion = start_imu(dev) if USE_IMU else None
    encoder = None
    period, last_out, last_frame = 1.0 / OUT_FPS, 0.0, time.monotonic()
    try:
        while not stop.is_set():
            ok, f = pipe.try_wait_for_frames(1000)   # keep draining at camera rate
            if not ok:
                if time.monotonic() - last_frame > FRONT_STALL_S:
                    print("front camera has stopped sending pictures - resetting it", flush=True)
                    dev.hardware_reset()
                    raise RuntimeError("front camera stalled")
                continue
            last_frame = time.monotonic()
            bump("video")
            color_f, depth_f, ir_f = f.get_color_frame(), f.get_depth_frame(), f.get_infrared_frame(1)
            if not color_f:
                continue
            img = np.asanyarray(color_f.get_data())
            ir = np.asanyarray(ir_f.get_data()) if ir_f else None
            ae.update(img)
            if not exposure_locked.is_set() and ir_check.gave_up:
                ir_check.released()
            if exposure_locked.is_set() != ir_locked and ir_f and not ir_check.gave_up:   # if this fails it is tried again on the next frame
                if not ir_locked:
                    ir_locked = lock_infrared(stereo, ir_f)
                    if ir_locked:
                        ir_check.locked(ir)
                elif set_option(stereo, rs.option.enable_auto_exposure, 1):
                    ir_locked = False
                    ir_check.released()
                    print("front infrared/depth exposure unlocked", flush=True)
            elif ir_locked and ir is not None and not ir_check.frame(ir):
                ir_locked = False
            recorder.frame(frame_time(color_f), img, np.asanyarray(depth_f.get_data()) if depth_f else None, ir)
            autosteer.picture(frame_time(color_f), img)
            if front_shot["want"]:
                ok, png = cv2.imencode(".png", img)
                with front_shot_cond:
                    front_shot.update(want=False, png=png.tobytes() if ok else None, id=front_shot["id"] + 1)
                    front_shot_cond.notify_all()
            now = time.monotonic()
            if now - last_out < period:
                continue
            last_out = now
            if live_view == "ir" and ir is not None:
                img = cv2.cvtColor(ir, cv2.COLOR_GRAY2BGR)
            else:
                seen = autosteer.mask       # what the self-steering takes for sidewalk, in green
                ramp = autosteer.hidden     # what it is told is the ramp itself (ramp_mask.json), in red
                if seen is not None and seen.shape == img.shape[:2]:
                    img = img.copy()
                    img[seen] = img[seen] * 0.6 + np.array([0, 100, 0])
                    if ramp is not None and ramp.shape == img.shape[:2]:
                        img[ramp] = img[ramp] * 0.6 + np.array([0, 0, 100])
            if REAR_CAM is not None:
                back = rear_frame()
                have_rear = back is not None
                if not have_rear:
                    back = np.zeros_like(img)
                elif back.shape[:2] != img.shape[:2]:
                    back = cv2.resize(back, (img.shape[1], img.shape[0]))
                img = np.hstack((img, back))
            img = cv2.resize(img, None, fx=OUT_SCALE, fy=OUT_SCALE, interpolation=cv2.INTER_AREA)
            img = np.ascontiguousarray(img[: img.shape[0] // 2 * 2, : img.shape[1] // 2 * 2])  # even dims for x264
            if REAR_CAM is not None:      # captions either side of the seam, clear of the page's overlays
                mid = img.shape[1] // 2
                label(img, "FRONT", mid - 8, align_right=True)
                with control_lock:
                    with_ramp = bool((control["msg"] or {}).get("with_ramp")) and time.monotonic() - control["at"] < 1.0
                label(img, "REAR (not recorded: ramp on)" if with_ramp else "REAR" if have_rear else "REAR (no camera)", mid + 8)
            else:
                label(img, "FRONT", img.shape[1] // 2 - 30)

            if encoder is None:
                encoder = H264Out(img.shape[1], img.shape[0], OUT_FPS)
            encoder.push(img)

            with mjpeg_lock:
                want_jpeg = mjpeg_clients > 0
            if want_jpeg:
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
                if ok:
                    with cond:
                        latest_jpg, frame_id = jpg.tobytes(), frame_id + 1
                        cond.notify_all()
    finally:
        if motion:
            stop_imu(motion)
        try:
            pipe.stop()
        except RuntimeError as e:
            print("front camera stop error:", e)
        print("front camera stopped")

def report():
    last = time.monotonic()
    while not stop.wait(2.0):
        now = time.monotonic()
        with stats_lock:
            snap = dict(stats)
            for k in stats:
                stats[k] = 0
        dt, last = now - last, now
        print("  ".join(f"{k} {v / dt:5.1f}/s" for k, v in snap.items()), flush=True)

# ---------- web page ----------
PAGE = b"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>skate cam</title>
<style>
html,body{margin:0;height:100%;background:#111;color:#eee;font:14px ui-monospace,Menlo,monospace;overflow:hidden}
#v{position:fixed;inset:0;width:100vw;height:100vh;border:0;object-fit:contain;display:block}
#hud{position:fixed;top:10px;left:10px;background:rgba(0,0,0,.6);padding:8px 12px;border-radius:8px;white-space:pre;line-height:1.4;pointer-events:none;z-index:2}
#hz{position:fixed;bottom:12px;right:12px;border-radius:50%;background:rgba(0,0,0,.4);pointer-events:none;z-index:2}
#mode{position:fixed;top:10px;right:10px;z-index:2;color:#aaa;font-size:12px}
#mode a{color:#8cf}
#state{position:fixed;bottom:12px;left:10px;background:rgba(0,0,0,.6);padding:8px 12px;border-radius:8px;white-space:pre;line-height:1.4;pointer-events:none;z-index:2;font-weight:bold}
#state small{font-weight:normal;color:#ccc}
#view{position:fixed;top:34px;right:10px;z-index:2;display:flex;border-radius:8px;overflow:hidden}
#view button{font:inherit;padding:8px 14px;border:0;background:rgba(0,0,0,.6);color:#aaa;cursor:pointer}
#view button.on{background:#8cf;color:#111;font-weight:bold}
#exp,#rec{position:fixed;top:78px;right:10px;z-index:2;font:inherit;padding:8px 14px;border:0;border-radius:8px;background:#8cf;color:#111;font-weight:bold;cursor:pointer}
#rec{top:134px}
#auto,#follow{position:fixed;top:190px;right:10px;z-index:2;display:flex;border-radius:8px;overflow:hidden}
#follow{top:234px}
#auto button,#follow button{font:inherit;padding:8px 14px;border:0;background:rgba(0,0,0,.6);color:#aaa;cursor:pointer}
#auto button.on,#follow button.on{background:#8cf;color:#111;font-weight:bold}
#auto button.on[data-m=on]{background:#f55;color:#fff}
#follow button.on[data-f=street]{background:#fc3;color:#111}
#auto button:disabled,#follow button:disabled{cursor:default}
#rec.stop{background:#f55}
#exp:disabled,#rec:disabled{background:rgba(0,0,0,.6);color:#aaa;font-weight:normal;cursor:default}
#exp small,#rec small{display:block;font-weight:normal;font-size:11px}
</style></head><body>
<div id="mode"></div><div id="view"><button data-v="ir">front IR</button><button data-v="color">front color</button></div><button id="exp" disabled>reset exposure<small></small></button><button id="rec" disabled>stop recording<small></small></button><div id="auto"><button data-m="off">autosteer off</button><button data-m="shadow">shadow</button><button data-m="on">ON</button></div><div id="follow"><button data-f="sidewalk">sidewalk</button><button data-f="street">street (right)</button></div><div id="hud">connecting...</div><div id="state"></div><canvas id="hz" width="140" height="140"></canvas>
<script>
const mjpeg = new URLSearchParams(location.search).has('mjpeg');
let v;
if (mjpeg) {
  v = document.createElement('img'); v.src = '/stream';
  v.onerror = () => setTimeout(() => { v.src = '/stream?' + Date.now(); }, 1000);
  document.getElementById('mode').innerHTML = 'MJPEG &middot; <a href="/">switch to H.264</a>';
} else {
  v = document.createElement('iframe');
  v.src = `http://${location.hostname}:8889/cam/?controls=false&muted=true&autoplay=true&playsinline=true`;
  v.allow = 'autoplay';
  document.getElementById('mode').innerHTML = 'H.264 / WebRTC &middot; <a href="/?mjpeg">switch to MJPEG</a>';
}
v.id = 'v'; document.body.prepend(v);

const hud=document.getElementById('hud'), c=document.getElementById('hz').getContext('2d');
function horizon(roll,pitch){
  const r=70; c.clearRect(0,0,140,140); c.save();
  c.beginPath(); c.arc(r,r,r-2,0,2*Math.PI); c.clip(); c.translate(r,r); c.rotate(-roll*Math.PI/180);
  const off=Math.max(-r,Math.min(r,pitch*1.5));
  c.fillStyle='#3a6ea5'; c.fillRect(-2*r,-2*r,4*r,2*r+off);
  c.fillStyle='#7a5a32'; c.fillRect(-2*r,off,4*r,2*r);
  c.strokeStyle='#fff'; c.beginPath(); c.moveTo(-2*r,off); c.lineTo(2*r,off); c.stroke(); c.restore();
  c.strokeStyle='#ff0'; c.lineWidth=2; c.beginPath(); c.moveTo(r-30,r); c.lineTo(r+30,r); c.stroke(); c.lineWidth=1;
}
const f=(x,n=1)=>(x>=0?' ':'')+x.toFixed(n);
async function poll(){
  try{
    const d=await (await fetch('/imu')).json();
    if(!d.available){hud.textContent='no IMU';}
    else{
      const [ax,ay,az]=d.accel, [gx,gy,gz]=d.gyro, g=Math.hypot(ax,ay,az)/9.81;
      hud.textContent=`roll  ${f(d.roll)} deg\\npitch ${f(d.pitch)} deg\\n\\ngyro deg/s\\n x ${f(gx)}  y ${f(gy)}  z ${f(gz)}\\n\\naccel m/s2  (${g.toFixed(2)} g)\\n x ${f(ax,2)}  y ${f(ay,2)}  z ${f(az,2)}`;
      horizon(d.roll,d.pitch);
    }
  }catch(e){hud.textContent='disconnected';}
  setTimeout(poll,200);
}
poll();
const st=document.getElementById('state'), colors={ARMED:'#f55',READY:'#5d5',REARM:'#fc3',FAULT:'#fc3',OFFLINE:'#999'};
const vb=document.getElementById('view'); let viewAt=0;
function showView(x){ for(const b of vb.children) b.className=b.dataset.v===x?'on':''; }
vb.onclick=async e=>{
  const x=e.target.dataset.v; if(!x) return;
  showView(x); viewAt=Date.now();
  try{ await fetch('/view?v='+x,{method:'POST'}); }catch(err){}
};
const eb=document.getElementById('exp'); let expAt=0;
function showExp(x){
  eb.disabled=x!=='locked';
  eb.lastChild.textContent={locked:'locked for this recording',adjusting:'adjusting...',auto:'not locked: adjusting by itself'}[x]||'';
}
eb.onclick=async()=>{
  showExp('adjusting'); expAt=Date.now();
  try{ await fetch('/exposure',{method:'POST'}); }catch(err){}
};
const rb=document.getElementById('rec'); let recAt=0, recOn=false;
function showRec(d){
  recOn=!!d.recording;
  const running=d.state!=='OFFLINE';
  rb.disabled=!(d.recording||(d.rec_paused&&running));
  rb.className=d.recording?'stop':'';
  rb.firstChild.textContent=d.recording||!d.rec_paused?'stop recording':'start recording';
  rb.lastChild.textContent=d.recording?'':!d.rec_paused?'starts with control_steering.py':running?'not recording':'needs control_steering.py running';
}
rb.onclick=async()=>{
  rb.disabled=true; rb.lastChild.textContent=recOn?'stopping...':'starting...'; recAt=Date.now();
  try{ await fetch('/record?on='+(recOn?0:1),{method:'POST'}); }catch(err){}
};
const ab=document.getElementById('auto'), fb=document.getElementById('follow'); let autoAt=0, autoState={available:false,mode:'off',follow:'sidewalk'};
function showAuto(a){
  autoState={...autoState,...a};
  for(const b of ab.children){ b.className=autoState.available&&b.dataset.m===autoState.mode?'on':''; b.disabled=!autoState.available; }
  for(const b of fb.children){ b.className=autoState.available&&b.dataset.f===autoState.follow?'on':''; b.disabled=!autoState.available; }
}
ab.onclick=async e=>{
  const m=e.target.dataset.m; if(!m||e.target.disabled) return;
  if(m==='on' && !confirm('Autosteer ON: it will tap the steering whenever the arm switch is held and the ramp is driving. Steering with the stick overrides it; releasing the arm switch stops everything.')) return;
  showAuto({available:true,mode:m}); autoAt=Date.now();
  try{ await fetch('/autosteer?mode='+m,{method:'POST'}); }catch(err){}
};
fb.onclick=async e=>{
  const f=e.target.dataset.f; if(!f||e.target.disabled) return;
  showAuto({available:true,follow:f}); autoAt=Date.now();
  try{ await fetch('/autosteer?follow='+f,{method:'POST'}); }catch(err){}
};
async function pollState(){
  let d;
  try{ d=await (await fetch('/state')).json(); }catch(e){ d={state:'OFFLINE',faults:['no connection']}; }
  if(d.view && Date.now()-viewAt>1000) showView(d.view);   // the stream is shared: follow switches made by other viewers
  if(d.exposure && Date.now()-expAt>1000) showExp(d.exposure);
  st.style.color=colors[d.state]||'#eee';
  if(Date.now()-recAt>1000) showRec(d);
  if(d.autosteer && Date.now()-autoAt>1000) showAuto(d.autosteer);
  st.textContent=d.state+(d.recording?'  \\u25cf REC':'');
  const lines=[...(d.faults||[])];
  if(d.recording) lines.unshift(d.recording);
  else if(d.last_recording) lines.push('saved '+d.last_recording);
  if(d.state==='REARM') lines.push('release the arm switch');
  for(const [m,v] of Object.entries(d.vesc||{})) if(v) lines.push(`${m} ${v.erpm} erpm  ${v.v_in.toFixed(1)} V  ${v.current_in.toFixed(1)} A`);
  if(d.autosteer && d.autosteer.text && d.autosteer.mode!=='off') lines.push('', ...d.autosteer.text.split('\\n'));
  if(lines.length){ const s=document.createElement('small'); s.textContent='\\n'+lines.join('\\n'); st.append(s); }
  setTimeout(pollState,250);
}
pollState();
</script></body></html>"""

# ---------- HTTP server ----------
class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = self.path.split("?")[0]
        if path not in ("/imu", "/state"):
            print(f"request {path} from {self.client_address[0]}", flush=True)
        if path == "/":
            self._send(200, "text/html; charset=utf-8", PAGE)
        elif path == "/imu":
            with imu_lock:
                body = json.dumps(imu).encode()
            self._send(200, "application/json", body)
        elif path == "/state":
            self._send(200, "application/json", json.dumps(control_snapshot()).encode())
        elif path == "/front.png":
            with front_shot_cond:
                n = front_shot["id"]
                front_shot["want"] = True
                front_shot_cond.wait_for(lambda: front_shot["id"] != n, timeout=3)
                body = front_shot["png"] if front_shot["id"] != n else None
            if body:
                self._send(200, "image/png", body)
            else:
                self._send(503, "text/plain", b"no picture from the front camera")
        elif path == "/stream":
            self._mjpeg()
        else:
            self._send(404, "text/plain", b"not found")

    def do_POST(self):
        global live_view
        path, _, query = self.path.partition("?")
        if path == "/exposure":
            reset_exposure()
            print(f"exposure reset (from {self.client_address[0]}): {exposure_state()}", flush=True)
            return self._send(200, "application/json", json.dumps({"exposure": exposure_state()}).encode())
        if path == "/record" and query in ("on=0", "on=1"):
            recorder.paused = query == "on=0"
            print(f"recording {'stopped' if recorder.paused else 'started'} from the web page ({self.client_address[0]})", flush=True)
            return self._send(200, "application/json", json.dumps({"rec_paused": recorder.paused}).encode())
        if path == "/autosteer":
            if query.startswith("mode=") and autosteer.set_mode(query[5:]):
                print(f"autosteer -> {autosteer.mode} (from {self.client_address[0]})", flush=True)
                return self._send(200, "application/json", json.dumps(autosteer.status()).encode())
            if query.startswith("follow=") and autosteer.set_follow(query[7:]):
                print(f"autosteer follow -> {autosteer.follow} (from {self.client_address[0]})", flush=True)
                return self._send(200, "application/json", json.dumps(autosteer.status()).encode())
        view = query[2:] if query.startswith("v=") else None
        if path != "/view" or view not in ("ir", "color"):
            return self._send(404, "text/plain", b"not found")
        live_view = view
        print(f"live view -> {view} (from {self.client_address[0]})", flush=True)
        self._send(200, "application/json", json.dumps({"view": view}).encode())

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _mjpeg(self):
        global mjpeg_clients
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        with mjpeg_lock:
            mjpeg_clients += 1
        last_id = -1
        try:
            while not stop.is_set():
                with cond:
                    cond.wait_for(lambda: frame_id != last_id or stop.is_set(), timeout=1)
                    jpg, last_id = latest_jpg, frame_id
                if jpg:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    bump("mjpeg")
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            with mjpeg_lock:
                mjpeg_clients -= 1

    def log_message(self, *a): pass

# ---------- main ----------
def main():
    ts_ip = subprocess.check_output(["tailscale", "ip", "-4"]).decode().split()[0]
    server = ThreadingHTTPServer((ts_ip, PORT), Handler)
    server.daemon_threads = True

    def shutdown(*_):
        stop.set()
        threading.Thread(target=server.shutdown).start()

    def front():
        try:
            capture()
        finally:
            if not stop.is_set():
                print("front camera thread ended - exiting so systemd restarts us", flush=True)
                shutdown()

    cam = threading.Thread(target=front)
    cam.start()
    back = threading.Thread(target=capture_rear) if REAR_CAM is not None else None
    if back:
        back.start()
    recorder.start()
    autosteer.start()
    threading.Thread(target=report, daemon=True).start()
    threading.Thread(target=listen_control, daemon=True).start()
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    print(f"open http://{ts_ip}:{PORT}/   (MJPEG fallback: /?mjpeg)")
    server.serve_forever()
    cam.join()
    if back:
        back.join()
    recorder.join()

if __name__ == "__main__":
    main()
