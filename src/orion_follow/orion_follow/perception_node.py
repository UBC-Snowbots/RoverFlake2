"""perception_node: camera image -> Orion pose, tracking and gesture -> `/orion/tracks` and `/orion/command`.

Subscribes to the colour image (best effort, depth 1: only the newest frame is kept), runs Orion's
`GesturePipeline` on a worker thread so frames are dropped instead of queued, publishes one JSON tracks message per
processed frame (also when nobody is in view) and one FOLLOW command per gesture trigger edge.

Finding Orion (`orion_bench`, which needs torch and OpenCV; it lives in UBC-Snowbots/LearnFlake2 under `orion/`). In order:
  1. `ORION_HOME=<path of the orion/ directory of a LearnFlake2 checkout>` is put on sys.path;
  2. otherwise `orion_bench` is imported if it is already importable (PYTHONPATH, `pip install -e orion/`).
Finding the models: parameters `pose_model` / `classifier_model` (file or artifact directory), then
`ORION_POSE_MODEL` / `ORION_CLASSIFIER_MODEL`, then `$ORION_MODELS_DIR/{yolo11n_pose_640,attention_gcn_w48_s0}`, then
`<orion>/models/...` of the checkout that provides `orion_bench`.
"""
import importlib
import importlib.util
import os
from pathlib import Path
import signal
import sys
import threading
import time

from orion_follow import contract

POSE_DIR = "yolo11n_pose_640"
CLASSIFIER_DIR = "attention_gcn_w48_s0"
HOME_ENV = "ORION_HOME"
MODELS_ENV = "ORION_MODELS_DIR"
POSE_ENV = "ORION_POSE_MODEL"
CLASSIFIER_ENV = "ORION_CLASSIFIER_MODEL"


# ---------------------------------------------------------------- finding Orion

def ensure_orion_on_path():
    """Make `orion_bench` importable (see the module docstring) and return the Orion checkout directory."""
    home = os.environ.get(HOME_ENV)
    if home:
        root = Path(home).expanduser().resolve()
        if not (root / "orion_bench" / "__init__.py").is_file():
            raise RuntimeError(f"{HOME_ENV}={home} has no orion_bench/ package; point it at the orion/ directory of the checkout")
        if str(root) not in sys.path:
            sys.path.insert(0, str(root))
        return root
    spec = importlib.util.find_spec("orion_bench")
    if spec is not None and spec.origin:
        return Path(spec.origin).resolve().parent.parent
    raise RuntimeError(f"orion_bench is not importable. Set {HOME_ENV} to the orion/ directory of the LearnFlake2 checkout, "
                       "or add it to PYTHONPATH (or `pip install -e` it)")


def import_orion(name):
    """Import `orion_bench.<name>` after making Orion importable."""
    ensure_orion_on_path()
    return importlib.import_module(f"orion_bench.{name}")


def resolve_model(configured, env_var, dirname):
    """Path of a model (file or artifact directory): parameter, environment variable, models directories."""
    root = ensure_orion_on_path()
    candidates = [("parameter", configured), (env_var, os.environ.get(env_var, "")),
                  (MODELS_ENV, os.path.join(os.environ[MODELS_ENV], dirname) if os.environ.get(MODELS_ENV) else ""),
                  ("Orion checkout", str(root / "models" / dirname))]
    tried = []
    for label, candidate in candidates:
        if candidate:
            path = Path(candidate).expanduser()
            if path.exists():
                return str(path)
            tried.append(f"{label}: {path}")
    raise RuntimeError(f"Model {dirname} not found. Tried {'; '.join(tried)}. "
                       f"Set the node parameter, {env_var}, or {MODELS_ENV} (a directory holding {POSE_DIR} and {CLASSIFIER_DIR})")


# ---------------------------------------------------------------- pure message logic

class Timebase:
    """Header stamps (s) to seconds since the first frame; a stamp that goes backwards starts a new timeline."""

    def __init__(self):
        self.origin = self.last = None

    def relative(self, stamp):
        """(seconds since origin, True when the stamp went backwards and the timeline restarted)."""
        restarted = self.last is not None and stamp < self.last
        if self.origin is None or restarted:
            self.origin = stamp
        self.last = stamp
        return stamp - self.origin, restarted


def tracks_payload(people, stamp, width, height):
    """Contract `tracks` message dict. Keypoints are converted from normalized to pixels. `gesture_score` is 0.0 until
    the track's window is full."""
    tracks = []
    for person in people:
        tracks.append({
            "id": person.id,
            "box": [round(float(v), 1) for v in person.box],
            "score": round(float(person.confidence), 4),
            "keypoints": [[round(float(x) * width, 1), round(float(y) * height, 1), round(float(c), 3)] for x, y, c in person.points],
            "gesture_score": 0.0 if person.score is None else round(float(person.score), 4),
            "gesture_active": bool(person.triggered),
        })
    return {"stamp": stamp, "frame_id": contract.OPTICAL_FRAME, "width": int(width), "height": int(height), "tracks": tracks}


def gesture_commands(people, stamp):
    """Contract `command` dicts: one FOLLOW per person whose gesture trigger fired on this frame."""
    return [{"stamp": stamp, "command": "FOLLOW", "source": "gesture", "track_id": person.id}
            for person in people if person.new_trigger]


# ---------------------------------------------------------------- node

class PerceptionNode:
    """Wraps an rclpy node. `pipeline` may be injected (tests); otherwise Orion's models are loaded from the parameters."""

    def __init__(self, node, pipeline=None, on_failure=None):
        from rcl_interfaces.msg import ParameterDescriptor
        from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
        from sensor_msgs.msg import Image
        from std_msgs.msg import String

        self.node = node
        self.on_failure = on_failure
        self.failed = False
        self.logger = node.get_logger()
        number = ParameterDescriptor(dynamic_typing=True)

        def declare(name, default, descriptor=None):
            return node.declare_parameter(name, default, descriptor or ParameterDescriptor()).value

        image_topic = declare("image_topic", contract.IMAGE_TOPIC)
        tracks_topic = declare("tracks_topic", contract.TRACKS_TOPIC)
        command_topic = declare("command_topic", contract.ORION_COMMAND_TOPIC)
        reliable = declare("image_reliable", False)
        self.max_rate_hz = float(declare("max_rate_hz", 0.0, number))
        self.stats_period = float(declare("stats_period_s", 10.0, number))
        if self.max_rate_hz < 0 or self.stats_period <= 0:
            raise ValueError("max_rate_hz must be >= 0 and stats_period_s must be > 0")
        self.image_topic = image_topic

        self.ros_source = import_orion("ros_source")
        self.pipeline = pipeline if pipeline is not None else self._load_pipeline(declare, number)
        self.timebase = Timebase()

        self._lock = threading.Condition()
        self._latest = None
        self._stopping = False
        self._received = self._dropped = 0
        self._processed = 0
        self._pose_ms = self._total_ms = 0.0
        self._report = (time.monotonic(), 0, 0, 0, 0.0, 0.0)  # time, received, dropped, processed, pose_ms, total_ms

        qos_out = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        self.tracks_pub = node.create_publisher(String, tracks_topic, qos_out)
        self.command_pub = node.create_publisher(String, command_topic, qos_out)
        self._string = String
        qos_in = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE if reliable else QoSReliabilityPolicy.BEST_EFFORT,
                            history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.subscription = node.create_subscription(Image, image_topic, self._on_image, qos_in)
        self.stats_timer = node.create_timer(self.stats_period, self._log_stats)
        self._worker = threading.Thread(target=self._work, name="orion-perception", daemon=True)
        self.logger.info(f"Subscribed to {image_topic} ({'reliable' if reliable else 'best effort'}, depth 1); "
                         f"publishing {tracks_topic} and {command_topic}"
                         + (f"; at most {self.max_rate_hz:g} frames/s" if self.max_rate_hz else ""))

    def _load_pipeline(self, declare, number):
        pose = declare("pose_model", "")
        classifier = declare("classifier_model", "")
        manifest = declare("classifier_manifest", "")
        device = declare("device", "cpu")
        threads = int(declare("torch_threads", 4))
        threshold = float(declare("threshold", -1.0, number))
        trigger_k = int(declare("trigger_k", 6))
        trigger_m = int(declare("trigger_m", 8))
        pipeline = import_orion("pipeline")
        if threads > 0:
            pipeline.torch.set_num_threads(threads)
        spec = pipeline.resolve_models(resolve_model(pose, POSE_ENV, POSE_DIR), resolve_model(classifier, CLASSIFIER_ENV, CLASSIFIER_DIR),
                                       manifest or None)
        loaded = pipeline.GesturePipeline.load(spec, device, trigger_k, trigger_m, threshold if threshold >= 0 else None)
        self.logger.info(f"Orion models loaded on {device} ({threads} threads): pose {spec.pose_path}, classifier {spec.classifier_path}; "
                         f"target '{spec.target}', window {spec.window}, threshold {loaded.threshold}, trigger {trigger_k} of last {trigger_m}")
        if loaded.threshold is None:
            self.logger.warning("The classifier has no manifest and no threshold parameter was given: gestures will never trigger")
        return loaded

    def start(self):
        self._worker.start()

    def stop(self):
        with self._lock:
            self._stopping = True
            self._lock.notify_all()
        if self._worker.is_alive():
            self._worker.join(timeout=10)
        self.logger.info(f"Stopped: {self._received} frames received, {self._processed} processed, {self._dropped} dropped")

    def _on_image(self, message):
        """Executor thread: keep only the newest frame and wake the worker. No decoding or inference here."""
        with self._lock:
            if self._latest is not None:
                self._dropped += 1
            self._latest = message
            self._received += 1
            self._lock.notify()

    def _next_frame(self, last_start):
        """Worker thread: wait for a frame (honouring max_rate_hz) and take the newest one. None once stopping."""
        with self._lock:
            while self._latest is None and not self._stopping:
                self._lock.wait()
            if self._stopping:
                return None
            if self.max_rate_hz and last_start is not None:
                remaining = 1.0 / self.max_rate_hz - (time.monotonic() - last_start)
                if remaining > 0:
                    # Condition.wait returns early on notify (every new frame), so loop until the period has passed.
                    deadline = time.monotonic() + remaining
                    while not self._stopping and (left := deadline - time.monotonic()) > 0:
                        self._lock.wait(left)
                    if self._stopping:
                        return None
            message, self._latest = self._latest, None
            return message

    def _work(self):
        last_start = None
        try:
            while True:
                message = self._next_frame(last_start)
                if message is None:
                    return
                last_start = time.monotonic()
                self.process(message)
        except Exception as exc:
            self.failed = True
            self.logger.error(f"perception failed, shutting down: {type(exc).__name__}: {exc}")
            if self.on_failure:
                self.on_failure()

    def process(self, message):
        """Convert, run the pipeline, publish tracks and commands for one Image message."""
        started = time.perf_counter()
        stamp = contract.stamp_to_seconds(message.header.stamp)
        if stamp <= 0:
            self.logger.error(f"Image on {self.image_topic} has a zero header stamp; the publisher must stamp its frames. "
                              "Dropping frames.", throttle_duration_sec=5.0)
            return
        frame = self.ros_source.image_to_bgr(message.data, message.height, message.width, message.step, message.encoding)
        timestamp, restarted = self.timebase.relative(stamp)
        if restarted:
            self.logger.warning(f"Image stamps on {self.image_topic} went backwards; forgetting all tracks")
            self.pipeline.reset()
        people, _ = self.pipeline.step(frame, timestamp)
        height, width = frame.shape[:2]
        self.tracks_pub.publish(self._string(data=contract.encode(tracks_payload(people, stamp, width, height))))
        for command in gesture_commands(people, stamp):
            self.command_pub.publish(self._string(data=contract.encode(command)))
            self.logger.info(f"Gesture trigger on track {command['track_id']}: FOLLOW")
        with self._lock:
            self._processed += 1
            self._pose_ms += self.pipeline.last_pose_ms
            self._total_ms += (time.perf_counter() - started) * 1000

    def _log_stats(self):
        """Executor thread, every stats_period_s: processing rate, input rate, drops and mean latency."""
        now = time.monotonic()
        with self._lock:
            current = (now, self._received, self._dropped, self._processed, self._pose_ms, self._total_ms)
        elapsed = current[0] - self._report[0]
        received, dropped, processed = (current[i] - self._report[i] for i in (1, 2, 3))
        pose_ms, total_ms = current[4] - self._report[4], current[5] - self._report[5]
        self._report = current
        if received == 0:
            publishers = self.node.count_publishers(self.image_topic)
            self.logger.warning(f"No frames on {self.image_topic} in the last {elapsed:.0f} s ({publishers} publisher"
                                f"{'s' if publishers != 1 else ''} visible)")
            return
        mean = (lambda total: f"{total / processed:.0f}") if processed else (lambda total: "n/a")
        self.logger.info(f"{processed / elapsed:.1f} fps processed, {received / elapsed:.1f} fps received, {dropped} dropped; "
                         f"mean pose {mean(pose_ms)} ms, mean per frame {mean(total_ms)} ms")


def main(args=None):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    # Python-level handlers: SIGINT (Ctrl-C, launch) and SIGTERM both just request a clean shutdown of the main thread.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    node = rclpy.create_node("perception_node")
    perception = None
    executor = SingleThreadedExecutor()
    spinner = None
    try:
        perception = PerceptionNode(node, on_failure=stop.set)
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, name="orion-spin", daemon=True)
        spinner.start()
        if not stop.is_set():
            perception.start()
            stop.wait()
    except Exception as exc:
        node.get_logger().error(f"perception_node could not start: {type(exc).__name__}: {exc}")
        return 1
    finally:
        if perception is not None:
            perception.stop()
        executor.shutdown()
        if spinner is not None:
            spinner.join(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
    return 1 if perception.failed else 0


if __name__ == "__main__":
    sys.exit(main())
