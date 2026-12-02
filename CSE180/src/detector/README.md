# detector — person detections from the warehouse camera

`ament_python` package for stage 4 of the project. It subscribes to the simulated RGB camera,
runs a YOLO model on the newest frame at about 2 Hz, and publishes a `Detection2DArray` with
one entry per person. When nothing is found it publishes the same array with no entries, so a
consumer can tell "I looked and saw nobody" from "nothing was published".

This package only perceives. It does not use TF, depth or navigation, and it does not know where
the robot is; stage 5 pairs the detections with the depth image that carries the same stamp.

## Build and run

```bash
# build (from /MRTP/CSE180)
source /opt/ros/jazzy/setup.bash
colcon build --packages-select detector
source install/setup.bash

# run
PYTHONPATH=/.venv/lib/python3.12/site-packages:$PYTHONPATH ros2 run detector detector
```

The `PYTHONPATH` prefix is not optional. `ultralytics` (and `torch`, `cv2`, `numpy`) are
installed in the container venv `/.venv`, while `rclpy`, `sensor_msgs` and `vision_msgs` live in
`/opt/ros/jazzy`. Both interpreters mix the two trees fine, so one variable is enough:

| Invocation | Result |
|---|---|
| `ros2 run detector detector` | one error line naming the variable, **exit 1** |
| `PYTHONPATH=/.venv/lib/python3.12/site-packages:$PYTHONPATH ros2 run detector detector` | runs |

Without the prefix the node does not raise a traceback; it logs

```
[ERROR] [detector]: ultralytics is not importable. In this container it lives in /.venv, so
start the node with PYTHONPATH=/.venv/lib/python3.12/site-packages:$PYTHONPATH (README.md)
(No module named 'ultralytics')
```

`weights` defaults to `yolo26n.pt`, which ultralytics resolves in the working directory and
downloads if it is missing (the container had no network at build time, so the measurements
below pass `-p weights:=/tmp/yolo/yolo26n.pt` explicitly). Starting the node:

```bash
PYTHONPATH=/.venv/lib/python3.12/site-packages:$PYTHONPATH \
  ros2 run detector detector --ros-args -p weights:=/tmp/yolo/yolo26n.pt -p verbose:=true
```

## Interfaces

**Topics**

| Direction | Topic | Type | QoS |
|---|---|---|---|
| subscribes | `/rgbd_camera/image` | `sensor_msgs/Image` | **BEST_EFFORT**, VOLATILE, keep-last 1 |
| publishes | `/detector/detections` | `vision_msgs/Detection2DArray` | default (RELIABLE, depth 10) |

**Parameters**

| Name | Default | Meaning |
|---|---|---|
| `image_topic` | `/rgbd_camera/image` | camera to read |
| `output_topic` | `/detector/detections` | detection array to publish |
| `rate_hz` | `2.0` | timer period, i.e. the maximum detection rate |
| `weights` | `yolo26n.pt` | model file name or path |
| `imgsz` | `480` | inference size; measured 222–318 ms/frame in the sim (section D.2 of the search record) |
| `conf` | `0.4` | confidence threshold |
| `device` | `cpu` | ultralytics device string |
| `verbose` | `false` | one log line per published array with the person count and the inference time |

**Message layout.** `header.frame_id` and `header.stamp` are the source image's. Each entry:

* `bbox.center.position.x/y`: box centre in **pixels** of that image (`theta` unused),
* `bbox.size_x` / `bbox.size_y`: box width and height in pixels,
* `results[0].hypothesis.class_id`: `"person"`, `hypothesis.score`: the model's confidence.

Entries are ordered by descending confidence, so `detections[0]` is the strongest candidate.
Only the `person` class is reported; every other class is dropped.

## How it works

1. **Callback stores, timer computes.** `on_image` only keeps the newest `Image`. Inference runs
   in the timer, so the subscription never blocks on the model and an old frame is never queued:
   a frame that is superseded before the tick simply never gets detected in.
2. **Fixed rate, not camera rate.** The timer runs at `rate_hz`; the node publishes only when the
   newest frame carries a stamp it has not handled yet. A stalled or slow camera therefore
   produces no output rather than a repeated array with a stale stamp.
3. **Header copy.** `frame_id` and `stamp` are copied explicitly, because the depth image from
   the same camera carries the identical stamp (verified in the search record, section C) — that
   is what lets stage 5 pair a detection with a distance.
4. **Best-effort camera subscription.** The camera publishes RELIABLE. A RELIABLE subscriber here
   slowed the camera stream from 9.5 Hz to **7.7 Hz** while the node was running, because a
   ~0.5 s inference pass blocks the single-threaded executor and the bridge then waits on the
   reliable queue. BEST_EFFORT keeps the camera at its own rate for every other consumer, and a
   frame this node misses is replaced by the next one anyway. Measured again after the change:
   9.2–9.8 Hz with the node running.
5. **RGB → BGR.** The image is decoded with `np.frombuffer(...).reshape(h, w, 3)` (the
   `inspect_cam.py` decode) and flipped to BGR with `[:, :, ::-1]`, which is the convention
   ultralytics assumes for numpy input, measured in the stage-2 experiments (search record D.3).
   A frame whose encoding is not `rgb8` or whose `step` is not `width*3` is skipped with a
   once-only warning instead of being misread.
6. **Failures are local.** A missing `ultralytics` is fatal with the message above; an inference
   error on one frame is logged and the node continues; a pass longer than the period warns once.
7. **Clean stop.** Ctrl+C cancels nothing (there is no goal) but must exit 0: see
   "Limitations" for the two shutdown bugs fixed to get there.

## Measured in the warehouse simulation

Gazebo + Nav2 running, `yolo26n`, `imgsz=480`, `conf=0.4`, robot teleported to the stage-3
viewpoint 1 pose. Rates from `ros2 topic hz` over ~9 s windows after warm-up.

| Condition | Detections | Camera rate | Detection rate |
|---|---|---|---|
| Detector **not** running (baseline) | — | 9.46–9.54 Hz | — |
| (1.00, 2.50) yaw −1.5708, person 1 at 3.5 m | **1 person in every array**, score **0.762**, box 33.3 × 112.2 px, centre (156.9, 81.8) | 9.19–9.50 Hz | 1.92–1.93 Hz |
| Same spot, yaw +1.5708 (person behind the camera) | **0 people in all 18 arrays** | 9.21–9.82 Hz | 1.85–1.89 Hz |

Interpretation:

* **One person, correct place.** The box is 112 px tall in a 240 px frame. From the measured
  71.6° horizontal FOV the vertical FOV is ~56.8°, so a ~1.7 m person at 3.5 m should span
  ~115 px — 112 px measured. The centre is 3 px left of the image centre, and the robot x equal
  to the person x, so the person is straight ahead: as expected.
* **Score.** 0.762 here against 0.656 measured on the same pose in the stage-2 off-line
  experiment (table D.2). The model is deterministic, so the difference is the input: the
  off-line frame was a saved PNG of an earlier robot placement, this is a live frame after the
  teleport. Both are far above the 0.4 threshold; at 6 m the off-line measurement was 0.480,
  i.e. the threshold is the limiting factor at range, not at 3.5 m.
* **Empty array.** Facing away from the only person in range gives 0 entries in 18 consecutive
  arrays — the "looked and saw nobody" case, at the full 2 Hz.
* **Camera unaffected.** 9.2–9.8 Hz with the detector running against a 9.46–9.54 Hz baseline
  (`ros2 topic hz` over a 9 s window is itself noisy at the few-percent level).
* **Rate.** 1.85–1.93 Hz rather than exactly 2.0: the timer period is 500 ms and one pass took
  239–337 ms in this run (425–595 ms when Gazebo and Nav2 were busy), so a tick is occasionally
  missed while the previous pass still runs. The first pass after start-up takes ~1.6 s
  (weights are read and the graph is set up on the first `predict`).
* **Shutdown.** Ctrl+C during inference gives exit 0 and no traceback.

## Tests without the simulator

Run before the simulation was used, with a synthetic 320×240 `rgb8` publisher on the camera
topic (helpers in `/tmp`, not part of the package):

| Input | Result |
|---|---|
| ultralytics' `bus.jpg` at 320×240, camera 10 Hz | 4 people, top scores 0.843–0.861; **2.00 Hz** in steady state after warm-up; 96–130 ms per frame after a 0.94 s first pass |
| `bus.jpg` at its native 1080×810 | 4 people, 0.775–0.834. The camera itself stalled here (26 MB/s of RELIABLE frames), so this test says nothing about the rate; the 320×240 case and the simulation do |
| blank 320×240 frame, camera 10 Hz | every array empty, 2.0 Hz |
| camera at 0.5 Hz | publishes 0.500 Hz — no stale-frame republication |
| no `ultralytics` importable | error line + exit 1 |
| `SIGINT` | exit 0, nothing left running |

## Limitations and known behaviour

* **Single pass per tick.** Inference runs in the timer callback on the default single-threaded
  executor. A pass longer than `1/rate_hz` lowers the effective rate (measured 1.85 Hz) instead
  of queueing frames, which is the intended trade. A multi-threaded executor plus a small queue
  would raise the ceiling if a later stage needs it.
* **2 Hz ceiling.** With `yolo26n` at `imgsz=480` the pass costs 0.24–0.6 s on this CPU, so
  `rate_hz` cannot realistically go much above 2 without a smaller `imgsz` (0.374 confidence at
  3.5 m at `imgsz=320`) or a larger model budget.
* **No depth, no TF, no association.** Pixels only. Stationary and moving people are both just
  boxes; merging repeated sightings is stage 6.
* **Fixed threshold.** `conf=0.4` was chosen from the D.5 table; at 6 m the measured confidence
  for person 1 is 0.480, so a slightly worse viewpoint can drop below the threshold. Lowering it
  costs false positives from other objects.
* **Shutdown history.** Two bugs were found and fixed here: `rclpy.spin` raises
  `ExternalShutdownException` on Ctrl+C rather than `KeyboardInterrupt` (both are caught), and
  `rclpy.shutdown()` after the signal handler already ran raises `RCLError` (guarded with
  `rclpy.ok()`). A third appeared only in the simulation: a timer callback that was mid-inference
  when SIGINT arrived then published into a shut-down context and aborted with a traceback; the
  publish is now skipped once `rclpy.ok()` is false.
* **Python dependency not in `package.xml`.** `ultralytics`/`torch` come from the container venv
  and cannot be expressed as a ROS dependency, so the manifest lists only the ROS packages and
  the run command carries the `PYTHONPATH`. `source install/setup.bash` alone is not enough.

## Code provenance and reuse

Paths are relative to the `CSE180` workspace or to the course repository root, as named.

### Reused in this package

| Kind | Source | Name / block | What it does | Why appropriate | Changes |
|---|---|---|---|---|---|
| Library calls, used directly | `CSE180/src/search/docs/experiments/yolo_ladder.py` | the `models[w].predict(path, imgsz=…, conf=…, verbose=False)[0]` call, the person filter `r.names[int(b.cls[0])] == 'person'`, `[float(v) for v in b.xyxy[0]]`, and sorting by `-conf` | Runs a model on one frame, keeps only people, sorts them, reads boxes as floats. | That file measured every number this package's defaults come from (search record D), so the inference call is the measured one, not a guess. | Input is a numpy array instead of a file path; the box is turned into a `Detection2D` (`ry`, `theta`, `pose` left at zero) instead of being printed. |
| Code, adapted | `yolo_compare.py` | `os.environ.setdefault('YOLO_CONFIG_DIR', '/tmp/yolo_cfg')`, `os.environ.setdefault('MPLCONFIGDIR', '/tmp/mpl_cfg')`, `bgr = rgb[:, :, ::-1].copy()` | Keeps ultralytics/matplotlib settings out of the read-only home directory, and pins the BGR convention. | Same container, same writability problem; the flip is the convention that the same script verified on these frames. | Set at module import before `ultralytics`, because the node is started by `ros2 run` rather than by hand; `np.ascontiguousarray` replaces `.copy()` so `predict` gets a C-contiguous array. |
| Code, adapted | `capture_frame.py` | `np.frombuffer(bytes(img.data), dtype=np.uint8).reshape(img.height, img.width, 3)` and the keep-last-1 `Image` subscription with its `QoSProfile` | Decodes an `rgb8` message without `cv_bridge`, and stores only the newest frame. | It is the decode already checked against the same camera, and the newest-frame pattern is exactly what a fixed-rate detector needs. | Reliability is BEST_EFFORT here (see "How it works", item 4); the decode is guarded on `encoding`/`step`; the node keeps one image instead of pairing RGB with depth. |
| Structural pattern | `inspect_cam.py`, `capture_frame.py` | `class X(Node)` with `create_subscription(...)` hydrating plain attributes | A small node class holding the last messages. | These are the project's own experiment scripts; a Python node needs somewhere to keep the newest frame, unlike the C++ labs' free-function style. | Two callbacks and a timer instead of a spin loop that prints; no `use_sim_time` override (the node does not read the clock). |

### Structural patterns followed (not code reuse)

| Pattern | Where it comes from | Note |
|---|---|---|
| `ament_python` layout: `setup.py` with `console_scripts`, `setup.cfg` with `script_dir=/lib/${PROJECT_NAME}`, `resource/<package>`, empty `__init__.py` | `MRTP/src/gazeboenvs/{setup.py,setup.cfg,package.xml,resource/}` | Standard ROS packaging boilerplate, **not** code that originated in the labs or in this course's C++ packages. Kept identical so the workspace builds the same way. `package.xml` lists only `rclpy`, `sensor_msgs` and `vision_msgs`, i.e. what the code imports. |
| `main()` that calls `rclpy.init()`, spins, destroys, shuts down, and returns an exit code via `sys.exit(main())` | Standard rclpy entry point | The return code is what makes the missing-dependency case exit 1 instead of 0. |

### Planned reuse for later stages (not implemented here)

| Kind | Source | Name / block | Planned use |
|---|---|---|---|
| None needed | — | — | Stage 5 consumes `Detection2DArray` + depth + `CameraInfo` in `search`; the header copied here is what its exact-stamp lookup will key on. Nothing in this package needs to change for that. |

### New code that this stage genuinely needs

The newest-frame/timer split with stamp de-duplication, the `Detection2D` construction (centre
and size in pixels, class id and score), the BEST_EFFORT choice and its measurement, the
actionable missing-dependency path, the frame-format guard, and the shutdown handling. None of it
exists in the labs or in the experiment scripts.

## Files

| Path | Contents |
|---|---|
| `detector/detector_node.py` | the whole node: parameters, camera subscription, timer, inference, message building, `main()` |
| `package.xml` | `rclpy`, `sensor_msgs`, `vision_msgs` |
| `setup.py`, `setup.cfg`, `resource/detector` | `ament_python` packaging; console script `detector` |

There is no `test/` directory: the package has no unit-testable logic beyond the ROS plumbing,
and the verification recorded above is a set of measured ROS runs.
