# Plan: the `discover` detector node (C++)

`discover` subscribes to the color image, runs a pretrained YOLO model through ONNX Runtime
(C++ API), and publishes people as `vision_msgs/msg/Detection2DArray`, with the source
image's header copied in. It is the second node in the `search` package. The assignment
asks for a separate `detector` package only when the detector is written in Python.

Facts this plan relies on are in the main [README](../README.md), sections C and D.

> **Status: the plan as written, not a description of the shipped code.** Where the
> implementation diverged — the association and merge rules went through three revisions —
> the record is `results_regression_scene.md`.

**Final layout of the package:**

```
search/
  CMakeLists.txt              # two executables: search, discover
  package.xml
  src/search.cpp              # node 1: navigation, localisation, merging, markers (exists)
  src/discover.cpp            # node 2: the detector (model loading, inference, decoding, ROS)
  models/yolov8n_480.onnx
  launch/search.launch.py     # starts both nodes with use_sim_time:=true
```

**Status (2026-12-02):** All 13 steps are done. `ros2 launch search search.launch.py` runs
the detector and the search together; on a full tour `search` placed person 1 at
(0.89, −0.99), 0.11 m from the truth, and person 2 0.28 m off, with no false people.
Step 13 uses the depth image for distance, with the lidar as cross-check and fallback on disagreement (see its result).
Earlier results: range (step 11) person 1 6.5 m front / 7.5 m sideways, person 2 ≥ 9.5 m;
threshold (step 12) 0.5.

Do the steps in order. Each step ends with a check; do not start the next step until the
check passes.

---

## Phase A: model and test frame

### Step 1. Export the model to ONNX

Use **`yolov8n` with a fixed 480×480 input at opset 12**:

* `yolov8n` scored best in this scene at `imgsz=480`: 0.79–0.87 for both people at 3.5–6 m
  (README D.2);
* its ONNX output is a plain `[1, 84, N]` tensor that is easy to decode by hand;
* `imgsz=480` beat 320 clearly in the same tests.

Run in the container. **Clear `PYTHONPATH` for every venv command:** the image's `.bashrc`
puts `/usr/lib/python3/dist-packages` first, and its old `typing_extensions`, plus numpy,
PIL and requests seen only through it, break torch and make pip skip dependencies.

```bash
source /.venv/bin/activate
env -u PYTHONPATH pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
env -u PYTHONPATH pip install ultralytics "numpy<2" "opencv-python<5" onnx onnxslim
cd /tmp && env -u PYTHONPATH yolo export model=yolov8n.pt format=onnx imgsz=480 opset=12 simplify=True dynamic=False
mkdir -p /MRTP/CSE180/src/search/models
cp /tmp/yolov8n.onnx /MRTP/CSE180/src/search/models/yolov8n_480.onnx
```

This export runs once, offline. The robot software stays C++.

**Check:** `models/yolov8n_480.onnx` exists (12.2 MB). **Done.**

**Findings (2026-12-02, in the container):**

* **OpenCV 4.6's `dnn` cannot run YOLOv8.** The system OpenCV 4.6.0, the version `cv_bridge`
  links, loads the file, but `forward()` fails with an assertion in `shape_utils.hpp:170`.
  Opset 10/11/12 with `simplify=True` fail the same way; `simplify=False` fails in the
  importer at `/model.22/Add`. Every failure is in the detection head, so the export settings
  cannot fix it.
* **Inference therefore uses ONNX Runtime**, from the ROS apt package
  `ros-jazzy-onnxruntime-vendor` (ONNX Runtime 1.24.3, CMake target
  `onnxruntime::onnxruntime`). OpenCV 4.6 stays for resizing, the blob, NMS and drawing.
  (The onnxruntime GitHub release downloads were blocked from the container; the apt
  package was reachable.)
* **Offline check** with a standalone C++ program (onnxruntime + the pipeline of step 4) on
  ultralytics' `bus.jpg`: input `[1,3,480,480]`, output `[1,84,4725]`, three people at
  0.900 / 0.836 / 0.818. **Ultralytics running the same ONNX file gives the same three
  scores, with boxes within 1 px**, so the letterbox, channel order and decoding are right.
  Inference took 28–31 ms (2 threads, 5 runs after warm-up, simulation *not* running).

### Step 2. Capture a test frame

With the simulation running, place the robot 3.5 m north of person 1, facing it, and save
a frame. This is the same pose the README used, so the results can be compared:

```bash
gz service -s /world/warehouse/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --req 'name: "turtlebot4", position: {x: 1.0, y: 2.5, z: 0.01},
         orientation: {x: 0, y: 0, z: -0.7071068, w: 0.7071068}'
# rclpy script: system python with ROS, not the venv
env -u PYTHONPATH PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages \
  /usr/bin/python3 docs/experiments/capture_frame.py /tmp/cap p1_d35
# the teleport does not move AMCL's estimate: re-seed it so Nav2 and TF stay consistent
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 1.0, y: 2.5}, orientation: {z: -0.7071068, w: 0.7071068}}}}"
```

**Check:** `/tmp/cap/p1_d35_rgb.png` shows person 1. **Done.**

**Findings (2026-12-02):** pose read back as (1.000, 2.500, yaw −1.5708). Saved frame:
stamp 63.102 s on both RGB and depth, `rgb8` 320×240, frame
`oakd_rgb_camera_optical_frame`, depth `32FC1` with 247 `inf` pixels, range 0.447–27.6 m.
Person 1 stands fully in view in the aisle. After the re-seed, `map → base_link` read
(0.974, 2.489, yaw −1.556).

Early preview of steps 5–6 with the standalone C++ program on this frame:

| Run | Person score | Box (x, y, w, h) px |
|---|---|---|
| C++ onnxruntime, `yolov8n_480.onnx` | 0.838 | 140, 26, 34, 112 |
| ultralytics, same ONNX | 0.838 | 140, 26, 34, 112 |
| ultralytics, `yolov8n.pt` | 0.845 | 140, 26, 34, 112 |
| README D.2 (earlier session, `.pt`) | 0.843 | 34 × 111 |

Inference took 42–60 ms with the simulation running, against 28–31 ms without it.
`/tmp/cap` is ephemeral, so recapture the frame if the container restarts.

---

## Phase B: inference code, tested offline

### Step 3. Add the `discover` target to the build

`package.xml`, add:

```xml
<depend>sensor_msgs</depend>
<depend>vision_msgs</depend>
<depend>cv_bridge</depend>
<depend>ament_index_cpp</depend>
<depend>onnxruntime_vendor</depend>
<depend>libopencv-dev</depend>
```

`onnxruntime_vendor` resolves through rosdep to `ros-jazzy-onnxruntime-vendor`. Install it
in the container with `rosdep install --from-paths src -y --ignore-src` (from
`/MRTP/CSE180`) or `apt-get install ros-jazzy-onnxruntime-vendor`. It is not in the course
image, so every teammate's container needs it, and so does a recreated container.

`CMakeLists.txt`, add (keep the existing `search` target as it is):

```cmake
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(onnxruntime_vendor REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs dnn)   # dnn: blobFromImage, NMSBoxes

add_executable(discover src/discover.cpp)
ament_target_dependencies(discover rclcpp sensor_msgs vision_msgs cv_bridge ament_index_cpp)
target_link_libraries(discover onnxruntime::onnxruntime ${OpenCV_LIBS})

install(TARGETS search discover DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY models DESTINATION share/${PROJECT_NAME})   # add launch in step 9
```

`install(DIRECTORY)` fails on a folder that does not exist, so `launch` is added to it only
in step 9, when the launch file is written.

Only `discover` links ONNX Runtime and OpenCV, so the search node does not grow.

**Check:** `colcon build --packages-select search` succeeds with a placeholder
`discover.cpp`. **Done.**

**Findings (2026-12-02):** this container had no `/MRTP/CSE180/install` yet, so the first
build sourced the MRTP workspace directly. That workspace provides `navigation`:

```bash
cd /MRTP/CSE180
source /opt/ros/jazzy/setup.bash && source /MRTP/MRTP/install/setup.bash
colcon build --packages-select search      # 1 min 38 s, exit 0, no stderr output
source install/setup.bash
ros2 run search discover --ros-args -p use_sim_time:=true
# [discover]: discover placeholder: ONNX Runtime 1.24.3, OpenCV 4.6.0; detector not implemented yet
```

`install/search/lib/search/` holds `discover` and `search`, and
`install/search/share/search/models/yolov8n_480.onnx` is installed. `rosdep resolve` maps
the new keys to `ros-jazzy-onnxruntime-vendor`, `libopencv-dev`, `ros-jazzy-vision-msgs` and
`ros-jazzy-cv-bridge`.

### Step 4. Write the inference functions in `discover.cpp`

Free functions at the top of `discover.cpp`, with no ROS types in them, so offline mode
(step 5) and the live callback (step 7) share them: `load_model(path, threads)` returning an
`Ort::Session` (keep one `Ort::Env` for the process), and
`detect(session, const cv::Mat& rgb, conf, iou) → std::vector<Det>`, where
`struct Det { cv::Rect2f box; float score; }`. Input is a 320×240 RGB image.

1. **Letterbox** to 480×480: scale `s = min(480/320, 480/240) = 1.5` gives 480×360. Pad
   60 px at the top and bottom with value 114 (the ultralytics pad value). Keep `s`,
   `pad_x = 0`, `pad_y = 60`.
2. **Blob:** `cv::dnn::blobFromImage(img, 1/255.0, {480,480}, {}, /*swapRB=*/false, /*crop=*/false)`.
   YOLO weights expect **RGB**, and the camera already publishes `rgb8`, so do *not* swap.
   (The README's "BGR" finding is about the ultralytics Python API, which converts
   BGR→RGB internally.)
3. **Run:** wrap the blob in an `Ort::Value::CreateTensor<float>` with shape `[1,3,480,480]`
   (no copy), and call `session.Run()` with the input and output names read from the
   session. The output is `[1, 84, 4725]` in row-major order: value `r` of candidate `i` is
   `data[r*4725 + i]`, where rows 0–3 are `cx, cy, w, h` and row `4 + c` is the score of
   class `c`. No transpose is needed.
4. **Decode:** keep candidates where row 4 (COCO class 0, person) > `conf_threshold`. Map
   each box back to the original image: `x = (cx − w/2 − pad_x)/s`,
   `y = (cy − h/2 − pad_y)/s`, size `w/s × h/s`. Clip to 320×240.
5. **NMS:** `cv::dnn::NMSBoxes(boxes, scores, conf_threshold, 0.5, keep)`. The README saw
   two boxes on one person in several frames.

`load_model()` must fail with a clear error if the file is missing or the output is not
`[1, 84, N]`. Set the thread count with `SessionOptions::SetIntraOpNumThreads`.

**Check:** the functions reproduce the ultralytics results. **Done.**

**Findings (2026-12-02):** implemented in `discover.cpp` (namespace `discover`) as
`load_model(path, threads) → Model` and `detect(Model&, rgb, conf, iou) → std::vector<Det>`.
`Model` holds the `Ort::Session`, the tensor names and the shape, and one static `Ort::Env`
serves the whole process. The env logs at ERROR level, which also hides the harmless
GPU-discovery warning. Checked with a throwaway program that compiles `discover.cpp` itself
(its `main()` renamed). The package builds with no warnings.

| Input | `discover.cpp` | ultralytics, same ONNX |
|---|---|---|
| `bus.jpg`, 810×1080 | 0.900 [51,394,193,512], 0.836 [222,409,125,449], 0.818 [668,386,142,488] | identical |
| `/tmp/cap/p1_d35_rgb.png`, 320×240 | 0.838 [140,26,34,112] | identical |

The model reports input 480×480, 4725 candidates, tensor names `images` → `output0`. A
missing model file and a grayscale input both raise a readable exception. One `detect()`
call took 67–75 ms with the simulation running (2 threads, including pre- and
post-processing).

### Step 5. Offline mode and smoke test

Write the node's constructor in `discover.cpp`: declare the parameters (step 7), load the model,
and, if `test_image` is set, run `detect()` on that PNG, print the output shape and the
boxes, then exit. Convert with `cv::cvtColor(BGR2RGB)` after `cv::imread`, which reads BGR.

```bash
colcon build --packages-select search && source install/setup.bash
ros2 run search discover --ros-args -p test_image:=/tmp/cap/p1_d35_rgb.png
```

**Check:** output shape `[1, 84, 4725]` (4725 = 60² + 30² + 15² cells for a 480 input) and
one person box of about 34×111 px. **Done.**

**Findings (2026-12-02):** `DiscoverNode` declares and validates all parameters, loads the
model and logs its shape. In offline mode `main()` runs `run_test_image()` and exits; without
`test_image` it currently warns that live mode is step 7 and exits 0. Results:

| Run | Result |
|---|---|
| `test_image:=/tmp/cap/p1_d35_rgb.png` | `input [1, 3, 480, 480], output [1, 84, 4725]`; 1 person, 0.838, x=140 y=26 w=34 h=112; exit 0 |
| `test_image:=…/bus.jpg` | 3 people, 0.900 / 0.836 / 0.818, same boxes as step 4; exit 0 |
| `model_path:=/nonexistent.onnx` | `[FATAL] model file not found or not readable: /nonexistent.onnx`; exit 1 |
| `conf_threshold:=1.5` | `[FATAL] conf_threshold must be in (0, 1)`; exit 1 |
| `test_image:=/tmp/nope.png` | `[ERROR] cannot read test_image /tmp/nope.png`; exit 1 |

The default `model_path` resolves to `install/search/share/search/models/yolov8n_480.onnx`.
The parameter `input_size` was dropped from the plan: the model file fixes the input size,
and the node reads it from there. The GPU-discovery warning no longer appears, because the
ONNX Runtime env logs at ERROR level.

### Step 6. Parity check against ultralytics

Run ultralytics on the same PNG:

```bash
yolo predict model=yolov8n.pt source=/tmp/cap/p1_d35_rgb.png imgsz=480 conf=0.25
```

**Check:** same number of person boxes, corners within a few pixels, scores within ~0.02
(the README measured 0.843 for yolov8n here). If scores differ a lot, suspect channel order
or the letterbox padding first. **Done.**

**Findings (2026-12-02):** two more frames of person 1 were captured at 4.5 m and 6.0 m
(robot at (1.0, 3.5) and (1.0, 5.0), facing −y; tags `p1_d45`, `p1_d60`). The robot was then
returned to (1.0, 2.5) and AMCL re-seeded. All runs used `conf=0.25` and input 480:

| Frame | `discover` (C++) | ultralytics, ONNX | ultralytics, `.pt` | README D.2, `.pt` |
|---|---|---|---|---|
| 3.5 m | 0.838, 34×112 at (140, 26) | 0.838, identical box | 0.845, identical box | 0.843 |
| 4.5 m | 0.835, 25×88 at (145, 46) | 0.835, identical box | 0.821, 26×88 | 0.822 |
| 6.0 m | 0.791, 19×65 at (149, 66) | 0.791, identical box | 0.792, identical box | 0.791 |

The node reproduces ultralytics on the same ONNX file exactly. Against the `.pt` model the
largest score difference is 0.014 and boxes agree within 1 px, inside the tolerance. Each
frame shows exactly one person box, with no extra detections above 0.25. One `detect()`
took 70–79 ms with the simulation running.

---

## Phase C: the live node

### Step 7. Subscribe, detect, publish

Add the live path to `discover.cpp`:

* Node name `discover`.
* **Subscription** on `image_topic` with `rclcpp::SensorDataQoS()` (best effort, depth 1).
  This is compatible with the RELIABLE publisher, and it drops stale frames instead of
  queuing them behind a ~200 ms inference.
* **Rate limit in the callback:** skip a frame whose stamp is less than `0.9/max_rate_hz`
  after the last processed one. Use the image stamp (sim time), not the wall clock. The
  10 % tolerance is needed (see findings).
* **Convert** with `cv_bridge::toCvShare(msg, "rgb8")` and call `detect()`.
* **Publish** `/detections` (`vision_msgs/msg/Detection2DArray`):
  * `array.header = msg->header`, copied exactly;
  * per detection: the same `header`, `bbox.center.position.x/y` (box centre in pixels),
    `bbox.size_x/size_y`, and one `results[0].hypothesis` with `class_id = "person"` and
    `score`;
  * **publish an empty array when nothing is found**, so the search node can tell "nobody
    seen" from "detector not running".
* Pass `num_threads` to the onnxruntime session (intra-op threads).
* Log the inference time at DEBUG, and an INFO summary every 10 s (frames processed, mean
  ms, detections).

**Parameters** (all with defaults, so `ros2 run` works bare):

| Name | Default |
|---|---|
| `model_path` | `<share/search>/models/yolov8n_480.onnx` (from `ament_index_cpp`) |
| `conf_threshold` | 0.5 |
| `nms_iou` | 0.5 |
| `max_rate_hz` | 3.0 |
| `num_threads` | 2 |
| `image_topic` | `/rgbd_camera/image` |
| `publish_debug_image` | true |
| `test_image` | empty (normal operation) |

`max_rate_hz` was 2.0 while the tour spun at 1.0 rad/s. The tour now spins at 2.5 rad/s
(`results_speed_3x.md`), where 2 Hz samples every 71.6° — exactly the camera's horizontal
field of view, so a bearing is either just covered or missed — and 3 Hz samples every 35°,
which keeps the overlap the plan assumes. The node does not reach 3 Hz on the lab machine
(2.8–3.1 frames/s, 245–290 ms per frame), so the limit is the inference, not the timer.

**Check:** with the robot at the step 2 pose:
`ros2 run search discover --ros-args -p use_sim_time:=true`, then
`ros2 topic hz /detections` shows about 2 Hz, and
`ros2 topic echo /detections --once` shows one person box with a stamp equal to an image
stamp. **Done.**

**Findings (2026-12-02):** robot at (1.0, 2.5) facing person 1, simulation running at a
real-time factor of ~1.0. A throwaway checker recorded every camera stamp and every
`/detections` message:

| Check | Facing person 1, 22 s | Facing away (+y), 10 s |
|---|---|---|
| messages / images seen | 44 / 219 | 20 / 100 |
| rate | **2.00 Hz** sim time, 1.99 Hz wall time; gaps 0.498–0.501 s | 2.00 Hz; same gaps |
| array stamp equals a camera image stamp | **44/44** | **20/20** |
| per-detection headers equal the array header | yes | yes |
| `frame_id` | `oakd_rgb_camera_optical_frame` | same |
| persons per message | 1 in all 44 | **0 in all 20 (empty arrays published)** |
| person | 0.838, `class_id` "person", centre (157.1, 81.5), size 34.1×111.8 px, same as offline | — |

`ros2 topic echo /detections --once` showed the same box and score with matching stamps.
The node's 10-s summary read about 99 images received and 20 processed, with a mean
inference time of 53–69 ms. That is ~12 % of the 500 ms budget at 2 Hz.

* **Rate tolerance bug, fixed.** The first run published 1.67 Hz: processed stamps were
  0.6 s apart, because the frame exactly 0.5 s later compared as slightly under the
  period (rounding and millisecond stamp jitter). Accepting frames at ≥ 0.9 × the period
  gives exactly 2.00 Hz.
* In the first run, 1 of 37 stamps did not match. The checker subscribes best-effort and
  started after the node, so it can miss an image the node received. With the extended
  checker, every stamp matched in both runs.
* **Shutdown:** SIGINT sent straight to the `discover` binary makes rclcpp log
  `signal_handler(SIGINT/SIGTERM)` and exit with code 0. SIGINT sent by PID to the
  `ros2 run` wrapper from a script was *not* passed on to the node. Ctrl+C in a terminal
  signals the whole process group, so it is not affected. Scripts should stop the node
  binary itself, or use `kill -INT -<pgid>`.

### Step 8. Debug image

Publish `/detections/image` (`sensor_msgs/Image`, `rgb8`) with the boxes and scores drawn,
only when `publish_debug_image` is true and the topic has subscribers
(`get_subscription_count() > 0`).

**Check:** the boxed image is visible in RViz (Image display) or `rqt_image_view`. **Done.**

**Findings (2026-12-02):** the publisher uses `SensorDataQoS` (best effort), so in RViz set
the Image display's reliability to *Best Effort*. The frame is drawn on a copy (green box,
filled label "person 0.84" above the box) and published with the same header as the
detections. A throwaway subscriber saved a frame instead of RViz; the result was viewed
and showed the box tight around person 1, in correct colours:

| Check | Result |
|---|---|
| default | `/detections/image` advertised; 12 debug frames in 6 s, **12/12 stamps equal a `/detections` stamp**; 320×240 `rgb8`, frame `oakd_rgb_camera_optical_frame` |
| `publish_debug_image:=false` | only `/detections` advertised; log `debug image off` |

Not checked directly: that nothing is drawn while there is no subscriber (the
`get_subscription_count() > 0` gate). It cannot be observed without subscribing.

### Step 9. Launch file

`launch/search.launch.py` starts `discover` and `search`, both with `use_sim_time: True`,
and passes the `discover` parameters.

**Check:** `ros2 launch search search.launch.py` starts both nodes; the search node drives
its waypoints while `/detections` keeps publishing. **Done.**

**Findings (2026-12-02):**

* **Launch arguments:** `conf_threshold`, `max_rate_hz`, `num_threads` and
  `publish_debug_image` (passed to `discover` with their types), plus `run_search`
  (default true; false starts the detector only, e.g. for the teleop range test in step 11).
  `launch` is now installed (`CMakeLists.txt`), and `launch`/`launch_ros` are exec
  dependencies.
* **No node names in the launch file, on purpose.** The `search` process also contains the
  course Navigator node (`/navigator`). A launch `name=` becomes a `__node:=` remap that
  renames every node in the process. Without a name, launch_ros writes the parameters for
  `/**` (checked in `launch_ros/actions/node.py`), so all three nodes got it:
  `ros2 param get` returned `use_sim_time: True` for `/discover`, `/search` and
  `/navigator`.
* **Detector only** (`run_search:=false conf_threshold:=0.4 num_threads:=3`): the overrides
  arrived (`ros2 param get`, and the startup log printed 0.40 and 3 threads). Ctrl+C to the
  launch shut `discover` down cleanly.
* **Full tour** from (1.0, 2.5), so home = (1.00, 2.48, yaw −1.56). Search log: waypoint 1
  reached (0.02 m), spin; waypoint 2 reached at t+140 s (0.05 m), spin; home reached at
  t+280 s (0.19 m); `Search finished: 2/2 waypoints reached, 0 failed, 2 spin(s) done, home
  reached`, and the process finished cleanly.
* **`/detections` while driving:** measured on the way to waypoint 2 with the step-7
  checker: 2.00 Hz sim time, 26/26 stamps equal to a camera stamp. The 29 ten-second
  summaries over the tour show 97–100 images received and 19–20 processed in every window,
  with mean inference 51–73 ms. Person detections (90 in total) appear only when a known
  person should be in view: at the start facing person 1 (t+6 s), around waypoint 2 near
  person 2 (t+117–157 s), and arriving home facing person 1 (t+267 s on). This is
  consistent with no false positives, but it does not prove it: the summaries do not say
  which person a detection was. Step 12 checks that.
* **`discover` keeps running after `search` exits.** The launch stays up until Ctrl+C.
  Open option: shut the launch down when `search` exits, with an `OnProcessExit` handler.

---

## Phase D: measure and tune

### Step 10. CPU load

Run Gazebo, Nav2, `discover` and `search` together through one full waypoint tour.

**Check:** Nav2 reaches every goal with no controller-rate warnings in the log. If it
doesn't, lower `max_rate_hz` to 1 and re-test.

**Result: pass, `max_rate_hz` stays at 2.0 at the time of this measurement** (the default
is 3.0 now that the tour spins at 2.5 rad/s; see the parameter table above). One full tour
(`ros2 launch search
search.launch.py`, defaults), 308 s recorded. A throwaway recorder logged every `/rosout`
message at WARN or above plus each `/cmd_vel_nav` message, and `top` sampled CPU every 5 s.

* **Goals:** 2/2 waypoints reached, 0 failed, 2 spins, home reached 0.13 m from the saved
  pose. `search` exited cleanly.
* **Controller:** no `Control loop missed its desired rate` warnings. `/cmd_vel_nav` in 29
  active 10-s windows: min 18.1 Hz, median 20.0 Hz, max 20.1 Hz. Gaps between commands:
  median 50 ms, p99 58 ms, max 101 ms.
* **Warnings that did appear (41):**
  * 35× `planner_server`: `Planner loop missed its desired rate of 20.0000 Hz`, mostly at
    19.6–17.5 Hz, lowest 13.3 Hz. This is the planner's rate check, not the controller's.
    It was not recorded in a run without `discover`, so it is not known whether `discover`
    adds to it. Paths were still produced and every goal succeeded.
  * 2× `amcl` initial-pose extrapolation at startup.
  * 4× `search` TF warnings: one at startup before `map` existed, and one transient
    `map <- base_link` extrapolation at waypoint 2, which recovered 2 s later.
* **CPU** (mean of 60 `top` samples, 100 % = one core of 20): Gazebo 173 %, Nav2 container
  160 %, `discover` 29 %, `search` 12 %. 1-min load average: median 9.7, max 13.1.
  `discover` processed 20 of ~100 images per 10 s at a mean of 46–54 ms per inference.
* **Side finding (search, logging only):** the TF failure at waypoint 2 made `search` log
  "Waypoint 2/2 reached; robot is 16.38 m from the requested pose". The pose lookup failed,
  so the distance was computed from the stale waypoint-1 pose; 16.4 m is the waypoint 1 → 2
  distance. Nav2 reported success, and the next line ("home … 24.1 m away") is consistent
  with the robot being at waypoint 2. The log should say the pose was unavailable instead.

### Ctrl+C shutdown (added during Step 10)

Before: Ctrl+C mid-drive made `search` abort (`RCLError … context is not valid`, exit −6)
because rclcpp's default SIGINT handler shuts the context down before the Navigator's
`CancelTask()` can run. The Nav2 goal stayed active and the robot kept driving (~10 m in
16 s) until it was cancelled by hand.

Fix in `src/search.cpp`: `rclcpp::init(..., SignalHandlerOptions::None)` plus a custom
SIGINT/SIGTERM handler that only sets a flag (a second signal exits immediately with
`_exit(130)`). Every loop checks `running()`. When a stop is requested during
`wait_for_task()`, `search` calls `navigator.CancelTask()` while the context is still
valid, then exits normally.

Test (Ctrl+C to the launch mid-drive): `search` logged `Nav2 task cancelled (result:
canceled)`, the robot moved 0.3 m while braking and then stopped, and both `discover` and
`search` reported `process has finished cleanly`.

### Step 11. Detection range (needed for waypoint planning)

Drive with teleop toward each person from ~10 m away. Log one line per frame: the distance
from the robot (TF pose) to the known person position, and the score. Report the distance
at which the detection rate over a window of ~10 frames exceeds 90 %. Do this for both
default people, plus one added Fuel person standing sideways to the camera.

**Check:** a range number per person, recorded in the README. Use it to space the
waypoints.

**Result: done; numbers in README D.7.** Teleport sweeps (gz ground-truth distance; every
pose map-checked for a 0.35 m clear circle after a first attempt put the robot into a wall),
10 frames per distance, `conf_threshold` 0.5:

| Person, view | Continuous 10/10 range | Notes |
|---|---|---|
| Person 1, front (from north) | 2.5–6.5 m | also 10/10 at 7.5 m; 0/10 at 7.0 m (bright background) and ≥ 8 m |
| Person 1, sideways (from east) | 3.5–7.5 m | 0/10 at 8.5 m and beyond; 0/10 at 2.5 m (head out of frame) |
| Person 2, from south | 1.5–7.5 m | limit set by the props behind, not the detector |
| Person 2, from north | 1.5–9.5 m | limit set by the wall |

Every pose was 10/10 or 0/10. The sideways case used person 1 seen from the east, not an
added Fuel model. **Use 3–6 m** from a viewpoint to any place a person could stand when
spacing waypoints. The robot was returned to (11.17, 13.89) afterwards and AMCL re-seeded
(TF agreed within 3 cm).

### Step 12. Confidence threshold (needed for the report)

Run the full waypoint tour with `conf_threshold:=0.3`, and log every detection with its
score and the map position the search node gives it.

* Any detection far from a real person is a false positive. Note its score.
* Choose the threshold that removes the false positives while keeping the real people
  above it at the planned viewing distances. Start the comparison at 0.5: the real people
  scored 0.79–0.87 within 6 m.
* The search node's "at least 2 detections" rule filters out more false positives, so
  single frames need not be perfect.

**Check:** a chosen threshold, with the logged scores that justify it, recorded in the
README.

**Result: 0.5 kept; details in README D.8.** Tour at 0.3, 78 boxes, each projected to the map
by a throwaway recorder (search does not project yet).
* False positives: 7 chair/table boxes at 0.30–0.43, seen 8–10 m away. They repeated over 6
  frames at one spot, so the 2-detection rule would not remove them.
* Real people within 3–6 m: ≥ 0.64.
* At 0.5 the only loss is 4 person-1 boxes beyond 6 m.
* Open for step 13: two boxes cut off at the left/right image edge (0.57, 0.45) got a
  background depth and would map 4–10 m from any person. Filter them in the projection: drop
  boxes touching the left/right edge, and drop unclipped boxes whose implied height
  (h·depth/fy) is outside 1.2–2.2 m. Real people measured 1.27–1.83 m, chairs ~1.0 m.

---

## Phase E: hand-off to the search node

### Step 13. Interface contract

What the search node can rely on from `/detections`:

| Field | Guarantee |
|---|---|
| `header.stamp` | exactly the color image stamp, which equals the depth image stamp |
| `header.frame_id` | `oakd_rgb_camera_optical_frame` |
| `bbox.center.position`, `size_x`, `size_y` | pixels in the native 320×240 image, so they index the depth image directly |
| `results[0].hypothesis` | `class_id = "person"`, `score` ≥ `conf_threshold` |
| empty array | frame processed, nobody seen |

On the search side (README stage 5): keep a short buffer of depth frames keyed by stamp.
Take the median of the finite depths in the central ~50 % × 30 % of the box (the upper
body, away from the floor and the background). Back-project with `fx, fy, cx, cy`, then
transform to `map` at `header.stamp` with a ~0.2 s lookup timeout.

**Check:** person 1 is localised within 0.5 m of (1, −1).

**Result: pass, using the lidar instead of the depth image (README D.9).**
* **The change:** the depth plan above was replaced by a lidar projection. Each box takes the
  scan closest in time and keeps the points that project into its columns, using TF time
  travel camera ← lidar through `map`. The nearest cluster is placed in the map, then the
  implied-height check from step 12 and merging within 1 m with a 2-sighting confirmation.
* **Live test against Gazebo truth:** lidar and depth agree within 0.2 m on whole people.
  For a person cut off by the image edge at 1.5 m, depth was 10.0 m off and lidar 0.06 m.
* **Tour result:** person 1 at (0.89, −0.99), **0.11 m** off; person 2 0.28 m off. 64 of
  70 boxes placed, no false people.
* **Revised:** depth is the primary source again, as the assignment specifies. The lidar
  is the cross-check and is used whenever the two disagree by > 0.5 m. Merge radius set to the
  assignment's M = 0.6 m. Person 1 check: (1.12, −0.94), 0.13 m off; full tour not re-run.
* **Bug fixed on the way:** `rclcpp::spin_some()` took one `/tf` message per call, so stamped
  TF lookups failed. The first tour placed 0 boxes, and the same cause produced the stale pose
  log lines in steps 10 and 12. Fixed by spinning one executor with `spin_all()`.

---

**Decided:** the ~12 MB `models/yolov8n_480.onnx` will be committed to git.
