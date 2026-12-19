# MediaPipe on Windows

Ticket: #5 "MediaPipe on Windows: CPU speed, GPU support, which models" (map #3). Researched 2026-12-19.

## Question

What does MediaPipe give lifeOS on a Windows laptop from Python? CPU fps for Hand and Pose Landmarker, any GPU acceleration, Holistic versus separate models, and whether the 3D world landmarks are usable for the Arm Model.

## Findings

### 1. Package and Python support

- The latest `mediapipe` on PyPI is **1.5.0, released 2026-12-18**. It supports Python 3.9 through 3.14 and ships Windows wheels (`mediapipe-1.5.0-py3-none-win_amd64.whl`, plus win_arm64). Source: [PyPI](https://pypi.org/project/mediapipe/).
- Python 3.12, which V1 pins for PySide6 6.8.0.2, is supported.
- 1.5.0 is a new major version released the day before this research. Pin the version, and check that the Tasks API calls below still match its docs before building on them.

### 2. Speed

- Google publishes only mobile numbers. For the Hand Landmarker full pipeline on a Pixel 6: **17.12 ms CPU, 12.27 ms GPU**. Source: [Hand Landmarker overview](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker).
- The Pose Landmarker page gives **no latency numbers** for the lite, full or heavy models. The bundles take a 224×224 detector input and a 256×256 landmarker input. Source: [Pose Landmarker overview](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker).
- There's no published Windows laptop benchmark, so **fps on Aryan's laptop has to be measured**. Running Hand (one hand) plus Pose lite per Webcam frame is the realistic V2 load.

### 3. GPU on Windows

- MediaPipe's GPU support doc covers OpenGL ES on Android and Linux, and Metal on iOS. On Linux desktops with OpenGL ES 3.1+ it can run TFLite inference on the GPU. **Windows isn't listed.** Source: [GPU Support](https://developers.google.com/edge/mediapipe/framework/getting_started/gpu_support).
- Users on the MediaPipe repo report `BaseOptions.Delegate.GPU` failing from Python while the CPU delegate works. Sources: [#5503](https://github.com/google-ai-edge/mediapipe/issues/5503), [#5568 (macOS)](https://github.com/google-ai-edge/mediapipe/issues/5568), [#6216](https://github.com/google-ai-edge/mediapipe/issues/6216).
- **Conclusion:** on Windows, the Python package is CPU-only in practice. A GPU path would mean a different model stack, such as ONNX conversions run with ONNX Runtime on CUDA or DirectML. That is out of the shortest path, and the map already defers it to "only if the benchmark misses 20 fps".

### 4. Holistic versus separate tasks

- A **Holistic Landmarker** task exists for Python. It combines pose (33), face (478) and both hands (21 each) and outputs normalized plus 3D world landmarks for pose and hands. Source: [Holistic Landmarker Python guide](https://developers.google.com/edge/mediapipe/solutions/vision/holistic_landmarker/python), [overview](https://developers.google.com/edge/mediapipe/solutions/vision/holistic_landmarker).
- The overview also says an upgraded version is coming soon and points to the legacy solution. Holistic also runs face mesh, which lifeOS doesn't need.
- **Recommendation:** run **Hand Landmarker** and **Pose Landmarker** separately. The Rig Camera sees only the hand, so it needs Hand only. The Webcam needs Pose for the shoulder and elbow, plus Hand while it stands in for the Rig Camera. Separate tasks let each source run only what it needs and skip the face cost.

### 5. World landmarks for the Arm Model

- **Hand:** 21 3D keypoints per hand, in metres, with the origin at the **hand's geometric center** (not the wrist). Python field: `hand_world_landmarks`. Source: [Hand Landmarker overview](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker).
- **Pose:** 33 3D keypoints in metres, with the origin at the **midpoint of the hips**. Source: [Pose Landmarker overview](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker).
- Implications for "Arm Model definition":
  - The two outputs live in **different frames**, and neither gives absolute position relative to the camera. The Arm Model has to stitch them, for example by snapping the Hand Model's wrist to the Pose wrist and orienting it from the hand's own landmarks.
  - Depth is estimated from one camera, so treat world landmarks as good for **joint angles and bone directions**, not exact positions. That fits the accuracy test measuring angle error.
  - Pose covers shoulder, elbow and wrist but has only coarse hand points. Finger joints must come from Hand Landmarker.

## Recommendation

1. Pin `mediapipe==1.5.0` (or the latest version confirmed to match the Tasks docs) on Python 3.12, and use the **Tasks API** with **Hand Landmarker** and **Pose Landmarker (lite first)** on the **CPU delegate**.
2. Add a short **benchmark task**: on Aryan's laptop, at 640×480, measure Hand only, Pose lite only, and both together. That decides the per-source pipeline and whether the 20 fps target holds, which in turn decides whether the GPU fog ever becomes a ticket.
3. In "Arm Model definition", build on world landmarks for angles and directions. Stitch the hand to the pose at the wrist, and let the Wristband IMU own forearm orientation.
