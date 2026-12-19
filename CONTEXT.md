# lifeOS

A wearable rig that captures the motion of a person's arm, hand and fingers from IMUs and cameras, and rebuilds it live on a PC.

## Language

### Sensing

**Rig Camera**:
The ESP32-S3-CAM's OV3660 in the gimbal pod on the forearm, looking at the hand. The main source of the Hand Model.
_Avoid_: ego camera, ESP camera, wrist cam

**Webcam**:
The laptop camera, looking at the wearer from the room. Stands in for the Rig Camera during development, and supplies the upper arm and the arm's place in the room.
_Avoid_: exo camera, PC camera, global camera

**Wristband IMU**:
The MPU6050 on the wristband, giving the forearm's orientation. The rig's only IMU in this build.
_Avoid_: forearm IMU, the MPU, sensor

**Gimbal Pod**:
The 3D-printed two-servo pan/tilt mount that carries the Rig Camera on the forearm.
_Avoid_: gimbal, camera mount, cradle

**Servo Tracking**:
Steering the Gimbal Pod so the palm stays centered in the Rig Camera's frame.
_Avoid_: auto-aim, face centering, camera follow

**Hand Landmarks**:
The joint positions that detection finds for one hand in one camera frame.
_Avoid_: keypoints, hand detection, hand tracking

**Telemetry Sample**:
One reading from the rig: orientation, raw sensor counts and servo state at one instant.
_Avoid_: packet, line, data

### The rebuilt arm

**Arm Model**:
The 3D skeleton of the wearer's arm, from shoulder to fingertips, that the PC rebuilds and displays live.
_Avoid_: skeleton, 3D view, visualizer

**Hand Model**:
The part of the Arm Model from the wrist to the fingertips: the palm and the finger joints.
_Avoid_: hand mesh, 3D hand (when the whole arm is meant)
