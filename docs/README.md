# GreenBlitz neural object detection

**Phase 1 is complete.** The manager accepts timestamped frames from interchangeable sources. The next step is a read-only adapter for a dedicated Limelight 4 with Hailo. The robot does not yet run this new detector. Live camera data, timing and geometry still need hardware validation.

## Continue on another computer

Use JDK 17 and the included Gradle wrapper. For a fresh checkout with access to the GreenBlitz repository, run

```sh
git clone --branch object-detection-phase-2 https://github.com/GreenBlitz/Dumbo-Offseasooooon-2026.git
cd Dumbo-Offseasooooon-2026
git status --short --branch
./gradlew test spotlessJavaCheck build
```

The first build may need internet access for dependencies. To review Phase 1, compare `origin/master` with `origin/object-detection-phase-1`. Phase 2 starts at the same commit as Phase 1. Keep Phase 2 changes on `object-detection-phase-2` and review them against `object-detection-phase-1`. Follow the [branch order](object-detection-implementation.md#branch-and-review-order) for later work.

## Design and roadmap

![Planned architecture from camera input through the manager to commands and optional tracking](object-detection-architecture.png)

| What you need | Where to look |
|---|---|
| Original diagram, target packages, contracts and code examples | [Design](object-detection-design.md) |
| Eight phases, dependencies and acceptance tests | [Implementation plan](object-detection-implementation.md) |
| Model deployment, Limelight data and timestamps | [Limelight 4 and Hailo](object-detection-design.md#limelight-4-and-hailo) |
| Team examples and design decisions | [Research references](object-detection-design.md#design-references) |
| Calibration, fault recovery, performance and replay | [Bench checklist](object-detection-implementation.md#bench-checklist-for-the-first-release) |

## Phase 1 code

The [manager](../src/main/java/frc/robot/vision/objectdetection/ObjectDetectionManager.java) implements the existing [ObjectDetector](../src/main/java/frc/robot/vision/interfaces/ObjectDetector.java) interface. Each source supplies [loggable inputs](../src/main/java/frc/robot/vision/objectdetection/interfaces/ObjectDetectionIO.java) and a processing function. The manager owns freshness and publishes [immutable frame data](../src/main/java/frc/robot/vision/objectdetection/observations/). It works with zero configured sources.

The [test suite](../src/test/java/frc/robot/vision/objectdetection/) covers frame handling with a fake source and AdvantageKit serialization. The Phase 1 baseline is 17 passing tests. The [implementation example](object-detection-implementation.md#using-phase-1-in-a-future-season) uses the current API. The design sketches also include planned features.

## Start Phase 2

1. Read [the Phase 2 checklist](object-detection-implementation.md#2-connect-the-ll4-and-verify-time). Confirm the Hailo variant, firmware, pipeline, model, labels and resolution on the device.
2. Capture empty, single-target, crowded, clipped and restart frames. If hardware is unavailable, label synthetic fixtures clearly and leave the hardware checks open.
3. Implement and test `LimelightObjectDetectionIO` against the common inputs. Keep each frame's detections, identity and time together. Check duplicate publications, disconnects, clock validity and restarts.

Keep model labels, dimensions and camera settings configurable across seasons. Leave pose estimation, odometry, AprilTag processing and shared camera settings unchanged. Robot wiring is planned for Phase 5.
