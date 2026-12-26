# Neural object detection implementation plan

[Design, original diagram, package tree and Java sketches](object-detection-design.md)

**First release** — One dedicated Limelight 4 with Hailo produces fresh, typed robot-relative observations for commands. Replay reproduces the same decisions. The template starts with no configured cameras. No changes to localization logic, shared camera settings or game behavior.

Each numbered step is a proposed pull request. Phase 1 is implemented and tested with fake sources. Do the hardware capture in step 2 as early as possible so real input data informs the design. Work on configuration and geometry can continue with fixtures while hardware is unavailable.

## Branch and review order

Use one branch per phase. Start `object-detection-phase-1` from `master`. Create each subsequent branch from the previous phase's committed work when it is ready. For example, `object-detection-phase-2` starts at the Phase 1 commit, and `object-detection-phase-3` starts at the Phase 2 commit.

Open each PR against the preceding branch while that PR is under review. This keeps each diff focused on one phase. If the parent changes, bring those changes into the child before continuing up the stack. Merge in order and retarget the next PR to `master` once its parent lands. After a squash merge, replay only the child's commits onto the updated `master`.

The table lists the technical prerequisites. The sequential branch order also carries earlier work into phases that could be developed independently.

| PR | Outcome | Technical prerequisites |
|---|---|---|
| 1 | Manager, IO, immutable snapshots and frame lifecycle | None |
| 2 | One coherent, logged LL4 frame | 1 |
| 3 | Model mapping, object definitions and raw rejection reasons | 1 |
| 4 | Robot-relative positions, uncertainty and observation filters | 3 |
| 5 | Robot integration, simulation, replay and bench acceptance | 2, 4 |
| 6 | Optional memory, IDs, association and smoothing | 5 |
| 7 | Time-aligned association across cameras | 6 |
| 8 | Optional selectors, apparent-size ranging and cluster mode | 5 for observations, 6 for track queries |

## 1. Establish the manager and source lifecycle

[Contracts](object-detection-design.md#contracts-and-ownership) · [Update loop and example](object-detection-design.md#frame-lifecycle)

- [x] Add `ObjectDetectionManager implements ObjectDetector` using the existing `getRobotRelativeObjectTranslations()` contract. Keep its own `update()` method separate from the consumer API.
- [x] Add `ObjectDetectionIO` with loggable inputs, `RawObjectDetection`, `ObjectDetectionFrame` and `BoundingBox`. Create per-source state with a unique name, session, frame key, status and capture timestamp. Allow zero sources.
- [x] Implement the state transitions for new, duplicate, empty, out-of-order, stale, disconnected, malformed and wrong-pipeline frames. On reboot discard cached publications before accepting new frame numbers.
- [x] Inject a controllable clock and a fake source. Test the frame lifecycle with raw detections before depending on a real object type or camera. Keep mutable inputs private and return immutable snapshots.

### Using phase 1 in a future season

Each [source](../src/main/java/frc/robot/vision/objectdetection/ObjectDetectionManager.java) pairs an [IO adapter](../src/main/java/frc/robot/vision/objectdetection/interfaces/ObjectDetectionIO.java) with its own pipeline index, maximum age, detection limit and processing function. Use the same manager for different cameras, models and simulations. Supply a processor that converts an immutable frame into a list of observations.

```java
var source = new ObjectDetectionManager.Source(
	cameraIO,
	pipelineIndex,
	maximumAgeSeconds,
	maximumDetections,
	processor::processFrame
);
var manager = new ObjectDetectionManager(List.of(source));
ObjectDetector detector = manager;
```

The adapter reports connection and session each poll. On a new publication, fill the frame identity, pipeline and timing fields, call `inputs.setDetections(detections)` and set `inputs.status` to `FRAME`. Use an empty list for an empty scene. Leave the status at `NO_UPDATE` for silence. Advance the session after a confirmed camera restart. Keep publication times monotonic on the robot clock across restarts.

Call `manager.update()` once per loop when integration is enabled in step 5. Consumers read `detector.getRobotRelativeObjectTranslations()`. Diagnostics can inspect `getLatestFrame(name)` and `getSourceStatus(name)` on the manager. See [the fake adapter](../src/test/java/frc/robot/vision/objectdetection/FakeObjectDetectionIO.java), [manager tests](../src/test/java/frc/robot/vision/objectdetection/ObjectDetectionManagerTest.java) and [AdvantageKit round trip](../src/test/java/frc/robot/vision/objectdetection/ObjectDetectionInputsTest.java) for runnable examples.

**Acceptance test** — `ObjectDetectionManagerTest` polls the same frame five times and processes it once. A valid empty frame clears immediately. Silence expires the snapshot. A stale packet cannot overwrite newer data. Calling a getter ten times makes zero extra IO calls. An incomplete poll cannot reuse the last payload. Reconnecting requires a publication newer than the cached one seen during disconnection. `ObjectDetectionInputsTest` verifies that AdvantageKit preserves the distinction between a missing payload, an empty scene and silence.

## 2. Connect the LL4 and verify time

[Hardware, model deployment and field mapping](object-detection-design.md#limelight-4-and-hailo)

- [ ] Identify Hailo-8 or 8L on the actual device. Record the OS, pipeline ID, model, labels, resolution and enabled outputs. Set up the matching Neural Detector in individual mode. Keep the robot adapter read-only.
- [ ] Capture empty, single, crowded, clipped, malformed and restart fixtures. Record a target to the left, right, above and below center. Confirm signs, area scale, `pts` shape and origin using the installed firmware.
- [ ] Add `LimelightObjectDetectionIO` with a timestamped JSON subscriber. Reuse [NeuralDetectionInputs](../src/main/java/frc/robot/vision/cameras/limelight/inputs/NeuralDetectionInputs.java) only for device-specific acquisition where useful. Convert into the common input format before logging. Keep vendor types and JSON out of the manager.
- [ ] Verify the camera timestamp against a visible timed event and the robot log. Record both latency terms and the timestamp origin. Derive one capture time per frame. Detect duplicates before parsing. Reject invalid or unsynchronized time with diagnostics.
- [ ] Measure payload size, NetworkTables bandwidth and parsing time in a dense scene. Consider a compact reader only if measured cost requires it and its identity, time and confidence policies are explicit.

**Acceptance test** — `LimelightObjectDetectionIOTest` decodes known native fixtures and distinguishes empty, invalid and disconnected frames. All objects share one capture time. Duplicates never renew it. A restart with a reused frame index recovers without reusing the old frame. Record a hardware pass separately from fixture tests.

## 3. Configure models and reject invalid detections

[Configuration and filters](object-detection-design.md#configuration-and-rejection-rules)

- [ ] Add `ObjectDetectionConstants` for construction, `ObjectDetectionConfig` per source and `ObjectModelConfig` per model. Separate class mapping from [LimelightPipeline](../src/main/java/frc/robot/vision/cameras/limelight/LimelightPipeline.java).
- [ ] Make `DetectedObjectType` constructible from season definitions and test fixtures. Preserve the name and center-height accessors. Move name lookup into configuration. Provide a compatible logging representation before changing any shared type. Check existing callers for enum-only operations.
- [ ] Validate unique names, consistent type definitions, dimensions, finite thresholds, pipeline selection and calibration at startup. Disable a misconfigured source with one actionable diagnostic. Keep the empty template valid.
- [ ] Add composable `ObjectDetectionFilters` and `DetectionRejectionReason`. Count failures by reason and source. Distinguish absent confidence from zero. Keep failures local to the affected detection.

**Acceptance test** — `ObjectDetectionFiltersTest` maps ID 0 from one model and ID 3 from another to the same type. One bad detection leaves valid siblings intact. Missing confidence obeys the configured policy. An invalid source leaves other cameras usable.

## 4. Project positions and estimate uncertainty

[Geometry, conventions and calculation examples](object-detection-design.md#position-and-uncertainty)

- [ ] Add `ObjectPositionCalculator` and `RayPlanePositionCalculator`. Extract shared `ObjectDetectionMath` helpers. Verify the full camera translation and rotation. Use a fixed mount first and support a timestamped mount provider for a moving mechanism.
- [ ] Validate finite results, positive ray scale, range, robot exclusion zones and near-horizon behavior. Preserve bearings separately when depth is unavailable. Never use zero translation as an error sentinel.
- [ ] Extend `DetectedObjectObservation` with capture time, frame identity, source, detection index, confidence, area, box and estimated position error. Preserve existing getter names and construction paths.
- [ ] Implement `ObjectDetectionUncertainty`. Start with measured input errors or explicitly unknown uncertainty. Enable a threshold only after comparing predictions with measured residuals.
- [ ] Process raw checks, projection, uncertainty and observation checks in that order. Publish all accepted observations atomically, including an empty result when every candidate fails.

**Acceptance test** — `RayPlanePositionCalculatorTest` verifies 0.50 m of height difference and a 30° downward ray give 0.866 m forward from the camera. Test mirrored targets, roll, yaw, translation, near-parallel rays, behind-camera intersections, a missing mount sample and one valid point at the robot origin.

## 5. Deliver the first working detector

[Robot integration and logging](object-detection-design.md#robot-integration-logging-and-replay)

- [ ] Construct the manager once in [Robot](../src/main/java/frc/robot/Robot.java). Use the existing robot mode to select real, simulated or replay IO. Add one update before the existing scheduler call. Expose `getObjectDetector()`. Preserve all existing localization calls and their order.
- [ ] Finish migrating imports and detach the neural path from `Limelight.java`. Stop polling through `updateNeuralDetection()`. Do not construct a second `Limelight` for the same device. Verify unrelated APIs and existing log consumers are unaffected.
- [ ] Add seeded `SimObjectDetectionIO` with field of view, noise, occlusion, dropouts, delay, false positives and disconnection. Simulate raw data so the actual filters and geometry are exercised.
- [ ] Record normalized inputs, timing, source health, accepted positions, rejected counts by reason, uncertainty, dropped frames and processing time. Verify AdvantageKit serialization with both present and absent optional values. Use the same sources and log paths in replay with no hardware access.
- [ ] Run the bench checklist below. Compare matching Limelight Rewind frames, AdvantageKit logs and known target locations. Record results for the tested model, pipeline and calibration.

**Acceptance test** — `ObjectDetectionReplayTest` compares source, frame key, type, timestamp, accepted position and rejection reason over two runs of the same input. A command sees a valid measurement, loses it, recovers after restart and never gets stale data. With zero sources the robot returns an empty list. Review the diff and existing localization outputs for regressions.

**Release point** — The single-camera system is usable here. Nothing in steps 6–8 is required for a command to consume a fresh observation.

## 6. Add optional memory and tracking

[Tracker contract and update math](object-detection-design.md#tracking-and-multiple-cameras)

- [ ] Implement `ObjectTracker`, `TrackedObject`, `ObjectTrackingConfig`, `DefaultObjectTracker` and `ObjectAssociation`. Keep tracking disabled by default. Expose track queries separately from current observations.
- [ ] For moving-robot use, inject read-only timestamped motion through the existing getters. Test history coverage. Skip unalignable measurements. Clear tracks on a discontinuous coordinate change. Keep the core detector operational with no motion input.
- [ ] Start with same-type, distance-gated, one-to-one nearest-neighbor association. Use deterministic ties, distinct IDs, confirmation by distinct hits, expiration, removal and reset. Do not count a repeated frame as evidence.
- [ ] Add alpha-beta smoothing and velocity behind configuration. Compare ID switches, predicted error and lag against the simpler tracker. Guard zero or negative elapsed time.

**Acceptance test** — `DefaultObjectTrackerTest` keeps one ID on a stationary target while the robot drives and turns. Two nearby targets in the same frame remain distinct. A temporary occlusion can retain a track, but never produces a fresh observation. Expiration works even if every camera stops.

## 7. Associate observations across cameras

[Two-camera rules](object-detection-design.md#two-cameras-viewing-one-object)

- [ ] Preserve independent per-source timing, calibration, filters, health and model settings. Process new observations in a common frame and deterministic capture-time order.
- [ ] Associate across cameras within configured time and distance limits. Preserve measurement provenance. Use one update for simultaneous duplicate evidence. Handle late arrivals without rewinding state or creating a duplicate ID.
- [ ] Measure false merges, duplicate tracks and runtime in crowded scenes. Only add uncertainty-weighted fusion or spatial indexing if the logs justify the complexity.

**Acceptance test** — `MultiCameraAssociationTest` produces two observations and one track for one shared target. Two adjacent pieces stay separate. Reversing camera iteration order preserves the result. Disconnecting either source leaves the other available.

## 8. Add game-dependent features independently

[Queries and clusters](object-detection-design.md#queries-and-clusters) · [Apparent size](object-detection-design.md#position-and-uncertainty)

- [ ] **Selection** — Provide type queries, closest to an intake reference, leftmost, rightmost and largest in one view. Support custom predicates and deterministic tie-breaking. Return empty when no object qualifies.
- [ ] **Apparent size** — Add `ApparentSizePositionCalculator` for calibrated views of suitable objects. Validate physical dimensions and box quality. Compare against known distances at the center and edges of the image. Keep ray-plane projection as the floor-object default.
- [ ] **Clustering** — Evaluate the LL4 cluster setting on a separate test pipeline. Represent groups separately. Keep their boxes out of individual ranging, identity tracking and piece counts. Leave pickup strategy to the caller.

**Acceptance test** — `ObjectSelectionTest` checks ties, missing targets and different intake origins. `ApparentSizePositionCalculatorTest` rejects invalid boxes. `ClusterModeTest` ensures a grouped target cannot become one oversized piece or a fabricated object count.

## Bench checklist for the first release

Run the same robot routine with detection disabled and enabled. Keep the hardware setup and other camera streams fixed. Test with the robot disabled on a bench before evaluating motion in a controlled practice area.

| Check | How to measure | Pass condition |
|---|---|---|
| Calibration | Measure target centers at near, middle and far distances, at left, center and right. Repeat at several headings. | Correct signs and scale. Report median and 95th-percentile horizontal error by distance. Compare with the intake's usable capture margin. |
| Freshness | Pair a known visible event with the camera frame and robot log. Repeat at driving speed. | Capture times agree within the measured timing tolerance. Reject frames older than the configured limit. |
| Detection quality | Label held-out empty, crowded, partially hidden and difficult negative scenes. Count misses and false positives by class. | Meet the team's predeclared recall and false-positive targets. Record which conditions cause failures. |
| Fault recovery | Cover the lens, unplug, reconnect, restart, and test a wrong pipeline on the dedicated detector. | Empty frames clear immediately. Silence expires. Invalid sources report a reason. Recovery requires a fresh valid frame. |
| Performance | Measure update time including JSON parsing, 95th and 99th percentiles of total loop time, overruns, dropped frames, log size and network load. | Stay within the available share of the template's 20 ms loop and measured bandwidth budget under the densest expected scene. |
| Replay | Run the same log twice with the recorded config. Compare frame decisions, timestamps, positions, IDs if enabled and rejection counts. | Same decisions and IDs, with positions equal within a documented floating-point tolerance. |
| Isolation | Review the diff and replay identical localization inputs with detection off and on. | Existing pose updates, camera settings and localization results are unchanged. |

Set robot-specific limits before tuning. For a first conservative age budget, reserve the measured position error and control margin from the usable intake tolerance. Divide the remaining distance by the maximum expected relative speed. If the remaining distance is zero or negative, improve the measurement or reduce approach speed before relying on it. Validate the result while turning and account for actuation delay.

## Verification for each implementation PR

- [ ] Run `./gradlew test spotlessJavaCheck build` and add focused JUnit cases under `src/test/java/frc/robot/vision/objectdetection`.
- [ ] Include fixtures and the expected outputs for the behavior changed in this PR. Identify synthetic data and hardware captures separately.
- [ ] Check the diff for unintended changes to existing pose logic or unrelated camera behavior. Keep the default template free of season-specific camera names, models and thresholds.
- [ ] For hardware-dependent steps, record device variant, firmware, model and label versions, pipeline, calibration, log timestamps, observed results and any checks still pending.
