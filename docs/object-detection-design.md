# Neural object detection design

**Decision** — Keep the original manager architecture. Robot owns one `ObjectDetectionManager`. Commands see `ObjectDetector`. Each camera or simulation supplies `ObjectDetectionIO`. The manager runs one common processing path, and an optional `ObjectTracker` owns persistent identities.

[Implementation plan and acceptance tests](object-detection-implementation.md) · [Current Limelight neural path](../src/main/java/frc/robot/vision/cameras/limelight/Limelight.java#L75) · [Robot loop](../src/main/java/frc/robot/Robot.java#L135)

Start with one dedicated Limelight 4 running a Hailo neural detector. A successful first release gives a command a typed position in meters relative to the robot **at capture time**, a timestamp it can check, and an empty result when the camera loses the target. Zero configured sources is a valid template configuration. Adding another camera should require a source definition. Changing games should require a model, object types, dimensions, calibration and tuning.

**Scope** — Neural detection only. Leave localization, odometry, their camera settings, filters and update order unchanged. No pose measurements flow from detection into localization. No shared pipeline writes. Pickup commands, route planning and game priorities live outside this package.

## Architecture

```mermaid
flowchart TD
    A[Robot] --> B[ObjectDetectionManager]

    B --> C[ObjectDetectionIO]
    C -.-> D[LimelightObjectDetectionIO]
    C -.-> E[SimObjectDetectionIO]
    C -.-> F[Other Camera Implementations]

    D --> G[Limelight 4 + Hailo]

    B --> H[ObjectDetectionFilters]
    B --> I[ObjectDetectionMath]
    B --> J[ObjectDetectionUncertainty]
    B --> K[ObjectTracker]

    H --> L[DetectedObjectObservation]
    I --> L
    J --> L

    L --> K
    K --> M[TrackedObject]

    B -. implements .-> N[ObjectDetector]

    O[Commands and Subsystems] --> N
```

The diagram shows dependencies. The data flows from the camera through the adapter to the manager. The manager selects an `ObjectPositionCalculator` that uses `ObjectDetectionMath`. JSON and compact Limelight results are alternative input formats inside the adapter. Both use the same processing code.

### Target packages

```text
vision/
│
├── objectdetection/
│   │
│   ├── ObjectDetectionManager.java
│   ├── ObjectDetectionConstants.java
│   │
│   ├── interfaces/
│   │   ├── ObjectDetector.java
│   │   ├── ObjectDetectionIO.java
│   │   ├── ObjectPositionCalculator.java
│   │   └── ObjectTracker.java
│   │
│   ├── observations/
│   │   ├── RawObjectDetection.java
│   │   ├── ObjectDetectionFrame.java
│   │   ├── DetectedObjectObservation.java
│   │   ├── TrackedObject.java
│   │   └── BoundingBox.java
│   │
│   ├── configuration/
│   │   ├── DetectedObjectType.java
│   │   ├── ObjectDetectionConfig.java
│   │   ├── ObjectModelConfig.java
│   │   └── ObjectTrackingConfig.java
│   │
│   ├── calculations/
│   │   ├── ObjectDetectionMath.java
│   │   ├── RayPlanePositionCalculator.java
│   │   ├── ApparentSizePositionCalculator.java
│   │   └── ObjectDetectionUncertainty.java
│   │
│   ├── filters/
│   │   ├── ObjectDetectionFilters.java
│   │   └── DetectionRejectionReason.java
│   │
│   ├── tracking/
│   │   ├── DefaultObjectTracker.java
│   │   └── ObjectAssociation.java
│   │
│   └── simulation/
│       └── SimObjectDetectionIO.java
│
└── cameras/
    └── limelight/
        ├── Limelight.java
        ├── LimelightObjectDetectionIO.java
        ├── LimelightPipeline.java
        └── inputs/
            └── NeuralDetectionInputs.java
```

`ObjectDetectionSource` is a private binding in the manager that pairs one IO with its configuration, input buffer, freshness state and latest observations. `ObjectDetectionInputs` belongs to `ObjectDetectionIO`. `CameraPoseProvider` can sit inside `ObjectDetectionConfig`. These are small supporting types. Keep the package structure above and add files as they become useful.

## What exists today

At revision `384fe159` the Java template has a neural acquisition method, a class lookup, a filter hook, trigonometric projection, a list getter and logging. [Robot.periodic()](../src/main/java/frc/robot/Robot.java#L135) never calls that neural method. The source list and class definitions are empty. The migration below makes the template usable without installing a season's model in the base repository.

| Existing Java code | Destination and responsibility |
|---|---|
| [ObjectDetector](../src/main/java/frc/robot/vision/interfaces/ObjectDetector.java) | Keep the existing getter. Move the interface to `objectdetection/interfaces` when updating callers. Only the manager exposes the full API. |
| [Limelight.updateNeuralDetection()](../src/main/java/frc/robot/vision/cameras/limelight/Limelight.java#L75) | Extract neural acquisition into `LimelightObjectDetectionIO`. Move class lookup, filtering and projection into shared processing. Retire the old neural polling path at cutover. |
| [LimelightPipeline](../src/main/java/frc/robot/vision/cameras/limelight/LimelightPipeline.java) | Identify the expected pipeline here. Resolve neural class IDs through the selected model's `ObjectModelConfig`. |
| [DetectedObjectType](../src/main/java/frc/robot/vision/DetectedObjectType.java) and [DetectedObjectObservation](../src/main/java/frc/robot/vision/DetectedObjectObservation.java) | Reuse and migrate these types with their imports and constructors. Maintain one definition of each type throughout. |
| [ObjectDetectionMath](../src/main/java/frc/robot/vision/cameras/limelight/ObjectDetectionMath.java) | Extract device-independent geometry into `objectdetection/calculations`. Preserve behavior for existing callers outside the neural path. |

A package move changes imports. Replacing the empty enum with a value type also changes how a season declares its objects. Migrate existing uses in the same change and document the change for downstream teams. Preserve the getter and its semantics through migration. The existing camera class can keep its limited interface until the new manager is ready. Do not give legacy cameras empty implementations of tracking methods. Preserve unrelated behavior and log compatibility in a regression test before moving any shared declaration.

## Contracts and ownership

The Java below is a design sketch. Fields such as frame status, units and timestamps are part of the contract. Constructors, imports, log adapters and some helper methods are abbreviated.

Start with the observation methods. Add the tracking and selection methods as their implementations land in steps 6 and 8. During migration, the manager can implement the old getter directly. Move the expanded interface to the manager when retiring the camera's neural role.

```java
public interface ObjectDetector {
    List<DetectedObjectObservation> getRobotRelativeObjectTranslations();

    default List<DetectedObjectObservation> getObservations() {
        return getRobotRelativeObjectTranslations();
    }

    List<DetectedObjectObservation> getObservations(DetectedObjectType type);
    boolean hasObject(DetectedObjectType type);
    List<TrackedObject> getTrackedObjects();
    List<TrackedObject> getTrackedObjects(DetectedObjectType type);
    Optional<TrackedObject> getObjectByID(int id);
    Optional<TrackedObject> getClosestObject(DetectedObjectType type);
}
```

`hasObject(type)` checks fresh observations. `getClosestObject(type)` selects a confirmed, unexpired track. When tracking is disabled, track queries return empty results. Commands can always select from `getObservations(type)`. No getter polls a camera, updates a filter or advances track time.

### Three different results

| Data | Meaning | Lifetime |
|---|---|---|
| `RawObjectDetection` in `ObjectDetectionFrame` | One network output with image measurements, source identity and capture time inherited from its frame | One camera exposure |
| `DetectedObjectObservation` | An accepted, typed position, with its original source, time and estimated error | Until that source supplies a replacement, fails or expires |
| `TrackedObject` | An estimate of a physical object, with an ID and measured history | Until expiration, removal or reset |

```java
public interface ObjectDetectionIO {
    String getName();
    void updateInputs(ObjectDetectionInputs inputs);

    @AutoLog
    class ObjectDetectionInputs {
        public boolean connected;
        public String status = "NO_UPDATE";
        public long session;
        public long frameID;
        public int pipelineIndex = -1;
        public long publishMicros;
        public double captureTimeSeconds;
        public double latencySeconds;
        public String timestampOrigin = "UNKNOWN";
        public int[] classIDs = new int[0];
        public double[] yawRadians = new double[0];
        public double[] pitchRadians = new double[0];
        public double[] areaPercentage = new double[0];
        public boolean[] hasConfidence = new boolean[0];
        public double[] confidence = new double[0];
        public boolean[] hasBox = new boolean[0];
        public double[] boxPixels = new double[0];
    }
}

public record BoundingBox(double centerXPixels, double centerYPixels,
                          double widthPixels, double heightPixels) {}

public record RawObjectDetection(int classID, OptionalDouble confidence,
        double yawRadians, double pitchRadians, double areaPercentage,
        Optional<BoundingBox> boundingBox) {}

public record ObjectDetectionFrame(String source, long session, long frameID,
        int pipelineIndex, double captureTimeSeconds, TimestampOrigin timestampOrigin,
        List<RawObjectDetection> detections) {
    public ObjectDetectionFrame {
        detections = List.copyOf(detections);
    }
}
```

```java
public record DetectedObjectObservation(
        DetectedObjectType type, Translation3d robotRelativeObjectTranslation,
        double timestampSeconds, String source, long session, long frameID,
        int detectionIndex, OptionalDouble confidence, double areaPercentage,
        Optional<BoundingBox> boundingBox, OptionalDouble positionStdDevMeters) {}
```

After `Logger.processInputs`, validate all array lengths against `classIDs.length`. Reserve four `boxPixels` entries per detection in center X, center Y, width, height order. The presence flags distinguish absent fields from real zeroes. Map the status to a closed set of states before constructing a frame. Bound payload size and detection count, and report overflow explicitly. A bad input from one camera must leave other sources operational.

An observation's unique key is `(source, session, frameID, detectionIndex)`. Make defensive copies and never publish a mutable input buffer. Keep a bearing available in raw diagnostics if projection fails. A command that needs bearings alone can have a separate typed query later.

## Frame lifecycle

Poll each source once per loop. For a live camera, use the latest atomic publication. Measure skipped frames. Keep all objects in that publication. Never poll or parse the camera again from a getter. The detector and tracker have different rules for retaining information.

| Input | Current observations | Optional memory |
|---|---|---|
| New frame with detections | Replace with accepted results | Update once |
| Valid new frame with zero detections | Clear immediately | Age without refreshing |
| Duplicate or no new frame | Keep only until the freshness limit | Age without refreshing |
| Out-of-order or expired frame | Discard the packet and expire the prior snapshot on its own clock | Age without refreshing |
| Disconnection, invalid data or wrong pipeline | Invalidate affected source | Age without refreshing |
| Camera restart | Reset frame identity and await fresh data | Never reuse pre-restart frame IDs as observations |

```java
public void update() {
    double now = clock.getAsDouble();
    var newMeasurements = new ArrayList<DetectedObjectObservation>();
    for (var source : sources) {
        source.io().updateInputs(source.inputs());
        Logger.processInputs(source.logPath(), source.inputs());
        source.processNewFrame(now, newMeasurements);
        source.expireStaleObservations(now);
    }
    observations = sources.stream().flatMap(s -> s.currentObservations().stream()).toList();
    tracker.ifPresent(t -> t.update(List.copyOf(newMeasurements), now));
    tracks = tracker.map(t -> List.copyOf(t.getTrackedObjects())).orElse(List.of());
    logResults();
}
```

`processNewFrame` applies the table above. For each new valid frame it replaces that source's snapshot with accepted observations and appends those same observations to `newMeasurements` once. This includes replacing the snapshot with an empty list if every detection fails. The tracker ages every cycle, even if the input list is empty. Read the clock once via [TimeUtil](../src/main/java/frc/utils/time/TimeUtil.java), or inject a fake clock in tests.

### Processing one new frame

The manager validates identity, time, pipeline and source health before this step. Resolve the mount once per frame, even for a moving mount. The loop below handles individual targets. Grouped detections take the separate cluster path.

```java
var accepted = new ArrayList<DetectedObjectObservation>();
var mount = mountProvider.getPoseAtTimestamp(frame.captureTimeSeconds());
for (int index = 0; index < frame.detections().size(); index++) {
    var raw = frame.detections().get(index);
    var type = model.classMapping().get(raw.classID());
    if (type == null) {
        reject(index, UNKNOWN_CLASS);
        continue;
    }
    if (rejectIfPresent(index, filters.checkRaw(raw, type))) continue;
    if (mount.isEmpty()) {
        reject(index, MISSING_MOUNT);
        continue;
    }
    var point = calculator.calculatePosition(raw, mount.get(), type);
    if (point.isEmpty()) {
        reject(index, INVALID_GEOMETRY);
        continue;
    }
    var error = uncertainty.estimate(raw, mount.get(), type);
    var observation = observationOf(frame, index, type, point.get(), error);
    if (!rejectIfPresent(index, filters.checkObservation(observation))) {
        accepted.add(observation);
    }
}
current = List.copyOf(accepted);
newMeasurements.addAll(current);
```

### Example with one camera

Illustrative times in seconds with a 100 ms observation lifetime and 350 ms track lifetime. Both limits are measured from capture. The example uses a one-hit confirmation threshold.

| Loop | Camera input | Visible to `getObservations()` | Tracker |
|---|---|---|---|
| 1.020 | Frame 41 captured at 1.000 with a piece | One position at 1.000 | Create ID 7 with one hit |
| 1.040 | Frame 41 again | Same observation at 1.000 | ID 7 still has one hit |
| 1.060 | Valid empty frame 42 | Empty immediately | ID 7 remembered, last seen 1.000 |
| 1.120 | Frame 43 captured at 1.100 with a compatible piece | One position at 1.100 | Match ID 7, second hit |
| 1.220 | Camera silent | Empty | ID 7 remembered, last seen 1.100 |
| 1.460 | Camera still silent | Empty | ID 7 expired |

## Limelight 4 and Hailo

Run inference on the camera. Keep model training, compilation and upload outside the robot program. The Java adapter reads the detector's results over NetworkTables. Keep the Hailo SDK off the roboRIO.

### Model and camera setup

1. Confirm the actual Hailo module in the Limelight UI. The [Limelight downloads](https://docs.limelightvision.io/docs/resources/downloads) include separate Hailo-8 and Hailo-8L models. Use a matching prebuilt detector and labels for a bench test if suitable.
2. For a custom model, follow [Limelight detector training](https://docs.limelightvision.io/docs/docs-limelight/pipeline-neural/training-your-own-detector). Label images and hard negatives, hold out scenes from different venues and lighting, export a TFRecord dataset and select the matching hardware in the [trainer](https://tools.limelightvision.io/neural-network-trainer). Upload the matching HEF and labels. For custom compilation, [Hailo's compatibility guidance](https://github.com/hailo-ai/hailo_model_zoo#readme) pairs 8/8L with Model Zoo 2.x and Dataflow Compiler 3.x. Verify Limelight compatibility before relying on a custom export.
3. Set up a dedicated Neural Detector pipeline with clustering off. Enable JSON and optionally corners. Record camera name, hardware, OS, pipeline ID, model and labels revision, class order, resolution, crop, calibration, mounting transform and enabled outputs together. Verify each class with a known target. An identical pipeline number cannot prove the correct model is loaded.
4. Save an empty scene, a single object, several objects, clipped objects, difficult negatives and a restart. Capture the NetworkTables JSON and matching Rewind footage before finalizing a parser or threshold.

### Wire data and time

The [JSON specification](https://docs.limelightvision.io/docs/docs-limelight/apis/json-results-specification) and [NetworkTables API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api) define different outputs. Start with a single timestamped `json` subscription. Reuse the Jackson parser. Decode only the fields below. The [local helper](../src/main/java/frc/utils/limelight/LimelightHelpers.java#L317) lacks some frame and corner fields and uses primitive defaults. Distinguish absent fields from real zeroes.

| Input | Adapter rule |
|---|---|
| `fidx`, `ts_us`, publication timestamp | Use `fidx` within a source session. A repeated key never advances time. On reconnect, require a newer publication than the cached one. Confirm a restart with camera application time and counter evidence. Drop an isolated older packet. |
| `pID`, `pTYPE`, `v`, `Detector` | Check configured mode and pipeline. A well-formed empty detector frame is valid even when `v=0`. Require evidence of a valid empty result. Malformed JSON, missing required fields or conflicting flags are separate failures. |
| `ts_nt`, `cl`, `tl` | `ts_nt` is server time in microseconds and can be zero. `ts_us` is time since the camera application started. Verify the epoch and event represented before using a timestamp. For a validated publication time use `captureSeconds = publishMicros * 1e-6 - (cl + tl) * 1e-3`. Use a proven capture time directly. Log the chosen origin and reject invalid, stale or implausibly future times. |
| `classID`, `class`, `conf`, `ta` | Require an integral mapped ID. Check the label when supplied. Preserve missing confidence. Normalize area into 0–100 percent once, after verifying the scale with a known box on the installed firmware. |
| `tx_nocross`, `ty_nocross`, `pts` | Use principal-point angles. Normalize to radians, positive left and up. Validate both signs with known targets. Normalize optional corners to pixels at the calibrated resolution with a top-left origin. Check array shape, origin, crop and scale against real frames. |

Health comes from recent publications. A heartbeat can diagnose a stalled detector independently of the camera. The presence of a NetworkTables key cannot prove connection. Use `getAtomic()` on the subscriber so the publication time belongs to the payload. Check the timestamp before parsing duplicate JSON. Do not invent a new capture time at each poll. When the device clock is unavailable, fall back only to an independently verified timestamp from the same publication. With no trustworthy time, keep diagnostics and skip position output. Budget a small, measured clock tolerance for captures received after the robot loop's timestamp was sampled.

A compact `rawdetections` reader is a performance option. Its per-object layout lacks confidence and a frame index. Require the atomic publication identity and a validated timing policy. Enable this adapter only if it meets the same freshness and pipeline checks. Never combine a separately polled `t2d` value with a detection array and assume a common exposure.

## Configuration and rejection rules

| Owner | Configuration |
|---|---|
| `ObjectDetectionConstants` | Factory for real, simulation and replay. Empty list by default. Validate unique names and log paths. |
| `ObjectDetectionConfig` | Per-source pipeline and mode, mount provider, calibration, model, calculator, maximum age, allowed ranges and filter settings |
| `ObjectModelConfig` | Model revision, ordered labels mapped to semantic types, confidence threshold and missing-confidence policy |
| `DetectedObjectType` | Stable game-defined name, center height and optional usable physical dimensions in meters |
| `ObjectTrackingConfig` | Confirmation count, association gate, expiration, speed bound, smoothing gains and cross-camera time tolerance |

The existing `DetectedObjectType` enum is empty. For a configurable template, use an immutable value definition that tests and season code can construct. Reuse the same definition across models. Preserve `getName()` and `getCenterHeightFromFloorMeters()`. Move name lookup into the configured catalog. A type without a known height requires another calculator. Avoid a placeholder game piece in production.

```java
// Example test fixture only. Different class orders resolve to the same type.
var piece = new DetectedObjectType("test-piece", 0.10);
var frontModel = new ObjectModelConfig("front-test", Map.of(0, piece), 0.50, true);
var rearModel = new ObjectModelConfig("rear-test", Map.of(3, piece), 0.50, true);
```

```java
public record ObjectModelConfig(String modelName,
        Map<Integer, DetectedObjectType> classMapping, double minimumConfidence,
        boolean requireConfidence) {
    public ObjectModelConfig {
        classMapping = Map.copyOf(classMapping);
    }
}

public enum DetectionRejectionReason {
    WRONG_PIPELINE, STALE_FRAME, DUPLICATE_FRAME, MALFORMED_FRAME,
    UNKNOWN_CLASS, INVALID_ANGLES, MISSING_CONFIDENCE, LOW_CONFIDENCE,
    SMALL_AREA, CLIPPED_BOX, MISSING_MOUNT, INVALID_GEOMETRY,
    OUT_OF_RANGE, HIGH_UNCERTAINTY
}
```

Compose typed checks that return the first applicable rejection reason. Keep a count by source and reason. An absent box can disable a size calculation while leaving ray-plane projection available.

| Where to check | What to check |
|---|---|
| Before projection | Allowed class, finite angles, confidence policy, area, aspect ratio and clipping |
| After projection | Valid intersection, range, physical size consistency, uncertainty and robot exclusion zones |
| Before updating a track | Type compatibility, age, association distance and plausible displacement |

Keep the raw filters composable. Resolve the type first. Reject individual bad objects without losing valid siblings. If a model requires confidence, reject an unknown score explicitly. Otherwise skip that check for missing values. A valid score of zero is distinct from a missing score. Validate ranges, units and supported combinations at setup, with a diagnostic for each disabled source.

## Position and uncertainty

```java
@FunctionalInterface
public interface CameraPoseProvider {
    Optional<Pose3d> getPoseAtTimestamp(double captureTimeSeconds);
}

public interface ObjectPositionCalculator {
    Optional<Translation3d> calculatePosition(
        RawObjectDetection detection, Pose3d cameraPose, DetectedObjectType type);
}
```

The camera provider supplies the camera mount relative to the robot. A fixed mount returns a constant. A moving mount interpolates existing mechanism readings at capture time. If that history is unavailable, report `MISSING_MOUNT`.

For independent horizontal and vertical image angles from the principal point, use robot axes of forward X, left Y and up Z. Verify the camera's angle convention with off-axis fixtures before enabling the adapter.

```java
// RayPlanePositionCalculator.calculatePosition
var origin = cameraPose.getTranslation();
var ray = new Translation3d(1.0, Math.tan(detection.yawRadians()),
        Math.tan(detection.pitchRadians())).rotateBy(cameraPose.getRotation());
if (Math.abs(ray.getZ()) <= parallelTolerance * ray.getNorm()) {
    return Optional.empty();
}
double scale = (type.getCenterHeightFromFloorMeters() - origin.getZ()) / ray.getZ();
if (!Double.isFinite(scale) || scale <= 0.0) {
    return Optional.empty();
}
return Optional.of(origin.plus(ray.times(scale)));
```

Use `ObjectDetectionMath` for shared ray construction and transformations. Validate finite angles, mounting data and positions. A downwards ray toward a lower target plane has a positive scale. Keep classification confidence separate from projection error. Never substitute a zero translation for a failed projection.

For a first uncertainty estimate, perturb yaw, pitch and mounting height independently by their measured standard deviations and rerun the projection. For each input take half the difference between the two projected positions. Combine their squared horizontal magnitudes and take the square root, assuming independent small errors. If a perturbation crosses the horizon, flag the projection as unreliable. Check estimated error against measured residuals by distance before enabling thresholds.

**Apparent size** — Supply `ApparentSizePositionCalculator` with calibrated intrinsics for the actual crop and a reliable object dimension. For a front-facing width, optical depth is approximately `fxPixels * widthMeters / boxWidthPixels`. Multiply the unnormalized ray with forward component 1 by that depth, rotate and translate. The depth is along the optical axis. Reject clipped, clustered, tiny or orientation-dependent boxes unless their geometry is explicitly modeled. Compare against measured distances and ray-plane estimates. Use one accepted result per detection. Combining two estimates from the same image requires measured error correlation.

## Tracking and multiple cameras

Tracking is optional. For a moving robot, inject read-only functions backed by [existing pose queries](../src/main/java/frc/robot/poseestimator/IPoseEstimator.java). The tracker needs a common coordinate frame, while detection itself only needs a robot-relative camera mount. Keep those two inputs separate.

```java
public interface ObjectTracker {
    void update(List<DetectedObjectObservation> newMeasurements, double nowSeconds);
    List<TrackedObject> getTrackedObjects();
    void removeObject(int id);
    void reset();
}

public record TrackedObject(int id, DetectedObjectType type,
        Translation2d position, Optional<Translation2d> velocity,
        double firstSeenTimestamp, double lastSeenTimestamp, int observationCount,
        OptionalDouble positionStdDevMeters, boolean confirmed) {}
```

### Coordinates and updates

1. Internally keep tracks in field coordinates. Look up robot motion at the observation's capture time. Rotate the robot-relative XY measurement by that heading and add the robot's field translation. Validate time coverage, since a boundary sample can be too old. Skip an unalignable measurement for tracking only. A missing motion provider disables moving-robot tracking.
2. Predict each track to the capture time, then generate same-type candidates within a distance gate. Sort by distance, track ID and detection index. `ObjectAssociation` consumes each track and detection at most once per source frame. Create tentative tracks for unmatched observations.
3. `DefaultObjectTracker` confirms after the configured number of distinct measurement times. Keep position smoothing simple first. Enable alpha-beta velocity estimation only with enough timestamped samples. For elapsed seconds `dt > 0` use the following update, with the residual measured in the common frame.

```java
var predicted = position.plus(velocity.times(dt));
var residual = measurement.minus(predicted);
position = predicted.plus(residual.times(alpha));
velocity = velocity.plus(residual.times(beta / dt));
```

4. Age against `lastSeenTimestamp` on every loop, including silence. Expire before associating after a long gap. Prediction never refreshes a track. Reset tracking on a discontinuity in the reference frame. Keep removal and reset on the management side of the API.
5. At publication, subtract current robot translation and apply inverse heading. Expose `position` in current robot axes and `velocity` as estimated ground velocity expressed in those axes, in meters per second. The last measurement time stays unchanged. Suppress a tracked position if it cannot be converted into current robot coordinates.

### Two cameras viewing one object

Keep all individual observations for debugging. Process new frames in capture-time order, breaking ties by source name. In the common frame, pair same-type observations from different sources within a short, configurable time and distance window. Allow at most one contribution from each source in a group. For overlapping measurements prefer the lower calibrated error, then the newer timestamp and source name. Use a single tracking update per group. Keep the contributing keys in diagnostics. A delayed frame must never move an existing track backward in time or create a second ID for the same hit.

For arrivals spread across robot loops, hold only the tracking inputs in a bounded capture-time queue. Close a group when the configured alignment window elapses, then advance a timestamp marking the latest closed window. Drop later arrivals for closed windows from tracking and count them. This adds a known delay to tracking. Fresh observations remain available immediately.

Without validated time alignment, publish independent observations and skip cross-camera association. Different objects in the same camera frame must remain distinct. Preserve healthy cameras when one fails. Add uncertainty-weighted fusion or spatial indexing only after replay shows a benefit.

## Queries and clusters

Commands depend only on `ObjectDetector`. The choice of query tells the caller whether a target can survive temporary occlusion.

```java
// Fresh camera measurement only
var closestVisible = detector.getObservations(type).stream()
        .min(Comparator.comparingDouble(o ->
                o.robotRelativeObjectTranslation().toTranslation2d().getNorm()));

// A confirmed track may survive occlusion
var remembered = detector.getClosestObject(type);
```

Nearest visible here is measured at capture, so check age before using it on a fast robot. A production selector accepts a robot-relative reference point such as the intake center, a type and a predicate. Use stable ordering on ties. Compare left and right in robot coordinates. Limit largest-image-area queries to comparable camera views.

Limelight's [Cluster Strength setting](https://docs.limelightvision.io/docs/docs-limelight/software-change-log) groups neural targets before filtering. Configure `INDIVIDUAL` or `CLUSTER` per source. Keep cluster data in a separate group query with bearing, area, box and timestamp. Never infer the number or physical size of individual pieces from a cluster. Compare modes on the same scenes before enabling one for a game.

## Robot integration, logging and replay

```java
// Robot owns the manager. Initialize it in the constructor after mount dependencies.
private final ObjectDetectionManager objectDetectionManager;

// Inside Robot()
this.objectDetectionManager = ObjectDetectionConstants.create();

public ObjectDetector getObjectDetector() {
    return objectDetectionManager;
}

// Inside Robot.periodic(), immediately before the existing scheduler call
objectDetectionManager.update();
CommandScheduler.getInstance().run();
```

Keep the existing scheduler call exactly once. Create real, simulated or replay sources at startup. Never construct a second `Limelight` to read the same device because its constructor writes configuration. In simulation, feed timestamped raw frames through the same input contract. Vary field of view, latency, noise, missed detections, occlusion, false positives and disconnection with a fixed seed.

| AdvantageKit path | Values |
|---|---|
| `ObjectDetection/Cameras/<name>` | Inputs, connection, frame age, FPS, accepted and rejected counts, rejection reasons |
| `ObjectDetection/Observations` | Types, robot-relative positions, sources and uncertainty |
| `ObjectDetection/Tracking` | IDs, positions, velocities, confirmation and age |
| `ObjectDetection/Performance` | Loop cost, measurement count and dropped frames |

Use [the existing logger modes](../src/main/java/frc/utils/logger/LoggerFactory.java) and [AdvantageKit's synchronized clock](https://docs.advantagekit.org/theory/deterministic-timestamps/). Use a real elapsed clock only to measure performance. In replay, instantiate the same named sources with no hardware reads and load their logged inputs before the shared processing steps.

**Serialization boundary** — [AdvantageKit's supported types](https://docs.advantagekit.org/data-flow/supported-types/) limit the fields inside logged records. Keep optional values, names and immutable lists in the API. Log `@AutoLog` inputs with scalar status and timing fields plus aligned primitive arrays, presence flags and type identifiers. Validate array lengths before indexing. Log outputs through struct-compatible numeric records or top-level arrays, including a type-name lookup. Do not pass the expanded API records directly to `Logger.recordOutput`. Round-trip a log with real and missing optional data before migrating existing logging calls. Rewind supplies camera video and results for inspection. AdvantageKit supplies the robot inputs for deterministic replay.

## Design references

| Evidence | Decision for this template |
|---|---|
| [6328's central object processing](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/ObjectDetection.java) and [timestamped vision processing](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java#L274) | Keep processing independent of the camera and retain time and source information. Defer dense-scene indexing until measurements justify it. |
| [1678's published Limelight adapter](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/vision/limelight/CombinedLimelightCameraIO.java) | Keep a small hardware adapter. Put reusable geometry behind a calculator so simulation uses the identical implementation. |
| [1690's explanation of temporary memory](https://www.chiefdelphi.com/t/orbit-1690-presents-2024-robot-reveal-doppler/455350/291) | Expire remembered targets and make freshness explicit to autonomous callers. |
| [1323's LL4 object-detection discussion](https://www.chiefdelphi.com/t/1323-2025-tech-binder/500435?page=16) | Start with a dedicated detector, verify physical plausibility and leave path decisions to the game code. |

The first two references are published implementations. The latter two are team reports. Their game-specific behavior and hardware are examples. Validate thresholds and geometry on the actual GreenBlitz robot.
