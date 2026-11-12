# Sensor and input fusion for delayed, real-world swarm control

Research and code audit — 11 November 2026, IST.

## Recommendation

For the six-drone overhead-camera system, the strongest first candidate is an **asynchronous, timestamp-aware Kalman estimator with explicit bias states, complete IMU history, per-measurement uncertainty, delayed corrections, and prediction to the command execution time**. Keep PID plus a corrected disturbance observer as the initial controller. Validate at a 3-second wave period and `real_time_factor=1.0`.

The immediate opportunity is to improve the existing implementation. It already has delayed-measurement replay. It also contains a separate native estimator with useful bias and consistency machinery that the current hybrid path bypasses. Moving directly to a UKF, visual-inertial SLAM, or MPC would not resolve the observed reference-timing failures.

This document reports literature findings, current-code evidence, deterministic audit probes, and a proposed experiment plan. It does not report new flight trials, a measured improvement from a new estimator, or readiness for hardware. Production controller and estimator settings were not changed during this research.

## 1. What the observed failure establishes

The failed manual circle mission at 18:35 IST used a 2-second wave and full-speed GUI execution. The surviving executive log records WAVE start at mission t=26.62 s, a planner hold at t=36.12 s after estimated tracking error reached 0.521 m, and fault landing completion at t=48.32 s. The abort threshold is 0.52 m.

There were 19 `REFERENCE_EXECUTION_TIME_MISMATCH` warning transitions in the 1.45 seconds immediately before the hold. The controller rejects a reference when its execution timestamp differs from its expected execution time by more than 70 ms. Its configured fallback publishes level-hover RC during rejected cycles. This interrupts position/velocity trajectory tracking. Ground-truth tracking degradation also appears in the metrics log, so this was not solely a misleading estimator score.

The earlier diagnosis recorded approximately 169 ms mean capture-to-detection age in that failed run. The earlier successful benchmark used pacing 0.25 and no GUI. Those conditions do not establish full-speed robustness. The exact scheduling bottleneck remains unisolated; image processing, reference generation/delivery, callback scheduling, and host load need separate timing measurements.

A 3-second full-speed manual circle run later completed its requested wave and landed without hard landings. That is a useful baseline observation, not evidence for reliability across operating conditions. The manual folder has since been overwritten by further runs, including a slower line-wave mission. Preserve distinct run folders.

The camera's `render_ms_mean` deserves a naming correction in future instrumentation: the current code computes it using simulated elapsed time from exposure to publication, exactly like publication age. It is **not an independent wall-clock renderer-duration measurement**. Measure wall duration with a monotonic timer in the render worker and timestamp its queueing stages separately.

Evidence: [saved failure diagnosis](/home/luffy/simulation_audit_20261111/manual_run_failure_diagnosis.md), [failed executive log](/home/luffy/.ros/log/python3_40366_1794402322931.log), [failed controller log](/home/luffy/.ros/log/python3_40370_1794402323046.log), [controller timestamp guard](/home/luffy/ros2_integrated/src/swarm_cascaded_controller/swarm_cascaded_controller/core.py:553), [camera publication timing](/home/luffy/ros2_integrated/src/swarm_integration/swarm_integration/v4_rgbd_camera_node.py:324).

## 2. Current fusion architecture and verified limitations

The camera is stationary above the arena and observes markers on multiple moving drones. Its RGB-D processing yields absolute map-frame positions. Each drone contributes simulated acceleration, heading, and altitude telemetry. This is **external position aiding of an inertial estimator**, rather than the usual rigid camera-plus-IMU onboard VIO arrangement.

| Existing path | What it already provides | Important limitation in this configuration |
|---|---|---|
| `hybrid-warmup` / `kalman` adapter | World-frame acceleration prediction, camera corrections, barometer fusion, delayed replay, prediction to control time | Six translational states; no explicit inertial or barometer bias states; several uncertainty/input-history limitations below |
| Native `SwarmFusion` | Eleven states including barometer, secondary-camera, vario, and horizontal accelerometer biases; consistency checks; adaptive trust; event history | v4 constructs it with IMU acceleration and vario disabled. Its core currently does not use vertical acceleration input. It needs an adapter/model extension before it can replace the current IMU-assisted fusion fairly |
| Full DOB | Horizontal disturbance estimate plus vertical thrust compensation | Fixed-delay command buffer; command/state provenance mismatch; heuristic thrust drift |
| Planner/controller interface | Timestamped references, state forecasts, freshness and execution-time checks, safety projection | A timing rejection can switch a moving drone to level-hover RC, and the baseline observer does not receive the final command after safety projection |

The earlier comparison that changed both the native controller and native estimator cannot isolate the estimator's quality. Future experiments must keep the controller constant when comparing filters.

### Code-audit findings

1. **Latest IMU input is reused during catch-up.** `BaselineFusion` stores one acceleration sample per drone. If several prediction steps are due, it applies that newest sample to every missed interval. A delayed correction needs the actual input history covering those intervals.
2. **Camera confidence is not fully used.** The adapter accepts `quality` but does not use it. Horizontal measurement noise is initialized from the first frame's sigma and is not replaced by subsequent per-frame horizontal covariance. Vertical vision sigma is passed through separately.
3. **Barometer uncertainty is discarded in this adapter.** The incoming packet's reported sigma is not retained. The scalar altitude filter uses a hardcoded 0.10 m barometer sigma. A conservative floor may be intentional, but the sensor contract and weighting should be explicit and calibrated.
4. **Out-of-window observations can be assigned the wrong time.** The baseline filters choose the nearest retained history entry without first rejecting observations older than the buffer. Explicitly reject/record expired data, or enlarge a bounded history using measured delay requirements. The native event-based path already has an age rejection policy.
5. **Smoothing changes the measurement's time interpretation.** EMA with alpha 0.85 blends samples from different capture times, then labels the result with the newest timestamp. At a regular 20 Hz rate, its steady constant-velocity lag is about 8.82 ms. This is smaller than the failed run's pipeline delay, but is additional lag and temporal correlation that the observation model currently ignores.
6. **The current hybrid state does not estimate bias.** Its published raw health object sets `baro_bias_m=0`; that is a placeholder, not a measured zero bias. The simulated barometer actually includes random-walk bias.
7. **The simulated IMU is easier than a real raw IMU.** The plant publishes world-frame linear acceleration after gravity/attitude compensation with 0.10 m/s² white noise. Real body-frame accelerometer data needs axis, scale, attitude, gravity, timestamp, and bias handling before that interface is valid.
8. **The DOB's velocity is not an independent raw camera derivative on the active adapter path.** `raw_vision_vel_xy` is not supplied, so the observer uses the fused/predicted velocity passed to the controller. This can be a valid design, but its timing and noise correlations differ from the source comments.
9. **The observer sees a different command than the airframe receives.** Its history uses a nominal acceleration before DOB correction; the main controller subsequently clips acceleration, projects safety constraints, and quantizes RC. Capture the final sent command and model its actuator delay when interpreting residual acceleration.
10. **Vertical compensation includes an assumed drift term.** The thrust observer adds a positive throttle-dependent term even at zero altitude error. It should be treated as a model heuristic to validate, not a measurement-only battery estimate.

Source anchors: [fusion adapter](/home/luffy/ros2_integrated/src/swarm_integration/swarm_integration/baseline_fusion.py:31), [catch-up input](/home/luffy/ros2_integrated/src/swarm_integration/swarm_integration/baseline_fusion.py:74), [baseline replay](/home/luffy/ros2_integrated/src/swarm_cascaded_controller/swarm_cascaded_controller/baseline/state_filter.py:268), [barometer correction](/home/luffy/ros2_integrated/src/swarm_cascaded_controller/swarm_cascaded_controller/baseline/state_filter.py:501), [native bias states](/home/luffy/ros2_integrated/src/swarm_integration/swarm_state_layer/filter_core.py:102), [native v4 configuration](/home/luffy/ros2_integrated/src/swarm_integration/swarm_integration/estimator_node.py:42), [simulated IMU](/home/luffy/ros2_integrated/src/swarm_integration/swarm_integration/v4_plant_node.py:374), [observer command](/home/luffy/ros2_integrated/src/swarm_cascaded_controller/swarm_cascaded_controller/baseline/pid_controller.py:148).

### Reproducible audit probes

These counterexamples characterize code behaviour, not flight performance or the unique cause of the manual failure.

| Probe | Verified result | Interpretation |
|---|---|---|
| 100 ms prediction gap: four zero-acceleration intervals followed by one 20 ms interval at 4 m/s² | Adapter velocity increment 0.40 m/s versus chronological-input increment 0.08 m/s | Retaining just the latest input can corrupt catch-up prediction |
| Barometer reports sigma 0.01 m versus 0.50 m | Identical estimated height and covariance | Reported barometer uncertainty does not affect this path |
| New horizontal camera sigma changes from 0.001 m to 0.50 m, with lower quality | Identical horizontal estimate and covariance | Per-frame horizontal confidence is not incorporated |
| Observation at t=0.5 s arrives when now=3 s and oldest retained history is t=1.8 s | It changes a 3.00 m current estimate to approximately 2.458 m | Old observations can be fused at a retained endpoint instead of their actual capture time |
| Thrust observer receives zero altitude error for 30 seconds | Its thrust multiplier rises to 1.0495 | The positive drift heuristic produces a 4.95% command increase without measured altitude error; closed-loop feedback may counteract it |
| EMA alpha 0.85 at 20 Hz | Analytical steady constant-velocity delay 8.82 ms | Smoothing does not come without temporal effects |

[Probe source](/home/luffy/simulation_audit_20261111/fusion_research/audit_probes.py), [measured probe outputs](/home/luffy/simulation_audit_20261111/fusion_research/audit_probe_results.json), [audited source hashes](/home/luffy/simulation_audit_20261111/fusion_research/source_sha256.json).

## 3. What each input should contribute

| Input | Appropriate role | Required information / real-environment concern |
|---|---|---|
| RGB-D marker position | Absolute position update at exposure time | Map transform, marker-to-body offset, depth uncertainty, pixel residuals, occlusion/identity checks, capture clock |
| RGB-only marker observation | Metric pose if marker geometry and camera calibration resolve it; otherwise image/bearing measurement | Avoid inventing depth from an unobservable monocular measurement; pose ambiguities and range-dependent uncertainty matter |
| Raw accelerometer and gyro | High-rate inertial propagation with estimated sensor biases | Actual sample stamps, SI units, body axes, gravity convention, mounting transform, vibration, saturation, temperature drift |
| Already compensated world acceleration | Translational prediction input | Attitude estimator provenance and uncertainty; do not remove gravity twice |
| Raw pressure / independently derived altitude | Height observation with an offset/drift model | Airflow and rotor pressure effects, pressure reference, source covariance |
| MSP altitude / vario or onboard odometry | A firmware-derived estimate | Verify firmware processing and dependencies before treating it as independent of the raw IMU |
| Sent RC / thrust command | Actuator-model input and command-history record | Command transmission/acknowledgement times, mappings, limits, motor lag; a command is not a measurement of actual acceleration |
| Optional downward range sensor | Additional local height reference | Ground geometry, tilt, range limits and occlusion; measured distance is not always vertical height |

The local [MSP adapter](/home/luffy/ros2_integrated/src/swarm_integration/swarm_state_layer/msp.py:1) explicitly identifies MSP altitude as a firmware estimate and reconstructs sample time from receive time minus an assumed lag. The currently running ROS fusion node is a simulated-sensor adapter; it does not demonstrate a verified raw-IMU hardware transport.

Avoid counting the same information twice. For example, onboard altitude/vario may already contain IMU information; feeding those and the same raw IMU as independent observations can make covariance too optimistic. The upstream `robot_localization` configuration guide documents the analogous duplicate-information issue [S5]. Correlated camera pose/depth outputs and shared camera calibration across drones also need explicit treatment.

For overhead sensing, retain a world-to-camera calibration and a marker-to-body transform for each drone. A camera mounted in the room and an IMU mounted on a drone do not have one constant camera-to-IMU transform. Standard onboard VIO/Kalibr camera-IMU workflows assume a common moving sensor platform [S10], [S17]; applying them unchanged to this geometry is inappropriate.

## 4. First estimator candidate

### A. Translational bias-aware KF for the existing simulated input contract

A practical initial state is `x = [p(3), v(3), b_a(3), b_h]`: position, velocity, acceleration-input bias and barometer offset. With world-frame gravity-compensated acceleration:

```text
p_next = p + v*dt + 0.5*(a_measured - b_a)*dt²
v_next = v + (a_measured - b_a)*dt
b_a_next = b_a + bias_process_noise
b_h_next = b_h + height_bias_process_noise

camera position = p + camera_noise
barometer height = p_z + b_h + altitude_noise
```

This is a proposed model, not an implemented or tuned filter. It needs a consistent absolute height reference to separate barometer offset from real height. When that reference disappears, bias/height uncertainty must grow; extra states cannot make unobservable quantities identifiable. For raw body-frame IMUs, a world-frame bias model is only an approximation.

Reuse the native estimator's event-history, bias and rejection ideas where appropriate. Do not simply switch to `native` and claim an improvement: its current v4 IMU inputs are disabled, it lacks vertical acceleration propagation, and its assumptions differ from the hybrid path.

### B. ESKF for actual body-frame inertial data

If timestamped raw gyro/accelerometer data and usable attitude calibration are available, an error-state EKF is the stronger long-term architecture. Use nominal position, velocity, orientation and inertial biases, with a 15-dimensional inertial error state plus a barometer-offset state. Propagate using `a_world = R_world_body * (specific_force - accel_bias) + gravity_world`; camera and altitude observations correct that inertial estimate. The orientation perturbation and reset must be handled consistently [S3].

PX4's estimator is an established example of bias estimation, delayed sensor fusion and forward inertial prediction [S1]. This is an architectural reference, not evidence that Pluto firmware can run PX4 or accept its estimator outputs unchanged.

### C. Event-time fusion and prediction

Keep timestamped IMU inputs, measurements, posterior snapshots and command history. On a delayed observation:

1. Validate identity, finite values, calibration version, covariance and clock bounds.
2. Locate the state at its capture time; split/interpolate a prediction interval as needed.
3. Apply the observation there and replay **all subsequent measurements and inputs** chronologically.
4. Produce a current-time estimate, then a separate forecast at the intended actuator execution time.
5. Reject data outside retained history with a diagnostic counter. Do not silently relabel its capture time.

The history duration should cover measured latency tails plus a margin while keeping replay cost bounded. `robot_localization` implements the same general restore-and-reprocess pattern for lagged data [S4]. Check whether its motion model, bias representation and interface fit before treating the package as a replacement.

Assign ownership of prediction once. The existing estimator publishes forecasts stamped at control time. A controller must not propagate those same states to that time a second time.

### D. Covariance and robust measurements

Use each observation's covariance, including transformed camera/depth geometry and a calibrated uncertainty floor. Retain full XYZ covariance when relevant; splitting into independent XY/Z blocks ignores correlations introduced by projection and calibration.

Use the **unclipped** innovation and innovation covariance for consistency statistics, e.g. `NIS = residualᵀ S⁻¹ residual`. Select gates for the measurement dimension and intended false-rejection rate, log every rejection, and handle reacquisition separately. Hard clipping an innovation is not equivalent to detecting an outlier. Robust weighting can be useful, but a large residual may represent actual motion or clock error rather than a bad camera.

For small zero-mean timestamp jitter, a first-order position-observation covariance contribution is `R_time ≈ v vᵀ σ_time²`. This is a local approximation, not compensation for a persistent clock offset or burst delay. Estimate/synchronize the clock separately, and use capture-time replay for actual transport delay.

Calibrate Q/R using sensor recordings and innovation consistency. IMU stationary noise characterization, including Allan-deviation methods, is documented by Kalibr [S9]. Validate under motor vibration and temperature changes as well; static noise alone is an optimistic model.

## 5. Other techniques: benefit, cost and suitability

| Technique | What it can address | Main conditions / limitations | Recommendation here |
|---|---|---|---|
| Lightweight complementary / alpha-beta estimator | Low compute cost, simple short-term smoothing | Limited covariance/bias treatment; smoothing adds delay | Retain as a measured fallback or baseline, not an automatic accuracy upgrade |
| Bias-aware KF / ESKF with delayed updates | Drift, asynchronous sensors, changing measurement confidence | Correct sensor contracts, clocks and observable references | **First implementation candidate** |
| UKF | Nonlinear propagation without analytic Jacobians | More nonlinear evaluations; quaternion handling still matters; timestamps remain essential | Compare only if linearization is a measured limitation [S4] |
| Fixed-lag factor-graph smoother | Repeated optimization of recent poses, biases and asynchronous observations | Window marginalization, delayed output and bounded solver cost | Strong research candidate after a correct KF baseline; GTSAM supplies fixed-lag machinery [S11] |
| Moving-horizon estimation | Explicit bounds, robust costs and joint parameter/state fitting | Arrival cost, observability, tuning, variable solve time and failure handling | Run asynchronously with a fast predictor; acados has official MHE examples, not a ready-made drone fusion solution [S12] |
| Timestamp-correct DOB or ESO/ADRC | Residual force/model mismatch compensation | Correct input/state alignment; noise, bandwidth, bias and actuator effects can be confounded | Fix and evaluate one observer at a time; DOB/ADRC are related disturbance-compensation families [S13] |
| INDI | Sensor-based rejection of changing disturbances and model mismatch | Synchronized acceleration/control filtering, actuator effectiveness and fast reliable feedback | Promising if hardware exposes the required signals/control authority; not a drop-in offboard RC option [S14] |
| Calibrated feedforward with actuator/drag model | Predictable motor/attitude lag and aerodynamic tracking errors | Identified mappings and actuator limits; existing centripetal feedforward is already present | Test before assuming a persistent outward offset is solely wind or sensor bias [S15] |
| NMPC with delay/actuator states and disturbance estimate | Predictive constraint handling and coupled motion | Measured model, feasible references, solver deadlines and fallback | Later comparison. Published agile-flight comparisons show tradeoffs in compute and convergence, not universal superiority [S16] |
| Onboard VIO / MSCKF | Local navigation during external-camera loss | Camera and IMU must be on the drone, with calibration and sufficient compute | Conditional hardware option; OpenVINS documents that sensor arrangement and temporal calibration [S10] |

Do not transfer published error-reduction percentages from other airframes to this system. A 0.6 m orbit at approximately 0.39 m/s is a different operating regime from high-speed drone-racing experiments. The relative benefit of aerodynamic feedforward, INDI and NMPC needs measurement here.

### Correcting the current observer design

Record the final safety-limited, quantized command, its send/acknowledgement times and expected actuator response. Compare it with a bias-corrected state or acceleration estimate at the corresponding physical time. A fixed 80 ms shift is not appropriate for every predicted-state horizon and transport condition. Inputs and feedback need compatible delays; the INDI literature explicitly treats filtering alignment [S14].

Replace or justify the thrust observer's positive drift heuristic using measured response. A bounded thrust-scale estimator can be considered if attitude, vertical acceleration and command calibration make it observable. Barometer drift, IMU bias and thrust loss should not all be assigned to one adaptive number. Preserve conservative limits and inspect whether observers continue integrating when commands are clipped or replaced.

## 6. Real-environment requirements

- **Clock contract:** distinguish capture time, arrival time and processing duration. Map each device clock into one estimator clock and account for drift. A configured transport delay does not correct a wrong capture timestamp. PX4's external-vision integration guide makes this distinction explicit [S2].
- **IMU calibration:** verify units, axis handedness, gravity sign, body-to-map attitude convention, scale and sample rate. Rotation uncertainty can leak gravity into horizontal acceleration. The simulated world-frame signal does not exercise that problem.
- **Height reference:** pressure changes, propeller airflow and sensor temperature can shift altitude estimates. Maintain a barometer-offset state against a validated visual/range reference. Confirm whether the real channel is raw pressure, raw barometric altitude or firmware-fused altitude.
- **Camera robustness:** test exposure/motion blur, depth holes, changing lighting, partial marker visibility, tag identity errors and camera vibration. Camera calibration uncertainty is partly shared across all drones; six independent covariances do not fully describe that common uncertainty.
- **Missing data:** short losses can use inertial prediction with growing uncertainty; longer losses need explicit degradation and vehicle-specific recovery/landing policy. Prediction cannot create missing absolute information indefinitely.
- **Hardware placement:** keep fast attitude/rate stabilization and local communication-loss protection onboard. The offboard planner should not be required to meet every motor-level deadline. Verify Pluto's actual telemetry rates, timestamps and command semantics before selecting a hardware estimator/controller.

## 7. Timing architecture is part of the solution

Provide a short, timestamped trajectory horizon or polynomial segment, rather than relying exclusively on one latest reference point. The controller can evaluate a valid reference at execution time despite a small scheduling gap. Horizon length and expiry must be designed around measured delays, safety coordination and reachable motion; a long stale plan is not a substitute for active supervision.

Separate critical estimation/control callbacks from rendering, overlays, log formatting and planning optimization. Profile the existing processes first. Moving critical work to compiled code and carefully assigned callback groups may help; adding threads alone is not a deadline guarantee. ROS executor documentation describes queueing and scheduling limitations [S7], while ROS real-time guidance emphasizes avoiding unbounded work in deadline paths [S8].

Choose QoS per channel. Bounded queues and fresh-frame preference can make sense for camera images, while IMU integration needs sequence-aware history and gap detection. Reliable delivery can introduce retries; best-effort can lose data. Match endpoints and measure both age and loss instead of applying one policy to every stream. QoS deadline events are diagnostics rather than an automatic real-time scheduler [S6].

If a reference expires, use a deliberately designed braking/hold transition driven by the available state estimate and uncertainty. The current instantaneous level-hover fallback is not equivalent to maintaining position during an orbit. Recovery and controller handoff also need consistent thrust trim; otherwise a completed wave can still end in a hard landing.

For simulation, log both requested and **achieved** real-time factor. The plant drops accumulated catch-up time after host stalls, so a launch argument of 1.0 does not prove continuous wall-time execution. Keep nominal sensor latency separate from extra rendering/queueing delay. Never qualify real-time performance using a slowed simulator or by excluding failed trials.

## 8. Experiment plan and acceptance evidence

No long simulation campaign was started for this research. The following is the proposed validation sequence.

### Controlled baseline

Use rotating circle, N=6, radius=0.6 m, amplitude=0.2 m, wave period=3 s, orbit approximately 0.65 rad/s and a 20 s requested wave. Fix original PID gains, full DOB and existing hybrid fusion initially. Use `real_time_factor=1.0`; record the viewer setting. Do not use the later 4-second line mission as a performance baseline for this task.

Record raw timestamped acceleration/gyro when available, camera detections and confidence, altitude provenance/covariance, state estimates, innovations, sent commands, acknowledgements, references, plant timing and mission events. Use ground truth only in offline simulation metrics. Raw camera-only error and fused estimation error must be reported separately; the historical field named `visual_rms_cm` actually describes fused estimation error.

### Isolate changes

| Stage | Change | Keep fixed |
|---|---|---|
| A | Add timing instrumentation and separate wall/simulation clocks | Controller, filter equations, noise and thresholds |
| B | Correct reference buffering/expiry and input-history handling | Gains, sensor noise, observer tuning |
| C | Respect per-frame covariance, confidence and replay-window bounds | Plant and mission; compare rejection and consistency as well as RMS |
| D | Add calibrated bias estimation and raw-sensor contract | Same replay data and controller |
| E | Correct DOB input/state timing and compare against DOB disabled | Same estimator and references |
| F | Compare actuator feedforward or INDI/MHE/NMPC candidates | Identical operating cases and explicit compute budgets |
| G | Tune gains after timing/fusion changes are stable | Full-speed target, fixed scoring and safety criteria |

First use offline timestamped replay to compare estimator variants on the **same measurements**. This isolates estimation changes but cannot establish closed-loop control improvement. Follow it with closed-loop simulations, then recorded real-sensor replay and appropriate hardware-in-the-loop checks.

### Stress matrix

Use multiple independent seeds and repeated paired runs. Include constant latency, variable latency, burst stalls, reordered/duplicate observations, missing IMU samples, camera occlusions, barometer steps/drift, inertial bias/vibration, frame/calibration errors, actuator mismatch, wind/gusts and contact/landing transitions. Test both the current hardware load and controlled additional CPU/render/network load. Inject faults at the sensor/transport interface with capture times preserved; do not selectively remove difficult samples from scoring.

### Measurements and proposed gates

Report capture-to-output age and computation duration separately, including p50/p95/p99/max; reference execution-time offset with its sign; estimator input-history coverage; time spent in fallback; achieved real-time factor and paused/dropped simulation time; covariance/NIS/NEES where ground truth is available; raw visual error; fused position/velocity error; tracking RMS and peak/radial/tangential errors; completion fraction, separation, actuator limiting and all landing impacts.

Successful trials should complete the requested mission without hard landings or separation breaches, provide sufficient sample coverage, and improve tracking without hiding uncertainty or excessive rejection. Set timing/prediction-expiry budgets from the measured vehicle and communication limits before the comparison. A low mean compute time or one successful mission is insufficient evidence for real-time reliability. Keep full failed-trial records and report score distributions with uncertainty rather than only the best seed.

## 9. Prioritized outcome

1. Implement timestamped input history and bounded delayed replay correctly; instrument the reference/command timeline.
2. Make sensor confidence meaningful and reuse validated native bias/consistency ideas in the active IMU-assisted path.
3. Match the observer to final sent commands and actual state timestamps; validate thrust adaptation assumptions.
4. Add the body-frame inertial and telemetry contracts needed for real sensors. Use an ESKF if those inputs support it.
5. Evaluate heavier estimation/control alternatives only against that corrected full-speed baseline.

This is a ranked research recommendation. The benefit of each proposed change remains an experiment to perform; no numerical improvement is claimed from the literature or audit probes.

## Primary sources

Sources inspected on 11 November 2026. ROS pages blocked direct automated access, so their official Humble documentation source was read instead. Current upstream documentation is an architectural reference; it is not a guarantee that every feature is available in this installed workspace or on Pluto firmware.

- **S1:** [PX4 — Navigation filter EKF2](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf): delayed fusion, inertial propagation, sensor and bias states.
- **S2:** [PX4 — External position estimation](https://docs.px4.io/main/en/ros/external_position_estimation): capture-time/clock alignment and external-vision sensor offsets.
- **S3:** [Joan Solà — Quaternion kinematics for the error-state Kalman filter](https://arxiv.org/abs/1711.02508), 2017: inertial ESKF formulation.
- **S4:** [robot_localization — State estimation nodes, upstream source](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/rolling-devel/doc/state_estimation_nodes.rst): lagged-data reprocessing, history, rejection settings and EKF/UKF alternatives.
- **S5:** [robot_localization — Configuration guide](https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst): duplicate information in fused inputs.
- **S6:** [ROS 2 Humble — QoS, official source](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst): reliability, queue depth, lifespan and deadlines.
- **S7:** [ROS 2 Humble — Executors, official source](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Intermediate/About-Executors.rst): callback groups, scheduling and queueing limitations.
- **S8:** [ROS 2 Humble — Real-time programming, official source](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Tutorials/Demos/Real-Time-Programming.rst): deadline-path design.
- **S9:** [Kalibr — IMU noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model): noise density, bias drift and Allan-deviation calibration.
- **S10:** [OpenVINS — Sensor calibration](https://docs.openvins.com/gs-calibration.html): inertial biases, camera/IMU calibration and timing sensitivity.
- **S11:** [GTSAM — IncrementalFixedLagSmoother](https://gtsam.org/doxygen/a06295.html): timestamped variables and fixed-window incremental inference.
- **S12:** [acados — Official MHE example](https://github.com/acados/acados/blob/main/examples/acados_python/pendulum_on_cart/mhe/closed_loop_mhe_ocp.py): practical MHE/optimal-control example; not a six-drone timing benchmark.
- **S13:** [Chen, Yang, Guo and Li — Disturbance-observer-based control and related methods: an overview](https://repository.lboro.ac.uk/articles/journal_contribution/Disturbance_observer-based_control_and_related_methods_an_overview/9225230), IEEE TIE, 2016: disturbance-compensation families and integration with feedback control.
- **S14:** [Smeur, de Croon and Chu — Gust disturbance alleviation with INDI](https://pure.tudelft.nl/ws/files/9188911/Gust_Disturbance_Alleviation_with_Incremental_Nonlinear_DynamicaInversion.pdf), IROS 2016: sensor-based outer-loop disturbance rejection and matched filtering delays.
- **S15:** [Faessler, Franchi and Scaramuzza — Differential flatness with rotor drag](https://arxiv.org/abs/1712.02402), RA-L 2018: aerodynamic feedforward for trajectory tracking.
- **S16:** [Sun et al. — Comparative study of NMPC and differential-flatness-based control](https://rpg.ifi.uzh.ch/docs/Arxiv21_MPC_Sun.pdf), T-RO 2022: real-world comparisons, actuator/drag effects, computation and latency tradeoffs.
- **S17:** [Kalibr — Official toolbox](https://github.com/ethz-asl/kalibr): camera-system and spatial/temporal inertial calibration capabilities.

[S1]: https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf
[S2]: https://docs.px4.io/main/en/ros/external_position_estimation
[S3]: https://arxiv.org/abs/1711.02508
[S4]: https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/rolling-devel/doc/state_estimation_nodes.rst
[S5]: https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst
[S6]: https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst
[S7]: https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Intermediate/About-Executors.rst
[S8]: https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Tutorials/Demos/Real-Time-Programming.rst
[S9]: https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model
[S10]: https://docs.openvins.com/gs-calibration.html
[S11]: https://gtsam.org/doxygen/a06295.html
[S12]: https://github.com/acados/acados/blob/main/examples/acados_python/pendulum_on_cart/mhe/closed_loop_mhe_ocp.py
[S13]: https://repository.lboro.ac.uk/articles/journal_contribution/Disturbance_observer-based_control_and_related_methods_an_overview/9225230
[S14]: https://pure.tudelft.nl/ws/files/9188911/Gust_Disturbance_Alleviation_with_Incremental_Nonlinear_DynamicaInversion.pdf
[S15]: https://arxiv.org/abs/1712.02402
[S16]: https://rpg.ifi.uzh.ch/docs/Arxiv21_MPC_Sun.pdf
[S17]: https://github.com/ethz-asl/kalibr
