# Height fusion: from the Dirac-comb formula to the Kalman filter

## 1. The original formula (hand sketch)

Z(t) = N(t)/D(t),  N = Σ_i w_i z_i δ(t−t_i),  D = Σ_i w_i δ(t−t_i)   (i over ArUco, WhyCon, baro samples)

Problems:

1. **Weights cancel.** At any instant where only one sample exists, Z = w z / w = z. The weights only act
   if two samples land at *exactly* the same instant, which has probability 0 for independent clocks
   (camera T_c, barometer T_B). Output = newest raw sample, so it saw-tooths by (baro offset + noise) every
   time the source alternates.  (Bench M0: 6.7 cm Z RMSE, 0.77 m/s vz.)
2. **Undefined between samples** (0/0) -> needs a hold, which adds lag v·T.
3. **Issue 2 (nearby, not simultaneous samples)**: fix by replacing δ with a causal kernel
   κ(t)=e^{-t/τ_k}/τ_k:  Z(t)=Σ w_i κ(t−t_i) z_i / Σ w_i κ(t−t_i).
4. **Weights**: for same-time measurements the best linear unbiased weights are w_i = 1/σ_i²,
   giving σ_fused = (Σ 1/σ_i²)^(-1/2).  ArUco 2 cm + WhyCon 5 cm -> 1.86 cm.
5. **A kernel average lags a ramp by v·τ_k**, which is why the sketch shifts old data: z(t) = z' + v·(t−t').

## 2. Issue 1 – latency and "z = z' + v t"

A sample captured at t_s, used at t:  ẑ(t) = z' + v̂τ + ½âτ²,  τ = t − t_s.  Error variance

  σ² = σ_z'² + τ²σ_v² + ¼τ⁴σ_a² + v²σ_τ²

Example (τ=0.3 s, σ_z'=9 cm, σ_v=0.10 m/s, σ_a=0.5 m/s², v=0.3 m/s, σ_τ=50 ms):
81 + 9 + 5 + 2 (cm²) -> 9.9 cm.  Even with a=0 assumed, **the baro noise itself, not the shift, dominates**; and the
unknown delay enters as v·σ_τ.  Rules that follow: (a) v̂ must not come from the same sample being shifted;
(b) the shifted value is correlated with the state it later corrects -> double counting if fed back into a running
average.  Applying the measurement *at its capture time* inside a filter (fixed-lag replay) does the same
compensation exactly, with the right cross-covariances.  Bench M1 (sketch + kernel + z'+vt) reaches
Z 2.4 cm, so the idea is sound for position; it yields no clean vz (0.22 m/s by differencing).

## 3. Kalman filter = optimal version

State [z, vz, b_baro, b_cam2];  camera H=[1,0,0,0];  baro H=[1,0,1,0];  WhyCon H=[1,0,0,1];  vario H=[0,1,0,0].
Process: constant velocity + white acceleration q; biases random walk.  b_baro is the baro offset *and* its
slow (correlated) error: slow error is modelled by the random walk, not by inflating white noise.
Steady state this is an adaptive complementary filter: baro/vario trusted at low frequency after offset
removal, camera trusted for absolute height.

## 4. What the MagisV2 altitude really is (flight/altitudehold.cpp, serial_msp.cpp)

* MSP_ALTITUDE = EstAlt (cm): accel + baro third-order loop (tau = 2 s; 5 s if tilt > 30°) with a history queue
  that already compensates baro delay, then a scalar Kalman smoother (Q=0.01, R=0.5 at 100 Hz ≈ 70 ms lag).
* MSP vario = VelocityZ after a scalar smoother (≈ 30 ms) and `applyDeadband(v, 5 cm/s)`: zero inside ±5 cm/s,
  else |v| reduced by 5 cm/s.  `msp.altitude_packets` undoes the shrink.
* It is relative to where the firmware last zeroed; AltRst / setAltitude can step it -> baro-bias reset logic.
* So the "300 ms baro delay" of v2 is not what this channel looks like: effective lag = transport + smoothing,
  to be MEASURED (`calibration.estimate_lag`).

## 5. Making the onboard altitude reliable – checklist

1. Measure lag (excitation flight, 0.5-1 Hz up/down, ±15 cm) with `estimate_lag`; do not assume.
2. Fit white σ and drift on a *representative* flight (`fit_noise_model`); use ~1.5x margins.
3. Use `msp.altitude_packets(..., lag_s=measured)`; stamp with the same clock as the camera.
4. Feed the vario ('vz') – largest single gain in the bench, especially during camera dropouts.
5. Let the filter re-zero the bias after firmware altitude steps (Config.baro_reset_count).
6. Warm up the barometer before flight; watch NIS / rejection counters as a baro health signal.
7. Validate the whole thing on real logs; the bench's firmware model is a reconstruction from source.
