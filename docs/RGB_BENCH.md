# RGB estimator benchmark (2026-11-16 03:13)

Synthetic sensor streams (pixel-level marker projection through the real solvePnP code path, barometer and latency models). Seeds per cell: 2. Errors in cm; sigma = mean reported 1-sigma; NEES = mean (error/sigma)^2 per axis (1.0 = honest, >1 over-confident, <1 conservative). Errors are scored from 2 s after a drone's first estimate, while airborne (z > 5 cm).

## nominal - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.41 / 0.82 / 2.9 | 0.50 / 1.02 / 4.2 | 3.14 / 6.09 / 13.1 | +0.87 | 1.3, 1.3, 4.2 | 0.08, 0.10, 0.56 | 1.8, 1.9, 7.2 | 0.26 | 100% | 0.57 |
| existing estimator, mono input | 1.59 / 3.08 / 11.7 | 1.76 / 3.17 / 14.6 | 12.28 / 17.01 / 28.4 | +11.80 | 1.9, 1.9, 3.1 | 0.54, 0.57, 17.49 | 2.9, 3.3, 8.5 | 0.40 | 98% | 0.33 |
| existing estimator, mono input, age gates widened | 1.59 / 3.08 / 11.7 | 1.76 / 3.17 / 14.6 | 12.28 / 17.01 / 28.4 | +11.80 | 1.9, 1.9, 3.1 | 0.54, 0.57, 17.49 | 2.9, 3.3, 8.5 | 0.40 | 100% | 0.33 |
| existing estimator, depth camera (reference) | 0.21 / 0.41 / 2.3 | 0.22 / 0.42 / 2.2 | 2.13 / 4.08 / 8.0 | -0.04 | 1.1, 1.1, 2.5 | 0.04, 0.04, 0.75 | 1.5, 1.5, 7.2 | 0.20 | 98% | 0.40 |

## miscalibrated_camera - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.96 / 2.00 / 5.3 | 5.81 / 7.49 / 12.2 | 3.49 / 6.51 / 11.7 | +1.14 | 1.3, 1.3, 4.2 | 0.44, 19.55, 0.70 | 1.8, 1.9, 7.2 | 0.26 | 100% | 0.58 |
| existing estimator, mono input | 2.34 / 4.84 / 14.6 | 6.21 / 10.17 / 24.0 | 13.06 / 17.64 / 29.1 | +12.66 | 1.9, 1.9, 3.0 | 1.16, 11.02, 20.20 | 2.9, 3.1, 8.1 | 0.39 | 98% | 0.31 |
| existing estimator, mono input, age gates widened | 2.34 / 4.84 / 14.6 | 6.21 / 10.17 / 24.0 | 13.06 / 17.64 / 29.1 | +12.66 | 1.9, 1.9, 3.0 | 1.16, 11.02, 20.20 | 2.9, 3.1, 8.1 | 0.39 | 100% | 0.34 |
| existing estimator, depth camera (reference) | 1.01 / 2.23 / 3.9 | 5.80 / 7.96 / 10.8 | 2.57 / 4.92 / 9.7 | +1.34 | 1.1, 1.1, 2.5 | 0.91, 29.67, 1.12 | 1.5, 1.5, 7.2 | 0.20 | 98% | 0.36 |

## baro_drift_noise - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.67 / 1.34 / 5.9 | 0.76 / 1.42 / 7.4 | 5.71 / 10.72 / 18.9 | +3.52 | 1.3, 1.4, 4.9 | 0.18, 0.19, 1.39 | 1.9, 2.1, 9.1 | 0.32 | 100% | 0.58 |
| existing estimator, mono input | 1.59 / 3.08 / 11.7 | 1.76 / 3.17 / 14.6 | 12.57 / 17.80 / 28.0 | +11.96 | 1.9, 1.9, 3.5 | 0.54, 0.57, 15.37 | 2.9, 3.3, 9.6 | 0.44 | 98% | 0.35 |
| existing estimator, mono input, age gates widened | 1.59 / 3.08 / 11.7 | 1.76 / 3.17 / 14.6 | 12.57 / 17.80 / 28.0 | +11.96 | 1.9, 1.9, 3.5 | 0.54, 0.57, 15.37 | 2.9, 3.3, 9.6 | 0.44 | 100% | 0.41 |
| existing estimator, depth camera (reference) | 0.21 / 0.41 / 2.3 | 0.22 / 0.42 / 2.2 | 2.37 / 4.56 / 9.8 | +0.07 | 1.1, 1.1, 2.6 | 0.04, 0.04, 0.83 | 1.5, 1.5, 7.6 | 0.28 | 98% | 0.37 |

## baro_jump_and_dropout - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.41 / 0.85 / 2.9 | 0.51 / 1.05 / 4.2 | 3.29 / 6.37 / 18.0 | +0.91 | 1.3, 1.4, 4.5 | 0.08, 0.10, 0.54 | 1.8, 1.9, 7.5 | 0.28 | 100% | 0.76 |
| existing estimator, mono input | 1.59 / 3.08 / 11.7 | 1.76 / 3.17 / 14.6 | 12.35 / 17.40 / 28.4 | +11.81 | 1.9, 1.9, 3.4 | 0.54, 0.57, 15.63 | 2.9, 3.3, 8.9 | 0.40 | 98% | 0.55 |
| existing estimator, mono input, age gates widened | 1.59 / 3.08 / 11.7 | 1.76 / 3.17 / 14.6 | 12.35 / 17.40 / 28.4 | +11.81 | 1.9, 1.9, 3.4 | 0.54, 0.57, 15.63 | 2.9, 3.3, 8.9 | 0.40 | 100% | 0.62 |
| existing estimator, depth camera (reference) | 0.21 / 0.41 / 2.3 | 0.22 / 0.42 / 2.2 | 2.19 / 4.21 / 11.0 | -0.05 | 1.1, 1.1, 2.6 | 0.04, 0.04, 0.73 | 1.5, 1.5, 7.4 | 0.27 | 98% | 0.39 |

## camera_noise_latency - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.60 / 1.12 / 7.1 | 0.68 / 1.25 / 7.0 | 4.00 / 7.48 / 13.4 | +2.33 | 1.9, 1.9, 5.2 | 0.09, 0.10, 0.55 | 2.3, 2.5, 7.3 | 0.25 | 99% | 0.67 |
| existing estimator, mono input | 2.79 / 5.48 / 18.7 | 3.08 / 6.23 / 24.1 | 20.97 / 25.97 / 40.4 | +20.61 | 4.1, 4.1, 3.9 | 0.44, 0.46, 28.75 | 4.8, 5.1, 8.1 | 0.51 | 24% | 0.38 |
| existing estimator, mono input, age gates widened | 2.79 / 5.48 / 18.7 | 3.08 / 6.23 / 24.1 | 21.03 / 25.98 / 41.1 | +20.67 | 4.1, 4.1, 3.9 | 0.44, 0.46, 29.24 | 4.8, 5.1, 8.1 | 0.51 | 100% | 0.59 |
| existing estimator, depth camera (reference) | 0.70 / 1.38 / 5.1 | 0.72 / 1.43 / 4.6 | 2.27 / 4.39 / 7.7 | -0.02 | 1.9, 1.9, 3.0 | 0.14, 0.14, 0.59 | 2.9, 3.0, 7.7 | 0.20 | 24% | 0.36 |

## marker_loss - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.62 / 0.76 / 14.2 | 0.78 / 1.04 / 14.5 | 2.78 / 5.47 / 10.6 | +0.92 | 1.5, 1.5, 4.2 | 0.06, 0.08, 0.44 | 1.9, 2.1, 7.1 | 0.25 | 98% | 0.64 |
| existing estimator, mono input | 1.62 / 3.16 / 11.7 | 1.84 / 3.48 / 14.6 | 12.33 / 16.93 / 28.7 | +11.85 | 2.2, 2.2, 3.2 | 0.53, 0.56, 16.82 | 3.0, 3.3, 8.5 | 0.38 | 96% | 0.74 |
| existing estimator, mono input, age gates widened | 1.62 / 3.16 / 11.7 | 1.84 / 3.48 / 14.6 | 12.33 / 16.93 / 28.7 | +11.85 | 2.2, 2.2, 3.2 | 0.53, 0.56, 16.82 | 3.0, 3.3, 8.5 | 0.38 | 98% | 0.46 |
| existing estimator, depth camera (reference) | 0.61 / 0.45 / 15.7 | 0.56 / 0.44 / 12.0 | 2.10 / 4.04 / 7.3 | -0.00 | 1.4, 1.4, 2.5 | 0.04, 0.04, 0.72 | 1.6, 1.7, 7.2 | 0.24 | 96% | 0.41 |

## aggressive_wave - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.46 / 0.93 / 2.9 | 0.54 / 1.07 / 4.2 | 4.52 / 8.89 / 17.0 | +0.44 | 1.3, 1.3, 4.3 | 0.11, 0.12, 1.10 | 1.8, 2.0, 18.2 | 0.39 | 100% | 0.43 |
| existing estimator, mono input | 1.55 / 3.06 / 11.7 | 1.73 / 3.14 / 14.6 | 12.03 / 17.99 / 28.4 | +11.18 | 1.9, 1.9, 3.5 | 0.50, 0.54, 13.52 | 3.0, 3.3, 20.1 | 0.50 | 98% | 0.34 |
| existing estimator, mono input, age gates widened | 1.55 / 3.06 / 11.7 | 1.73 / 3.14 / 14.6 | 12.03 / 17.99 / 28.4 | +11.18 | 1.9, 1.9, 3.5 | 0.50, 0.54, 13.52 | 3.0, 3.3, 20.1 | 0.50 | 100% | 0.34 |
| existing estimator, depth camera (reference) | 0.21 / 0.41 / 2.3 | 0.22 / 0.42 / 2.2 | 4.02 / 7.82 / 13.2 | -0.12 | 1.1, 1.1, 2.8 | 0.04, 0.04, 2.15 | 1.5, 1.5, 19.4 | 0.39 | 98% | 0.31 |

## combined_worst - profile `sim`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 1.02 / 1.95 / 11.2 | 4.21 / 5.52 / 12.3 | 5.47 / 10.20 / 22.9 | +3.61 | 1.8, 1.8, 5.7 | 0.30, 6.11, 0.95 | 2.2, 2.4, 8.9 | 0.36 | 99% | 0.30 |
| existing estimator, mono input | 2.99 / 5.95 / 38.2 | 5.03 / 8.72 / 37.4 | 18.60 / 24.56 / 39.3 | +18.07 | 3.8, 3.8, 3.9 | 0.62, 2.39, 24.52 | 5.0, 5.2, 8.8 | 0.90 | 39% | 0.24 |
| existing estimator, mono input, age gates widened | 2.99 / 5.95 / 38.2 | 5.03 / 8.72 / 37.4 | 18.61 / 24.56 / 39.3 | +18.07 | 3.8, 3.8, 3.9 | 0.62, 2.39, 24.47 | 5.0, 5.2, 8.8 | 0.90 | 99% | 0.27 |
| existing estimator, depth camera (reference) | 0.91 / 1.74 / 4.8 | 4.23 / 5.69 / 17.7 | 2.86 / 5.49 / 16.0 | +1.12 | 1.8, 1.8, 3.0 | 0.35, 7.55, 0.96 | 2.4, 2.5, 8.0 | 0.30 | 39% | 0.26 |

## nominal - profile `sim`, N=10

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.67 / 1.36 / 6.2 | 0.70 / 1.44 / 6.0 | 2.92 / 5.72 / 11.8 | +0.25 | 1.4, 1.5, 4.2 | 0.20, 0.21, 0.49 | 3.4, 3.5, 6.9 | 0.28 | 100% | 0.44 |
| existing estimator, mono input | 2.16 / 4.55 / 14.4 | 2.26 / 4.62 / 16.7 | 9.92 / 14.91 / 29.5 | +9.32 | 2.2, 2.2, 3.2 | 0.87, 0.90, 10.57 | 5.0, 5.1, 8.4 | 0.55 | 98% | 0.37 |
| existing estimator, mono input, age gates widened | 2.16 / 4.55 / 14.4 | 2.26 / 4.62 / 16.7 | 9.92 / 14.91 / 29.5 | +9.32 | 2.2, 2.2, 3.2 | 0.87, 0.90, 10.57 | 5.0, 5.1, 8.4 | 0.55 | 100% | 0.38 |
| existing estimator, depth camera (reference) | 0.28 / 0.49 / 5.4 | 0.28 / 0.50 / 5.1 | 2.06 / 4.00 / 9.1 | +0.01 | 1.1, 1.1, 2.5 | 0.06, 0.06, 0.70 | 2.5, 2.5, 7.1 | 0.27 | 98% | 0.37 |

## camera_noise_latency - profile `sim`, N=10

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.89 / 1.53 / 22.4 | 0.85 / 1.61 / 14.8 | 4.10 / 8.21 / 14.9 | +2.48 | 2.2, 2.2, 5.2 | 0.14, 0.14, 0.57 | 4.3, 4.3, 7.1 | 0.44 | 99% | 0.28 |
| existing estimator, mono input | 3.60 / 7.55 / 21.0 | 3.78 / 7.71 / 22.9 | 17.50 / 22.77 / 42.5 | +17.09 | 4.6, 4.6, 3.9 | 0.61, 0.63, 19.73 | 6.7, 6.9, 7.9 | 0.48 | 25% | 0.27 |
| existing estimator, mono input, age gates widened | 3.60 / 7.55 / 21.0 | 3.78 / 7.71 / 22.9 | 17.52 / 22.83 / 42.3 | +17.11 | 4.6, 4.6, 3.9 | 0.61, 0.63, 20.03 | 6.7, 6.9, 7.9 | 0.48 | 100% | 0.24 |
| existing estimator, depth camera (reference) | 0.82 / 1.57 / 8.9 | 0.82 / 1.59 / 8.6 | 2.30 / 4.41 / 8.2 | +0.04 | 2.0, 2.0, 3.0 | 0.18, 0.18, 0.61 | 4.0, 4.1, 7.6 | 0.30 | 25% | 0.26 |

## baro_jump_and_dropout - profile `sim`, N=10

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.72 / 1.45 / 6.2 | 0.74 / 1.52 / 6.0 | 3.20 / 6.27 / 17.6 | +0.22 | 1.5, 1.5, 4.5 | 0.20, 0.21, 0.49 | 3.5, 3.5, 7.3 | 0.32 | 100% | 0.40 |
| existing estimator, mono input | 2.16 / 4.55 / 14.4 | 2.26 / 4.62 / 16.7 | 10.01 / 15.24 / 29.5 | +9.32 | 2.2, 2.2, 3.4 | 0.87, 0.90, 9.95 | 5.0, 5.1, 9.0 | 0.55 | 98% | 0.32 |
| existing estimator, mono input, age gates widened | 2.16 / 4.55 / 14.4 | 2.26 / 4.62 / 16.7 | 10.01 / 15.24 / 29.5 | +9.32 | 2.2, 2.2, 3.4 | 0.87, 0.90, 9.95 | 5.0, 5.1, 9.0 | 0.55 | 100% | 0.32 |
| existing estimator, depth camera (reference) | 0.28 / 0.49 / 5.4 | 0.28 / 0.50 / 5.1 | 2.11 / 4.10 / 8.8 | +0.02 | 1.1, 1.1, 2.5 | 0.06, 0.06, 0.70 | 2.5, 2.5, 7.1 | 0.27 | 98% | 0.34 |

## combined_worst - profile `sim`, N=10

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 1.56 / 3.24 / 7.8 | 4.39 / 6.67 / 25.9 | 6.63 / 12.69 / 25.0 | +4.42 | 1.9, 1.9, 5.6 | 0.64, 5.62, 1.52 | 4.1, 4.2, 8.5 | 0.44 | 100% | 0.28 |
| existing estimator, mono input | 3.65 / 7.28 / 18.4 | 5.45 / 10.00 / 28.5 | 15.99 / 22.07 / 39.1 | +15.45 | 3.8, 3.8, 3.9 | 0.98, 2.20, 17.96 | 6.1, 6.2, 8.5 | 0.54 | 40% | 0.28 |
| existing estimator, mono input, age gates widened | 3.65 / 7.28 / 18.4 | 5.45 / 10.00 / 28.5 | 15.98 / 22.08 / 39.1 | +15.44 | 3.8, 3.8, 3.9 | 0.98, 2.20, 17.94 | 6.1, 6.2, 8.5 | 0.54 | 100% | 0.28 |
| existing estimator, depth camera (reference) | 1.04 / 1.96 / 7.6 | 4.20 / 5.58 / 25.6 | 2.77 / 5.34 / 11.2 | +1.20 | 1.7, 1.7, 2.9 | 0.47, 7.71, 0.96 | 3.4, 3.5, 7.7 | 0.39 | 40% | 0.42 |

## nominal - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.33 / 0.67 / 2.5 | 0.31 / 0.63 / 2.7 | 1.57 / 2.99 / 5.9 | +0.01 | 1.1, 1.1, 3.7 | 0.08, 0.07, 0.18 | 1.5, 1.6, 3.7 | 0.12 | 100% | 0.45 |
| existing estimator, mono input | 0.48 / 1.00 / 2.9 | 0.47 / 0.99 / 2.6 | 2.91 / 4.82 / 8.3 | +2.51 | 1.3, 1.3, 1.3 | 0.13, 0.13, 4.87 | 1.7, 1.7, 4.3 | 0.16 | 100% | 0.38 |
| existing estimator, mono input, age gates widened | 0.48 / 1.00 / 2.9 | 0.47 / 0.99 / 2.6 | 2.91 / 4.82 / 8.3 | +2.51 | 1.3, 1.3, 1.3 | 0.13, 0.13, 4.87 | 1.7, 1.7, 4.3 | 0.16 | 100% | 0.46 |
| existing estimator, depth camera (reference) | 0.10 / 0.14 / 2.2 | 0.10 / 0.14 / 2.3 | 0.92 / 1.78 / 4.4 | +0.01 | 0.9, 0.9, 1.2 | 0.01, 0.01, 0.60 | 1.0, 1.0, 3.3 | 0.13 | 100% | 0.34 |

## miscalibrated_camera - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 1.50 / 2.14 / 3.9 | 2.73 / 3.38 / 5.3 | 1.90 / 3.76 / 6.5 | +0.59 | 1.1, 1.1, 3.7 | 1.88, 6.31, 0.27 | 1.5, 1.5, 3.6 | 0.13 | 100% | 0.63 |
| existing estimator, mono input | 1.76 / 2.95 / 5.1 | 2.87 / 4.22 / 6.3 | 4.07 / 6.15 / 9.8 | +3.79 | 1.3, 1.3, 1.4 | 1.81, 4.86, 9.15 | 1.7, 1.7, 4.4 | 0.20 | 100% | 0.79 |
| existing estimator, mono input, age gates widened | 1.76 / 2.95 / 5.1 | 2.87 / 4.22 / 6.3 | 4.07 / 6.15 / 9.8 | +3.79 | 1.3, 1.3, 1.4 | 1.81, 4.86, 9.15 | 1.7, 1.7, 4.4 | 0.20 | 100% | 0.42 |
| existing estimator, depth camera (reference) | 1.56 / 2.14 / 3.7 | 2.76 / 3.49 / 5.0 | 1.68 / 2.92 / 5.4 | +1.38 | 0.9, 0.9, 1.2 | 3.14, 9.83, 2.06 | 1.0, 1.0, 3.3 | 0.13 | 100% | 0.93 |

## baro_drift_noise - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.41 / 0.87 / 2.5 | 0.41 / 0.87 / 2.7 | 2.32 / 4.46 / 10.3 | +0.36 | 1.1, 1.1, 3.7 | 0.12, 0.12, 0.39 | 1.6, 1.6, 4.5 | 0.20 | 100% | 1.04 |
| existing estimator, mono input | 0.48 / 1.00 / 2.9 | 0.47 / 0.99 / 2.6 | 2.91 / 4.83 / 8.5 | +2.52 | 1.3, 1.3, 1.3 | 0.13, 0.13, 4.87 | 1.7, 1.7, 4.3 | 0.17 | 100% | 0.30 |
| existing estimator, mono input, age gates widened | 0.48 / 1.00 / 2.9 | 0.47 / 0.99 / 2.6 | 2.91 / 4.83 / 8.5 | +2.52 | 1.3, 1.3, 1.3 | 0.13, 0.13, 4.87 | 1.7, 1.7, 4.3 | 0.17 | 100% | 0.89 |
| existing estimator, depth camera (reference) | 0.10 / 0.14 / 2.2 | 0.10 / 0.14 / 2.3 | 0.92 / 1.78 / 4.4 | +0.01 | 0.9, 0.9, 1.2 | 0.01, 0.01, 0.60 | 1.0, 1.0, 3.3 | 0.13 | 100% | 0.31 |

## baro_jump_and_dropout - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.38 / 0.73 / 3.5 | 0.34 / 0.69 / 3.0 | 1.80 / 3.33 / 13.9 | -0.13 | 1.1, 1.1, 3.9 | 0.10, 0.08, 0.22 | 1.6, 1.6, 4.1 | 0.23 | 100% | 0.37 |
| existing estimator, mono input | 0.48 / 1.00 / 2.9 | 0.47 / 0.99 / 2.6 | 2.91 / 4.83 / 8.2 | +2.51 | 1.3, 1.3, 1.3 | 0.13, 0.13, 4.85 | 1.7, 1.7, 4.3 | 0.16 | 100% | 0.86 |
| existing estimator, mono input, age gates widened | 0.48 / 1.00 / 2.9 | 0.47 / 0.99 / 2.6 | 2.91 / 4.83 / 8.2 | +2.51 | 1.3, 1.3, 1.3 | 0.13, 0.13, 4.85 | 1.7, 1.7, 4.3 | 0.16 | 100% | 0.29 |
| existing estimator, depth camera (reference) | 0.10 / 0.14 / 2.2 | 0.10 / 0.14 / 2.3 | 0.92 / 1.78 / 4.4 | +0.01 | 0.9, 0.9, 1.2 | 0.01, 0.01, 0.60 | 1.0, 1.0, 3.3 | 0.13 | 100% | 0.71 |

## camera_noise_latency - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.40 / 0.77 / 3.6 | 0.37 / 0.73 / 3.7 | 2.01 / 3.85 / 7.6 | +0.99 | 1.6, 1.6, 4.8 | 0.06, 0.05, 0.18 | 1.9, 1.9, 4.1 | 0.14 | 100% | 0.64 |
| existing estimator, mono input | 0.90 / 1.86 / 4.9 | 0.87 / 1.87 / 6.0 | 4.66 / 7.47 / 11.6 | +4.18 | 2.3, 2.3, 3.0 | 0.16, 0.15, 2.51 | 2.5, 2.5, 4.9 | 0.21 | 34% | 0.86 |
| existing estimator, mono input, age gates widened | 0.90 / 1.86 / 4.9 | 0.87 / 1.87 / 6.0 | 4.66 / 7.44 / 11.3 | +4.18 | 2.3, 2.3, 3.0 | 0.16, 0.15, 2.55 | 2.5, 2.5, 4.9 | 0.21 | 100% | 0.30 |
| existing estimator, depth camera (reference) | 0.19 / 0.34 / 3.5 | 0.19 / 0.34 / 3.8 | 1.18 / 2.36 / 6.3 | +0.00 | 1.6, 1.6, 1.8 | 0.01, 0.01, 0.45 | 1.3, 1.3, 3.7 | 0.14 | 34% | 0.67 |

## marker_loss - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.72 / 0.77 / 15.0 | 0.64 / 0.73 / 10.6 | 1.66 / 3.12 / 7.4 | -0.13 | 1.3, 1.3, 3.7 | 0.09, 0.08, 0.20 | 1.7, 1.7, 3.7 | 0.24 | 98% | 0.98 |
| existing estimator, mono input | 0.84 / 1.06 / 16.7 | 0.73 / 1.04 / 10.8 | 2.94 / 4.87 / 8.5 | +2.53 | 1.6, 1.6, 1.4 | 0.13, 0.12, 4.80 | 1.9, 1.8, 4.4 | 0.28 | 98% | 0.29 |
| existing estimator, mono input, age gates widened | 0.84 / 1.06 / 16.7 | 0.73 / 1.04 / 10.8 | 2.94 / 4.87 / 8.5 | +2.53 | 1.6, 1.6, 1.4 | 0.13, 0.12, 4.80 | 1.9, 1.8, 4.4 | 0.28 | 98% | 0.85 |
| existing estimator, depth camera (reference) | 0.57 / 0.15 / 12.9 | 0.46 / 0.15 / 8.9 | 0.99 / 1.87 / 5.9 | -0.01 | 1.1, 1.1, 1.3 | 0.01, 0.01, 0.59 | 1.2, 1.2, 3.4 | 0.23 | 98% | 0.40 |

## aggressive_wave - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 0.51 / 1.09 / 2.5 | 0.51 / 1.07 / 2.7 | 4.38 / 8.03 / 12.2 | +0.41 | 1.1, 1.1, 3.6 | 0.20, 0.19, 1.52 | 2.0, 2.0, 20.4 | 0.36 | 100% | 0.70 |
| existing estimator, mono input | 0.45 / 0.95 / 2.9 | 0.44 / 0.92 / 2.6 | 3.11 / 5.33 / 10.5 | +2.43 | 1.3, 1.3, 2.2 | 0.12, 0.11, 2.89 | 1.6, 1.6, 13.1 | 0.40 | 100% | 0.74 |
| existing estimator, mono input, age gates widened | 0.45 / 0.95 / 2.9 | 0.44 / 0.92 / 2.6 | 3.11 / 5.33 / 10.5 | +2.43 | 1.3, 1.3, 2.2 | 0.12, 0.11, 2.89 | 1.6, 1.6, 13.1 | 0.40 | 100% | 0.51 |
| existing estimator, depth camera (reference) | 0.10 / 0.14 / 2.2 | 0.10 / 0.14 / 2.3 | 1.89 / 3.72 / 8.7 | -0.09 | 0.9, 0.9, 1.7 | 0.01, 0.01, 1.23 | 1.0, 1.0, 12.9 | 0.39 | 100% | 0.44 |

## combined_worst - profile `c920`, N=4

| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |
|---|---|---|---|---|---|---|---|---|---|---|
| RGB estimator (new) | 1.28 / 2.02 / 7.9 | 2.12 / 2.84 / 11.7 | 2.99 / 5.35 / 27.6 | +1.23 | 1.5, 1.5, 4.5 | 0.78, 2.21, 0.44 | 1.8, 1.9, 4.8 | 0.38 | 99% | 0.51 |
| existing estimator, mono input | 1.53 / 2.84 / 5.7 | 2.24 / 3.63 / 11.0 | 4.66 / 7.46 / 11.2 | +4.27 | 2.1, 2.1, 2.4 | 0.63, 1.35, 3.97 | 2.3, 2.3, 4.7 | 0.17 | 51% | 0.23 |
| existing estimator, mono input, age gates widened | 1.53 / 2.84 / 5.7 | 2.24 / 3.63 / 11.0 | 4.66 / 7.45 / 11.2 | +4.27 | 2.1, 2.1, 2.4 | 0.63, 1.35, 3.97 | 2.3, 2.3, 4.7 | 0.17 | 99% | 0.50 |
| existing estimator, depth camera (reference) | 1.19 / 1.59 / 4.4 | 2.04 / 2.49 / 10.4 | 1.52 / 2.85 / 6.0 | +1.04 | 1.5, 1.5, 1.6 | 0.82, 2.39, 0.94 | 1.2, 1.3, 3.6 | 0.15 | 51% | 0.23 |

