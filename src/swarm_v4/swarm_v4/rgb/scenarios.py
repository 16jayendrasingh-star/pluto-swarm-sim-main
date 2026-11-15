"""Named sensor-error scenarios shared by the bench tool and the tests (rgb.synth.Faults presets)."""
from swarm_v4.rgb.synth import Faults

SCENARIOS = {
    'nominal': dict(faults=Faults()),
    'miscalibrated_camera': dict(faults=Faults(focal_err=0.015, pp_err_px=3.0, tilt_err_deg=0.4, cam_pos_err_m=0.02,
                                               marker_size_err=0.015)),
    'baro_drift_noise': dict(faults=Faults(baro_sigma_m=0.04, baro_bias_rw=0.012, baro_drift_mps=0.002,
                                           baro_scale_err=0.015, baro_spike_prob=0.01)),
    'baro_jump_and_dropout': dict(faults=Faults(baro_jump=((0, 42.0, 0.25), (1, 50.0, -0.20)),
                                                baro_dropout=((30.0, 34.0),))),
    'camera_noise_latency': dict(faults=Faults(pixel_sigma=0.8, corner_outlier_prob=0.02, frame_drop_prob=0.2,
                                               latency_s=0.12, latency_jitter_s=0.04)),
    'marker_loss': dict(faults=Faults(blackout=((0, 32.0, 33.5), (1, 40.0, 42.0), (2, 36.0, 37.0)))),
    'aggressive_wave': dict(faults=Faults(), truth=dict(wave_amp=0.35, wave_period=4.0)),
    'combined_worst': dict(faults=Faults(pixel_sigma=0.6, corner_outlier_prob=0.01, frame_drop_prob=0.15,
                                         latency_s=0.10, latency_jitter_s=0.03, focal_err=0.01, pp_err_px=2.0,
                                         tilt_err_deg=0.3, cam_pos_err_m=0.015, marker_size_err=0.01,
                                         baro_sigma_m=0.03, baro_bias_rw=0.010, baro_drift_mps=0.0015,
                                         baro_scale_err=0.01, baro_spike_prob=0.005,
                                         baro_jump=((0, 45.0, 0.20),), baro_dropout=((30.0, 33.0),),
                                         blackout=((1, 38.0, 39.5),))),
}
