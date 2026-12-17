// Runtime follow policy: legacy saved GPS options cannot re-enable GPS control.
// Map/diagnostic telemetry remains separate from the automatic-follow inputs.
export function uwbOnlyFollowConfig(config = {}) {
  return { ...config, execution_mode: 'relative_imu', tracking_method: 'traditional',
    gps_speed_closed_loop: { ...config.gps_speed_closed_loop, enabled: false },
    path_follow: { ...config.path_follow, enabled: false },
    prediction: { ...config.prediction, enabled: false },
    waiting_drift_hold: false, uwb_loss_action: 'stop' };
}

export function uwbOnlyTelemetry(telemetry = {}) {
  return { ...telemetry, gps: { fixType: 0 }, ekf: { healthy: false }, position: {}, velocity: {} };
}
