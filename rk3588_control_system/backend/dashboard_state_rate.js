const DISPLAY_INTERVAL_MS = {
  telemetry_update: 200,
  motor_output_update: 200,
  gimbal_state: 250,
  uwb_path_update: 200,
  uwb_follow_update: 200,
  experiment_snapshot: 1000,
};

// Coalesce display snapshots before the transport's per-client queue. Flight
// samples, commands and acknowledgements do not use this rate limiter.
export function createDashboardStatePublisher(publish) {
  const pending = new Map();
  return {
    emit(event, value, options) {
      const interval = DISPLAY_INTERVAL_MS[event];
      if (!interval) return publish(event, value, options);
      const latest = pending.get(event);
      if (latest) {
        latest.value = value;
        latest.options = options;
        return;
      }

      const state = { value, options, timer: null };
      state.timer = setTimeout(() => {
        pending.delete(event);
        publish(event, state.value, state.options);
      }, interval);
      state.timer.unref();
      pending.set(event, state);
    },
    close() {
      for (const state of pending.values()) clearTimeout(state.timer);
      pending.clear();
    },
  };
}
