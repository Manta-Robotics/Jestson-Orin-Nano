const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

// Relative position and velocity share the same earth frame as the measured
// own-vessel acceleration. The third state is the target's acceleration.
class MotionAxis {
  constructor(position, velocity, variance) {
    this.state = [position, velocity, 0];
    this.covariance = [[variance, 0, 0], [0, 0.16, 0], [0, 0, 0.25]];
  }

  observe(position, ownAcceleration, dt, variance) {
    const halfDtSquared = dt * dt / 2;
    const [p, v, a] = this.state;
    this.state = [p + v * dt + (a - ownAcceleration) * halfDtSquared,
      v + (a - ownAcceleration) * dt, a];
    const transition = [[1, dt, halfDtSquared], [0, 1, dt], [0, 0, 1]];
    const integrateJerk = [[dt ** 5 / 20, dt ** 4 / 8, dt ** 3 / 6],
      [dt ** 4 / 8, dt ** 3 / 3, dt ** 2 / 2], [dt ** 3 / 6, dt ** 2 / 2, dt]];
    const predicted = transition.map((row, i) => transition.map((column, j) =>
      row.reduce((sum, weight, k) => sum + weight * column.reduce((inner, entry, l) =>
        inner + this.covariance[k][l] * entry, 0), 0) + 0.7 * integrateJerk[i][j]));
    const innovationVariance = predicted[0][0] + variance;
    const innovationLimit = 4 * Math.sqrt(innovationVariance);
    const innovation = clamp(position - this.state[0], -innovationLimit, innovationLimit);
    const gain = predicted.map(row => row[0] / innovationVariance);
    this.state = this.state.map((value, i) => value + gain[i] * innovation);
    this.state[2] = clamp(this.state[2], -1.2, 1.2);
    this.covariance = predicted.map((row, i) => row.map((value, j) => value - gain[i] * predicted[0][j]));
  }
}

export class UwbSideMotion {
  constructor() {
    this.reset();
  }

  reset() {
    this.lastAt = null;
    this.firstAt = null;
    this.axes = null;
    this.accelFrames = 0;
  }

  observe({ at, position, initialVelocity, uncertaintyM, ownAcceleration }) {
    if (this.lastAt === at) return;
    const variance = clamp(uncertaintyM, 0.06, 0.5) ** 2;
    if (this.lastAt === null || at < this.lastAt || at - this.lastAt > 300) {
      this.firstAt = at;
      this.axes = ['x', 'y'].map(key => new MotionAxis(position[key], initialVelocity[key], variance));
      this.accelFrames = 0;
    } else {
      const dt = (at - this.lastAt) / 1000;
      this.axes.forEach((axis, i) => {
        const key = i === 0 ? 'x' : 'y';
        axis.observe(position[key], ownAcceleration?.[key] ?? 0, dt, variance);
      });
      this.accelFrames = ownAcceleration ? this.accelFrames + 1 : 0;
    }
    this.lastAt = at;
  }

  estimate(now, ownAcceleration) {
    if (this.lastAt === null || this.lastAt - this.firstAt < 350 || now - this.lastAt > 180) return null;
    const [x, y] = this.axes.map(axis => axis.state);
    const age = Math.max(0, now - this.lastAt) / 1000;
    const useAcceleration = ownAcceleration && this.accelFrames >= 3;
    const ax = useAcceleration ? x[2] - ownAcceleration.x : 0;
    const ay = useAcceleration ? y[2] - ownAcceleration.y : 0;
    return {
      position: { x: x[0] + age * (x[1] + ax * age / 2), y: y[0] + age * (y[1] + ay * age / 2) },
      velocity: { x: x[1] + age * ax, y: y[1] + age * ay },
      targetAcceleration: useAcceleration ? { x: x[2], y: y[2] } : null,
    };
  }
}
