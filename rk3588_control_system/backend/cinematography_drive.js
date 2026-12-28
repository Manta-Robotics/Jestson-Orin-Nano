// Coordinates in metres relative to the tracked subject. PPO radial is
// outward, tangential is counterclockwise. NE bearings increase clockwise.
export function advanceStation(offset, decision, seconds) {
  const radius = Math.hypot(offset.north, offset.east);
  const nextRadius = radius + decision.radialMps * seconds;
  const angle = Math.atan2(offset.east, offset.north) - decision.tangentialMps * seconds / radius;
  return { north: nextRadius * Math.cos(angle), east: nextRadius * Math.sin(angle) };
}

// Rear follow stops one following distance short of its input. Express the
// PPO endpoint in those coordinates without changing any sensor packets.
export function rearGoal(station, actual, yawDeg, followingDistanceM) {
  const dn = station.north - actual.north;
  const de = station.east - actual.east;
  const errorM = Math.hypot(dn, de);
  const bearingDeg = errorM === 0 ? 0 : Math.atan2(de, dn) * 180 / Math.PI - yawDeg;
  return { errorM, distanceM: errorM + followingDistanceM, bearingDeg: ((bearingDeg % 360 + 540) % 360) - 180 };
}
