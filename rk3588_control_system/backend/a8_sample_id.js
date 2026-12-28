// The A8 sequence is 16 bits and may restart while the host is still up.
// Give each reception an identity in this service epoch. Return the same ID
// for identical datagrams on one link within the feedback freshness window.
export function createA8SampleId(live, timeoutMs) {
  const recent = new Map();
  let link, serial = 0;
  return (stream, packet) => {
    if (stream !== link) {
      recent.clear();
      link = stream;
    }
    const now = live.clock();
    for (const [key, entry] of recent) {
      if (Number(now - entry.at) / 1e6 <= timeoutMs) break;
      recent.delete(key);
    }
    const key = packet.sequence + '/' + packet.payload.toString('hex');
    const duplicate = recent.get(key);
    if (duplicate) return duplicate.id;
    const id = 'a8/' + live.epoch + '/' + (++serial) + '/' + packet.sequence;
    recent.set(key, { at: now, id });
    return id;
  };
}
