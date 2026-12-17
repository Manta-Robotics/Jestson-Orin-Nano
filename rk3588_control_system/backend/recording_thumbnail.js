import { execFile } from 'node:child_process';

const CACHE_SIZE = 128;
const MAX_PENDING = 32;
const MAX_WORKERS = 2;

export function createRecordingThumbnailer(binary) {
  const cache = new Map();
  const pending = new Map();
  const queue = [];
  let workers = 0;

  function runNext() {
    if (workers >= MAX_WORKERS || queue.length === 0) return;
    const { key, filePath, resolve, reject } = queue.shift();
    workers++;
    execFile(binary, [
      '-nostdin', '-v', 'error', '-threads', '1', '-filter_threads', '1',
      '-protocol_whitelist', 'file,pipe', '-f', 'mov', '-i', filePath,
      '-map', '0:v:0', '-frames:v', '1',
      '-vf', 'scale=384:216:force_original_aspect_ratio=decrease',
      '-c:v', 'mjpeg', '-threads:v', '1', '-q:v', '5', '-f', 'image2pipe', 'pipe:1'
    ], { encoding: 'buffer', maxBuffer: 256 * 1024, timeout: 8000, killSignal: 'SIGKILL' }, (error, output) => {
      pending.delete(key);
      workers--;
      if (error || output.length < 4 || output.readUInt16BE(0) !== 0xffd8 ||
          output.readUInt16BE(output.length - 2) !== 0xffd9) {
        reject(new Error('Recording thumbnail unavailable'));
      } else {
        cache.set(key, output);
        if (cache.size > CACHE_SIZE) cache.delete(cache.keys().next().value);
        resolve(output);
      }
      runNext();
    });
  }

  return async (filePath, stat) => {
    const key = JSON.stringify([filePath, stat.ino, stat.size, stat.mtimeMs, stat.ctimeMs]);
    if (cache.has(key)) {
      const image = cache.get(key);
      cache.delete(key);
      cache.set(key, image);
      return image;
    }
    if (pending.has(key)) return pending.get(key);
    if (pending.size >= MAX_PENDING) throw Object.assign(new Error('Thumbnail queue busy'), { status: 503 });
    const promise = new Promise((resolve, reject) => queue.push({ key, filePath, resolve, reject }));
    pending.set(key, promise);
    runNext();
    return promise;
  };
}
