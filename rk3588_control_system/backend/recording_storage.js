import fs from 'node:fs';
import path from 'node:path';

export function recordingKey(source, name) {
  return source === 'gimbal' ? name : source + '/' + name;
}

export function recordingFile(directories, key) {
  if (typeof key !== 'string') return null;
  const slash = key.indexOf('/');
  const source = slash < 0 ? 'gimbal' : key.slice(0, slash);
  if (!Object.hasOwn(directories, source) || (slash >= 0 && source === 'gimbal')) return null;
  const name = key.slice(slash + 1);
  if (!/\.mp4$/i.test(name) || /[\\/\0]/.test(name)) return null;
  const directory = directories[source];
  return { key, source, name, directory, filePath: path.join(directory, name) };
}

export function listRecordingFiles(directories) {
  return Object.entries(directories).flatMap(([source, directory]) => {
    let entries;
    try { entries = fs.readdirSync(directory, { withFileTypes: true }); }
    catch (error) { if (error.code === 'ENOENT') return []; throw error; }
    return entries.filter(entry => entry.isFile())
      .map(entry => recordingFile(directories, recordingKey(source, entry.name))).filter(Boolean);
  });
}
