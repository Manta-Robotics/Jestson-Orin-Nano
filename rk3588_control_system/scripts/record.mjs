import { randomUUID } from 'node:crypto';
import { readFile } from 'node:fs/promises';
import { parseArgs } from 'node:util';
import { setTimeout as delay } from 'node:timers/promises';

async function main() {
  const { positionals, values } = parseArgs({ allowPositionals: true, options: {
    url: { type: 'string', default: 'http://127.0.0.1:3000' },
    'pin-file': { type: 'string' },
    help: { type: 'boolean' }
  } });
  if (values.help) {
    console.log('node scripts/record.mjs <start|stop|state> [--url DEVICE_URL] [--pin-file PRIVATE_FILE]');
    return;
  }
  const [action] = positionals;
  if (positionals.length !== 1 || !['start', 'stop', 'state'].includes(action)) {
    throw new Error('Choose start, stop, or state. See --help.');
  }
  const url = new URL(values.url);
  if (!['http:', 'https:'].includes(url.protocol) || url.username || url.password) {
    throw new Error('Use the HTTP(S) URL of your Manta controller');
  }
  const pin = values['pin-file'] ? (await readFile(values['pin-file'], 'utf8')).trim() : process.env.MANTA_CONTROL_PIN;
  if (!/^\d{6}$/.test(pin || '')) throw new Error('Set MANTA_CONTROL_PIN or provide --pin-file');

  const clientId = randomUUID();
  const headers = { 'X-Manta-Client': clientId };
  async function api(route, data, timeout = 60000) {
    const response = await fetch(new URL(route, url), {
      method: data === undefined ? 'GET' : 'POST',
      headers: { ...headers, 'Content-Type': 'application/json' },
      body: data === undefined ? undefined : JSON.stringify(data),
      redirect: 'error',
      signal: AbortSignal.timeout(timeout)
    });
    const payload = await response.json();
    if (!response.ok || payload.success === false) throw new Error(payload.message || `HTTP ${response.status}`);
    return { payload, response };
  }

  const pairing = await api('/api/auth/pair', { pin }, 5000);
  const cookie = pairing.response.headers.get('set-cookie')?.split(';')[0];
  if (!cookie) throw new Error('Manta did not issue a pairing session');
  headers.Cookie = cookie;
  let socket;
  try {
    if (action !== 'state') {
      const { default: WebSocket } = await import('ws');
      const address = new URL('/socket.io/?EIO=4&transport=websocket', url);
      address.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
      socket = new WebSocket(address, { headers, handshakeTimeout: 5000 });
      await new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error('Realtime channel timed out')), 5000);
        const finish = (error) => {
          clearTimeout(timer);
          if (error) reject(error);
          else resolve();
        };
        socket.on('error', finish);
        socket.once('close', () => finish(new Error('Realtime channel closed')));
        socket.on('message', data => {
          const message = data.toString();
          if (message.startsWith('0')) socket.send(`40${JSON.stringify({ clientId })}`);
          if (message === '2') socket.send('3');
          if (message.startsWith('40')) finish();
          if (message.startsWith('44')) finish(new Error('Manta rejected the realtime session'));
        });
      });
      await api('/api/control/claim', {}, 5000);
    }
    const response = await api(`/api/gimbal/recording/${action}`, action === 'state' ? undefined : {});
    console.log(JSON.stringify(response.payload.state, null, 2));
  } finally {
    socket?.terminate();
    // Explicit logout while owning control invokes the vehicle's disarm flow.
    // Let the server handle the recording-only client's transport disconnect first.
    for (let attempt = 0; attempt < 10; attempt++) {
      const status = await api('/api/auth/status', undefined, 1000).catch(() => null);
      if (!status) break;
      if (status.payload.controlSession?.canControl === false) {
        await api('/api/auth/logout', {}, 5000).catch(() => {});
        break;
      }
      await delay(50);
    }
  }
}

main().catch(error => {
  console.error(error.message);
  process.exitCode = 1;
});
