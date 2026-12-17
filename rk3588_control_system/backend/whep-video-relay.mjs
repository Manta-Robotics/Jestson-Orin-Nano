import http from 'node:http';
import { pathToFileURL } from 'node:url';

const pathPattern = /^\/gimbal\/whep(?:\/[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12})?$/i;
const genericNack = /^a=rtcp-fb:(?:\*|\d+)[ \t]+nack[ \t]*\r?\n?$/i;
const hm30Candidate = /^a=candidate:\S+\s+\d+\s+(udp|tcp)\s+\d+\s+192\.168\.144\.125\s+8189\s/i;

export function withoutGenericNack(sdp) {
  // Keep NACK PLI and the rest of the negotiation. The HM30 link cannot
  // sustain the repeated delivery of old RTP packets under packet loss.
  return sdp.split(/(?<=\n)/).filter(line => !genericNack.test(line)).join('');
}

export function preferHm30Tcp(sdp) {
  const lines = sdp.split(/(?<=\n)/);
  if (!lines.some(line => hm30Candidate.exec(line)?.[1].toLowerCase() === 'tcp')) return sdp;
  return lines.filter(line => hm30Candidate.exec(line)?.[1].toLowerCase() !== 'udp').join('');
}

async function collect(message, limit) {
  const chunks = [];
  let size = 0;
  for await (const chunk of message) {
    size += chunk.length;
    if (size > limit) throw new Error('WHEP body too large');
    chunks.push(chunk);
  }
  return Buffer.concat(chunks);
}

function isSdp(headers) {
  return String(headers['content-type'] || '').split(';', 1)[0].trim().toLowerCase() === 'application/sdp';
}

function copyHeaders(headers, names) {
  return Object.fromEntries(names.filter(name => headers[name] !== undefined).map(name => [name, headers[name]]));
}

export function createWhepVideoRelay({ upstreamPort = 8890, timeout = 4000, mediaPath = 'gimbal' } = {}) {
  if (!/^[a-zA-Z0-9_]+$/.test(mediaPath)) throw new Error('Invalid MediaMTX path');
  const upstreamPath = `/${mediaPath}/whep`;
  const upstreamOrigin = `http://127.0.0.1:${upstreamPort}`;
  return http.createServer({ requestTimeout: timeout, headersTimeout: timeout }, async (request, response) => {
    const method = request.method;
    if (!pathPattern.test(request.url || '') || !['OPTIONS', 'POST', 'PATCH', 'DELETE'].includes(method)) {
      response.writeHead(404).end();
      return;
    }

    try {
      let body = await collect(request, 64 * 1024);
      if (method === 'POST' && isSdp(request.headers)) {
        body = Buffer.from(withoutGenericNack(body.toString('utf8')));
      }
      const headers = copyHeaders(request.headers, ['host', 'origin', 'content-type', 'if-match']);
      if (body.length) headers['content-length'] = body.length;
      const [answer, delivered] = await new Promise((resolve, reject) => {
        const upstream = http.request({
          hostname: '127.0.0.1', port: upstreamPort,
          path: upstreamPath + request.url.slice('/gimbal/whep'.length), method, headers,
        }, answer => {
          collect(answer, 256 * 1024).then(bytes => resolve([answer, bytes]), reject);
        });
        upstream.setTimeout(timeout, () => upstream.destroy(new Error('WHEP upstream timeout')));
        upstream.on('error', reject);
        response.once('close', () => {
          if (!response.writableEnded) upstream.destroy();
        });
        upstream.end(body);
      });

      if (response.destroyed) return;
      const responseHeaders = copyHeaders(answer.headers, [
        'content-type', 'etag', 'accept-patch', 'link', 'allow', 'location',
      ]);
      // Older MediaMTX builds can return an absolute session Location. Keep
      // subsequent ICE and DELETE requests on the same authenticated path.
      if (responseHeaders.location) {
        const location = new URL(responseHeaders.location, upstreamOrigin);
        const relayOrigin = `http://127.0.0.1:${request.socket.localPort}`;
        if (![upstreamOrigin, relayOrigin].includes(location.origin) ||
            !location.pathname.startsWith(upstreamPath + '/') || location.hash || location.search) {
          throw new Error('Unexpected WHEP session Location');
        }
        responseHeaders.location = '/gimbal/whep' + location.pathname.slice(upstreamPath.length);
      }
      const payload = method === 'POST' && answer.statusCode === 201 && isSdp(answer.headers)
        ? Buffer.from(preferHm30Tcp(withoutGenericNack(delivered.toString('utf8'))))
        : delivered;
      responseHeaders['cache-control'] = 'no-store';
      responseHeaders['content-length'] = payload.length;
      response.writeHead(answer.statusCode || 502, responseHeaders).end(payload);
    } catch {
      if (response.destroyed || response.headersSent) return;
      response.writeHead(502, { 'cache-control': 'no-store' }).end();
    }
  });
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const relay = createWhepVideoRelay({ mediaPath: process.env.MANTA_WHEP_MEDIA_PATH || 'gimbal' });
  const port = Number(process.argv[2] || '8889');
  relay.listen(port, '127.0.0.1');
}
