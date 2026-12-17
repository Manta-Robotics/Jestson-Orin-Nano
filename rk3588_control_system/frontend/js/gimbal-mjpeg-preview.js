// The Manta proxy sends multipart JPEGs with a Content-Length on each part.
// Keep a cancellable HTTP request even after the browser has displayed a frame.
function createGimbalMjpegPreview(image, onError) {
    let active = null;
    let imageUrl = null;

    function stop() {
        const request = active;
        active = null;
        if (request && request.controller) request.controller.abort();
        image.removeAttribute('src');
        if (imageUrl) URL.revokeObjectURL(imageUrl);
        imageUrl = null;
    }

    async function receive(request, url) {
        const response = await fetch(url, {
            cache: 'no-store', credentials: 'same-origin', signal: request.controller.signal
        });
        if (active !== request) return;
        if (!response.ok || !response.body) throw new Error('JPEG stream unavailable');
        const reader = response.body.getReader();
        let header = '';
        let frame = null;
        let used = 0;
        try {
            while (active === request) {
                const { done, value } = await reader.read();
                if (active !== request) return;
                if (done) throw new Error('JPEG stream ended');
                let offset = 0;
                while (offset < value.length) {
                    if (frame === null) {
                        header += String.fromCharCode(value[offset++]);
                        if (header.length > 8192) throw new Error('Invalid JPEG part header');
                        if (!header.endsWith('\r\n\r\n')) continue;
                        const length = /^Content-Length:\s*(\d+)\s*$/im.exec(header);
                        const size = length && Number(length[1]);
                        if (!(size > 0 && size <= 32 * 1024 * 1024)) throw new Error('Invalid JPEG part size');
                        frame = new Uint8Array(size);
                        used = 0;
                        header = '';
                    } else {
                        const count = Math.min(frame.length - used, value.length - offset);
                        frame.set(value.subarray(offset, offset + count), used);
                        used += count;
                        offset += count;
                        if (used === frame.length) {
                            const previousUrl = imageUrl;
                            imageUrl = URL.createObjectURL(new Blob([frame], { type: 'image/jpeg' }));
                            image.src = imageUrl;
                            if (previousUrl) URL.revokeObjectURL(previousUrl);
                            frame = null;
                        }
                    }
                }
            }
        } finally {
            reader.releaseLock();
        }
    }

    return {
        isActive: () => active !== null,
        stop,
        start(url) {
            if (active) return;
            const request = {};
            active = request;
            if (typeof AbortController !== 'function' || typeof ReadableStream !== 'function' || typeof fetch !== 'function') {
                image.src = url;
                return;
            }
            request.controller = new AbortController();
            receive(request, url).catch(error => {
                if (active !== request) return;
                stop();
                onError(error);
            });
        }
    };
}
