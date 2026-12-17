"""Capture timing helpers for Jetson channels. Camera stamps and evaluation are on CLOCK_MONOTONIC."""
import time
def wall_stamp(mono_ns,now_mono=None,now_wall=None):
    if not isinstance(mono_ns,int) or mono_ns<=0:return None
    now_mono=time.monotonic_ns() if now_mono is None else now_mono
    now_wall=time.time_ns() if now_wall is None else now_wall
    age=now_mono-mono_ns
    if not 0<=age<250_000_000:return None
    return now_wall-age
def capture_headers(mono_ns):
    return f'X-Capture-Mono-Ns: {mono_ns}\r\n' if isinstance(mono_ns,int) and mono_ns>0 else ''
def read_part(r):
    mono=None
    while True:
        line=r.readline(256)
        if not line:return None
        s=line.strip().lower()
        if s.startswith(b'--'):mono=None
        if s.startswith(b'x-capture-mono-ns:'):
            mono=int(s.split(b':',1)[1])
        if not s.startswith(b'content-length:'):continue
        n=int(s.split(b':',1)[1])
        if not 1000<n<5000000 or r.readline(16).strip():return None
        jpg=r.read(n)
        if len(jpg)!=n:return None
        return mono,jpg
