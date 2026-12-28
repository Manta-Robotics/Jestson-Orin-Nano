"""Recover only MediaMTX's own stalled A8 publisher when its path goes offline."""
import argparse
import json
import os
from pathlib import Path
import signal

CAMERA='rtsp://192.168.144.25:8554/main.264'
PUBLISH='rtsp://127.0.0.1:8554/gimbal'

def select_ingest_children(parent_pid, parent_name, processes):
    if parent_name != 'mediamtx':
        return []
    return [pid for pid,ppid,argv in processes
            if ppid == parent_pid and argv and Path(argv[0]).name == 'ffmpeg'
            and any(a == '-i' and b == CAMERA for a,b in zip(argv,argv[1:]))
            and argv[-1] == PUBLISH]

def process_info(pid):
    root=Path('/proc')/str(pid)
    parent=int(next(line.split(':',1)[1] for line in root.joinpath('status').read_text().splitlines() if line.startswith('PPid:')))
    argv=[value.decode('utf-8','replace') for value in root.joinpath('cmdline').read_bytes().split(b'\0') if value]
    return (pid,parent,argv)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parent-pid',type=int,default=os.getppid())
    parser.add_argument('--dry-run',action='store_true')
    args=parser.parse_args()
    parent_name=Path('/proc',str(args.parent_pid),'comm').read_text().strip()
    processes=[]
    for entry in Path('/proc').iterdir():
        if entry.name.isdigit():
            try:processes.append(process_info(int(entry.name)))
            except (OSError,ValueError,StopIteration):pass
    targets=select_ingest_children(args.parent_pid,parent_name,processes)
    stopped=[]
    if not args.dry_run:
        for pid in targets:
            try:
                descriptor=os.pidfd_open(pid)
                try:
                    current=process_info(pid)
                    if select_ingest_children(args.parent_pid,parent_name,[current]):
                        signal.pidfd_send_signal(descriptor,signal.SIGKILL)
                        stopped.append(pid)
                finally:os.close(descriptor)
            except (ProcessLookupError,FileNotFoundError):pass
    print(json.dumps({'parent':args.parent_pid,'dry_run':args.dry_run,'matched_ingest_pids':targets,'stopped_ingest_pids':stopped}),flush=True)

if __name__=='__main__':main()
