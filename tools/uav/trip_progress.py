"""Optional structured progress for a web-owned trip. CLI has no event sink."""
import json
import os
from pathlib import Path
import time


def report(phase, message, **fields):
    folder = os.environ.get('ORANGE_TRIP_FOLDER')
    if folder:
        try:
            with (Path(folder)/'progress.jsonl').open('a') as stream:
                stream.write(json.dumps(dict(phase=phase, message=message, wall=time.time(), **fields),
                                        ensure_ascii=False) + '\n')
        except OSError:
            pass  # Display-only evidence must not interrupt a running mission.


def standalone_lease():
    """Same board lock as the console base and the legacy CLI."""
    import fcntl
    stream = Path('/tmp/mid360s-nav-test-%d.lock' % os.getuid()).open('a')
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        stream.close()
        raise SystemExit('车机任务或网页底座已占用，请先结束当前会话')
    return stream
