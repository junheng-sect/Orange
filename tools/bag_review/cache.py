"""SQLite history and content-addressed, pickle-free NPZ data for offline review."""
import base64
import gzip
import hashlib
import json
import math
import os
import sqlite3
import tempfile
import time
from contextlib import closing
from pathlib import Path

import numpy as np


def safe(obj):
    if isinstance(obj, dict):
        return {str(k): safe(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [safe(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return safe(obj.tolist())
    if isinstance(obj, np.generic):
        return safe(obj.item())
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    return obj


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode()


def pack(report):
    arrays, seen = {}, {}

    def ref(vector):
        v = np.ascontiguousarray(vector, dtype='<f8')
        token = hashlib.sha256(v).digest()
        if token not in seen:
            key = f'a{len(arrays)}'
            arrays[key] = v
            seen[token] = key
        return seen[token]

    data = {k: v for k, v in vars(report).items() if k != 'series'}
    data['start_ns'] = str(report.start_ns)
    data['series'] = {k: [ref(x), ref(y)] for k, (x, y) in report.series.items()}
    arrays['metadata'] = np.frombuffer(encode(safe(data)), dtype='uint8')
    return arrays


def wire(path):
    """Keep all samples for exact interval stats, share time arrays across channels."""
    with np.load(path, allow_pickle=False) as file:
        meta = json.loads(file['metadata'].tobytes())
        meta['arrays'] = {k: base64.b64encode(file[k]).decode('ascii') for k in file.files if k != 'metadata'}
    return gzip.compress(encode(meta), compresslevel=2, mtime=0)


class Cache:
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.db = self.root / 'history.sqlite'
        with closing(sqlite3.connect(self.db)) as conn:
            conn.execute('CREATE TABLE IF NOT EXISTS reviews (id TEXT PRIMARY KEY, updated REAL, summary TEXT)')

    def path(self, key):
        if len(key) != 64 or any(c not in '0123456789abcdef' for c in key):
            raise ValueError('无效的分析编号')
        return self.root / (key + '.npz')

    def touch(self, key):
        with closing(sqlite3.connect(self.db)) as conn, conn:
            return self.path(key).is_file() and bool(conn.execute(
                'UPDATE reviews SET updated=? WHERE id=?', (time.time(), key)).rowcount)

    def put(self, key, r):
        summary = {k:r.meta.get(k) for k in ('name','run','start','result','mission','solo','replay','version','sections')}
        summary.update(id=key, duration=r.duration, charts=len(r.charts))
        with tempfile.NamedTemporaryFile(dir=self.root, delete=False) as f:
            try:
                np.savez_compressed(f, **pack(r))
                f.close()
                os.replace(f.name, self.path(key))
            finally:
                Path(f.name).unlink(missing_ok=True)
        with closing(sqlite3.connect(self.db)) as conn, conn:
            conn.execute('INSERT OR REPLACE INTO reviews VALUES (?,?,?)',
                         (key, time.time(), encode(safe(summary))))

    def history(self):
        with closing(sqlite3.connect(self.db)) as conn:
            return [json.loads(s) for k,s in conn.execute('SELECT id,summary FROM reviews ORDER BY updated DESC')
                    if self.path(k).is_file()]

    def delete(self, key):
        with closing(sqlite3.connect(self.db)) as conn, conn:
            self.path(key).unlink(missing_ok=True)
            conn.execute('DELETE FROM reviews WHERE id=?', (key,))
