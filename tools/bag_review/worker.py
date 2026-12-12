"""Single analysis subprocess, with line-delimited progress events."""
import json
import sys
import traceback
from pathlib import Path

from . import VERSION
from .analysis import analyze
from .archive import catalog, prepare
from .cache import Cache


def emit(**event):
    print('REVIEW ' + json.dumps(event), flush=True)


def progress(status, percent):
    emit(status=status, **({'progress':percent} if percent is not None else {}))


def main():
    config = json.loads(sys.stdin.readline())
    options = config['options']
    if 'path' in options:
        options['path'] = Path(options['path'])
    cache = Cache(config['cache'])
    progress('匹配实验与校验文件', 6)
    data = prepare(catalog(Path(config['root']) if config['root'] else None), **options)
    key = data.cache_key(VERSION)
    cached = cache.touch(key)
    if not cached:
        report = analyze(data, progress)
        progress('保存分析结果', 94)
        cache.put(key, report)
    emit(progress=100, status='已读取历史分析' if cached else '分析完成', id=key, cached=cached)


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        traceback.print_exc()
        emit(error=f'{type(exc).__name__} · {str(exc)[:300]}')
        sys.exit(1)
