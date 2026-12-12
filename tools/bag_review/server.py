"""Loopback-only web app. Uploaded names and run IDs never become filesystem paths."""
import argparse
import base64
import errno
import hashlib
import http.client
import json
import mimetypes
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import traceback
import uuid
import webbrowser
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import plotly

from scripts.rc_record.recording_registry import recording_plan

from .archive import ROOT, archive_root, catalog
from .cache import Cache, encode, wire
from .coverage import preview, section_specs
from .sections import LABELS, normalize

STATIC = Path(__file__).parent / 'static'
PLOTLY = Path(plotly.__file__).parent / 'package_data' / 'plotly.min.js'


def page_html():
    html = (STATIC / 'index.html').read_text()
    for key, data in (('LABELS', LABELS), ('SPECS', section_specs())):
        value = json.dumps(data, ensure_ascii=False).replace('<', r'\u003c')
        html = html.replace(f'<!--SECTION_{key}-->', value)
    return html


def export_html(cache, keys):
    """Build a self-contained HTML snapshot using only trusted code and base64 data."""
    blobs = [base64.b64encode(wire(cache.path(key))).decode('ascii') for key in keys]
    html = page_html()
    html = html.replace('<link rel="stylesheet" href="/style.css">',
                        '<style>' + (STATIC / 'style.css').read_text() + '</style>')
    for name, path in [('plotly.js', PLOTLY), ('charts.js', STATIC/'charts.js'), ('app.js', STATIC/'app.js')]:
        code = path.read_text().replace('</script', r'<\/script')
        html = html.replace(f'<script defer src="/{name}"></script>', '')
        html = html.replace('</body>', '<script>' + code + '</script>\n</body>')
    return html.replace('<head>', '<head><script>window.SNAPSHOT=' + json.dumps(blobs) + '</script>').encode()


class Jobs:
    """Serialize large analyses in fresh processes. A failed decoder cannot stop the server."""
    def __init__(self, cache, root):
        self.cache, self.root = cache, root
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.lock = threading.Lock()
        self.state = {}

    def submit(self, **options):
        job = uuid.uuid4().hex
        now = time.time()
        with self.lock:
            self.state = {k:v for k,v in self.state.items() if now - v.get('done', now) < 3600}
            if sum('done' not in v for v in self.state.values()) >= 8:
                raise ValueError('分析队列已满，稍后重试')
            self.state[job] = dict(progress=2, status='排队等待解析')
        self.pool.submit(self.run, job, options)
        return job

    def get(self, job):
        with self.lock:
            return self.state[job].copy()

    def run(self, job, options):
        try:
            config = dict(root=str(self.root or ''), cache=str(self.cache.root), options=options)
            with subprocess.Popen([sys.executable, '-m', 'tools.bag_review.worker'],
                                  cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  text=True, env={**os.environ, 'OPENBLAS_NUM_THREADS':'1',
                                                  'OMP_NUM_THREADS':'1'}) as proc:
                proc.stdin.write(json.dumps(config) + '\n')
                proc.stdin.close()
                for line in proc.stdout:
                    if not line.startswith('REVIEW '):
                        continue
                    event = json.loads(line[7:])
                    with self.lock:
                        self.state[job].update(event)
                if proc.wait() or not self.get(job).get('id'):
                    raise ValueError(self.get(job).get('error', '分析进程异常结束，请检查日志或可用内存'))
        except Exception as exc:
            with self.lock:
                self.state[job].update(error=str(exc))
        finally:
            if options.get('path'):
                Path(options['path']).unlink(missing_ok=True)
            with self.lock:
                self.state[job].update(done=time.time())


class Handler(BaseHTTPRequestHandler):
    def send_bytes(self, body, kind='application/json', code=200, **headers):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('X-Frame-Options', 'DENY')
        self.send_header('Cache-Control', 'private, max-age=3600' if self.path == '/plotly.js' else 'no-store')
        for name, value in headers.items():
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(body)

    def handle_request(self):
        try:
            port = self.server.server_port
            host = self.headers.get('Host')
            if (host not in {f'127.0.0.1:{port}', f'localhost:{port}'}
                    or self.headers.get('Origin', 'http://' + host) != 'http://' + host
                    or self.headers.get('Sec-Fetch-Site') == 'cross-site'
                    or (self.command != 'GET' and self.headers.get('X-Bag-Review') != '1')):
                return self.send_bytes(encode({'error':'仅接受来自本机页面的请求'}), code=403)
            parsed = urlsplit(self.path)
            q = {k:v[-1] for k,v in parse_qs(parsed.query, keep_blank_values=True).items()}
            result = self.route(parsed.path, q)
            if result is not None:
                self.send_bytes(encode(result))
        except (ConnectionError, TimeoutError):
            return
        except (FileNotFoundError, KeyError):
            self.send_bytes(encode({'error':'文件或分析记录不存在，请刷新重试'}), code=404)
        except (ValueError, OSError) as exc:
            self.send_bytes(encode({'error':str(exc)}), code=400)
        except Exception:
            traceback.print_exc()
            self.send_bytes(encode({'error':'处理请求失败，请查看启动终端'}), code=500)

    do_GET = do_POST = do_DELETE = handle_request

    def route(self, url, q):
        jobs = self.server.jobs
        key = url.split('/')[-1]
        if self.command == 'GET':
            if url == '/':
                return self.send_bytes(page_html().encode(), 'text/html; charset=utf-8')
            if url in ('/style.css', '/app.js', '/charts.js', '/plotly.js'):
                path = PLOTLY if url == '/plotly.js' else STATIC / key
                return self.send_bytes(path.read_bytes(), mimetypes.guess_type(path)[0] + '; charset=utf-8')
            if url == '/api/health':
                return {'service':'orange-bag-review'}
            if url == '/api/library':
                items = catalog(jobs.root)
                return dict(online=bool(jobs.root and (jobs.root/'log').is_dir()),
                            items=[v.summary() for v in items.values()])
            if url == '/api/coverage':
                return preview(catalog(jobs.root)[q['run']], solo=q.get('solo') == '1')
            if url == '/api/recording-plan':
                return recording_plan(q.get('sections', '').split(','))
            if url == '/api/history':
                return jobs.cache.history()
            if url.startswith('/api/job/'):
                return jobs.get(key)
            if url.startswith('/api/report/'):
                return self.send_bytes(wire(jobs.cache.path(key)), **{'Content-Encoding':'gzip'})
            if url == '/api/export':
                keys = q['ids'].split(',')
                if not 1 <= len(keys) <= 2:
                    raise ValueError('请选择一至两次实验')
                return self.send_bytes(export_html(jobs.cache, keys), 'text/html; charset=utf-8',
                                       **{'Content-Disposition':'attachment; filename="bag-review.html"'})
        elif self.command == 'POST':
            length = int(self.headers.get('Content-Length', '0'))
            if url == '/api/upload':
                sections = normalize(q['sections'].split(',') if 'sections' in q else None)
                name = Path(q.get('name', '')).name[:240]
                if not name.lower().endswith('.bag') or length < 13:
                    raise ValueError('请选择完整的 ROS1 .bag 文件')
                if length + 128*1024**2 > shutil.disk_usage(jobs.cache.root).free:
                    raise ValueError('缓存盘剩余空间不足')
                sha = hashlib.sha256()
                tmp = tempfile.NamedTemporaryFile(dir=jobs.cache.root, suffix='.bag', delete=False)
                try:
                    with tmp:
                        while length:
                            chunk = self.rfile.read(min(length, 1024**2))
                            if not chunk:
                                raise ValueError('上传中断')
                            if not tmp.tell() and not chunk.startswith(b'#ROSBAG V2.0\n'):
                                raise ValueError('文件不是 ROS1 bag v2.0')
                            tmp.write(chunk)
                            sha.update(chunk)
                            length -= len(chunk)
                    return dict(job=jobs.submit(path=tmp.name, name=name, sha=sha.hexdigest(),
                                                solo=q.get('solo')=='1', sections=sections, replay=q.get('replay','')))
                except Exception:
                    Path(tmp.name).unlink(missing_ok=True)
                    raise
            if url == '/api/analyze' and 0 < length < 8192:
                obj = json.loads(self.rfile.read(length))
                if not isinstance(obj, dict) or not isinstance(obj.get('run'), str):
                    raise ValueError('请选择一个实验')
                return dict(job=jobs.submit(run=obj['run'], solo=bool(obj.get('solo')),
                                            sections=normalize(obj.get('sections')),
                                            replay=str(obj.get('replay') or '')))
        elif self.command == 'DELETE' and url.startswith('/api/report/'):
            jobs.cache.delete(key)
            return dict(ok=True)
        raise KeyError(url)

    def log_message(self, fmt, *args):
        if len(args) < 2 or str(args[1]) != '200':
            super().log_message(fmt, *args)


def already_running(port):
    connection = http.client.HTTPConnection('127.0.0.1', port, timeout=1)
    try:
        connection.request('GET', '/api/health')
        response = connection.getresponse()
        return response.status == 200 and json.loads(response.read(256)) == {'service':'orange-bag-review'}
    except (ValueError, OSError, http.client.HTTPException):
        return False
    finally:
        connection.close()


def main():
    parser = argparse.ArgumentParser(description='Orange Bag Review 本机离线日志分析')
    parser.add_argument('--port', type=int, default=8769)
    parser.add_argument('--cache', type=Path, default=Path.home()/'.cache'/'orange-bag-review')
    parser.add_argument('--archive', type=Path, default=archive_root())
    parser.add_argument('--no-browser', action='store_true')
    args = parser.parse_args()
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    except OSError as exc:
        if exc.errno == errno.EADDRINUSE and not args.no_browser and already_running(args.port):
            url = f'http://127.0.0.1:{args.port}/'
            print(f'Orange Bag Review 已在运行，使用现有服务 {url}')
            webbrowser.open(url)
            return
        parser.error(f'无法监听本机端口 {args.port}，可使用 --port 指定其他端口。{exc}')
    server.jobs = Jobs(Cache(args.cache.expanduser().resolve()), args.archive.expanduser().resolve() if args.archive else None)
    url = f'http://127.0.0.1:{server.server_port}/'
    print(f'Orange Bag Review  {url}  ·  Ctrl+C 退出', flush=True)
    if not args.no_browser:
        threading.Timer(0.3, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        server.jobs.pool.shutdown(wait=True)


if __name__ == '__main__':
    main()
