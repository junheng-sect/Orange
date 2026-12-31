"""电脑端只读扫描板端封包，按明确的单个实验 ID 归档。"""
import argparse
from contextlib import nullcontext
import os
from pathlib import Path
import re
import shlex
import sys
import time

from .batch import Batch
from .remote import Board, Cancelled
from .storage import Library, RUN


ENV_FILE = Path(__file__).resolve().parents[2] / '.env'
# SSH 在板端读现有会话锁。只查内核记录，不创建或持有锁，不与启动程序争抢。
IDLE = r"""
import json, os
from pathlib import Path
uid = os.getuid()
boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip().replace('-', '')
state = Path.home()/'.cache/warehouse-monitor/uav'/boot
keys = set()
for p in (Path('/tmp/orange-uav-base-%d.lock' % uid), Path('/tmp/mid360s-nav-test-%d.lock' % uid),
          Path('/tmp/mid360s_fusion.lock'), Path('/tmp/mid360s_fastlio.lock'),
          state/'start.lock', state/'mn_four.lock', state/'manual_fixed.lock'):
    try:
        info = p.stat()
    except FileNotFoundError:
        continue
    keys.add('%02x:%02x:%d' % (os.major(info.st_dev), os.minor(info.st_dev), info.st_ino))
print(json.dumps(not keys.intersection(Path('/proc/locks').read_text().split())))
"""


def settings(args):
    values = {'LOG_ANALYSIS_DIR': None, 'ORANGE_SSH_HOST': 'orange'}
    if ENV_FILE.is_file():
        for line in ENV_FILE.read_text().splitlines():
            name, _, raw = line.partition('=')
            name = name.strip()
            if name in values:
                parts = shlex.split(raw, comments=True)
                if len(parts) > 1:
                    raise ValueError(f'{name} 含空格时请加引号')
                if parts:
                    values[name] = parts[0]
    root = args.root or os.environ.get('LOG_ANALYSIS_DIR') or values['LOG_ANALYSIS_DIR']
    host = args.host or os.environ.get('ORANGE_SSH_HOST') or values['ORANGE_SSH_HOST']
    if not root or not Path(root).expanduser().is_absolute():
        raise ValueError('请指定实验库绝对路径 --root 或配置 LOG_ANALYSIS_DIR')
    if not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.@-]*', host):
        raise ValueError('请指定有效的 SSH 主机别名')
    return Library(Path(root).expanduser()), host


def idle_check(host):
    probe = Board(host, lambda: None, lambda **kw: None)
    next_check = 0

    def check():
        nonlocal next_check
        if time.monotonic() < next_check:
            return
        try:
            with probe.command(IDLE) as stream:
                idle = stream.line(timeout=10)
        except Exception as exc:
            raise Cancelled('无法确认板端会话状态，已停止归档') from exc
        if idle is not True:
            raise Cancelled('板端底座、导航或采集会话正在运行，请在着地上锁并结束会话后重试')
        next_check = time.monotonic() + 3

    return check


class SingleRun(Batch):
    def discover(self, mode, selected):
        # 复用历史索引，不进入自动补取模式，也不改变批量归档的待办清单。
        super().discover('history', '')
        for row in self.rows:
            key = self.inputs[row['id']].get('key', '')
            match = re.fullmatch(r'nav_test/[^/]+[_-]([a-f0-9]{8})/[^/]+', key)
            row['trip'] = match[1] if match else ''
        if mode == 'history':
            return
        matches = [r for r in self.rows if selected in (r['run'], r['trip']) or r['id'].startswith(selected)]
        if not matches:
            raise ValueError('实验不存在或已变化，请先用 --list 核实编号')
        if len(matches) != 1:
            raise ValueError('编号对应多个实验或分段，请从 --list 选择唯一的完整实验 ID')
        row, = matches
        if not row['run'] or row['state'] == 'failed':
            raise ValueError(row['note'] or '实验未封包或索引不可用')
        if sum(r['run'].casefold() == row['run'].casefold() for r in self.rows) != 1:
            raise ValueError('同名实验指向多个来源，拒绝归档')
        self.rows = matches

    def px4(self):
        # Batch.aircraft 已核验板端现存 ULog。此入口不打开 USB，也不经 MAVROS 访问飞控。
        pass


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog='python3 -m scripts.flight_archive', allow_abbrev=False,
        description='着地上锁、结束录包和任务会话后，归档板端已封包的单趟实验。只取现有副本。',
        epilog='退出码 0 表示完成，3 表示主包已保存但仍有待补项，1 表示失败，2 表示参数无效。')
    parser.add_argument('--root', help='KIOXIA 上的 Log analysis 目录')
    parser.add_argument('--host', help='板端 SSH 别名')
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--list', action='store_true', help='只列出可用实验')
    mode.add_argument('--run', action='append', metavar='ID', help='完整实验 ID、唯一趟次号或列表编号（至少 8 位）')
    args = parser.parse_args(argv)
    if args.run and (len(args.run) != 1 or not (RUN.fullmatch(args.run[0]) or re.fullmatch('[a-f0-9]{8,32}', args.run[0]))):
        parser.error('--run 仅接受一个完整实验 ID 或 8 至 32 位十六进制编号')
    def update(**fields):
        if fields.get('message') and not fields.get('done'):
            print(fields['message'], file=sys.stderr, flush=True)

    try:
        lib, host = settings(args)
        check = idle_check(host)
        check()
        batch = SingleRun(lib, Board(host, check, update), update, check)
        with nullcontext() if args.list else lib.lock():
            state, message = batch.run('history' if args.list else 'retry', '' if args.list else args.run[0])
        if args.list:
            print('列表编号\t趟次号\t实验 ID\t主包\tULog')
            for row in batch.rows:
                print(row['id'][:8], row['trip'] or '—', row['run'] or row['name'], row['bag'], row['ulog'], sep='\t')
            print(message)
            return 0
        row, = batch.rows
        if row['state'] == 'failed':
            print('归档失败', row['run'], row['note'], file=sys.stderr)
            return 1
        print(row['run'], row['bag'], 'ULog', row['ulog'], '车包', row['ugv'], '录包质量', row['quality'], row['note'])
        folder = lib.logs / row['run']
        print(folder)
        report = folder / '参数表.md'
        if not row.get('report_note') and not report.is_symlink() and report.is_file():
            print(report)
        return 0 if state == 'done' and not row.get('report_note') else 3
    except KeyboardInterrupt:
        print('归档已中断，已核验的文件保留', file=sys.stderr)
        return 130
    except Exception as exc:
        print('归档停止，' + (str(exc)[:250] or type(exc).__name__), file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
