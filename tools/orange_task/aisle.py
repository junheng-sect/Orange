"""双廊终端发行件。仅本机安装的两份完整签名任务可以申请原 ID 执行。"""
from pathlib import Path

from . import archive, plan
from map_manager.site import BCLEAR, MNPQ_MAP
from map_manager.validator import digest

# V4 终端版 1.2.1。对整个规范任务做摘要，含场地、地图、策略、每站航点和版本。旧预览件不能以同名替换。
RELEASES = {
    'D05': 'b0fee13a7e83cc807d050db20d3a18015ab3c2d67f165592132b08e0809008ad',
    'D06': 'abdf77287fab08feee4c03fcb2a45fa33f6d0d667aa061a6413179d12e581a24',
}


def code_for(task):
    code = task['id'].split('-')[-1]
    if code in RELEASES and digest(task) == RELEASES[code]:
        return code
    return None


def read_release(code):
    if code not in RELEASES:
        raise ValueError('未知双廊终端任务')
    path = Path.home()/'.config/orange-task/terminal'/(code+'.orangetask')
    with path.open('rb') as stream:
        task = archive.verify(stream.read(archive.MAX_ARCHIVE+1))
    if code_for(task) != code:
        raise ValueError(code+' 终端任务版本或内容不符，不可使用离线预览件')
    return plan.prepare(task, signed=True)


def check_start(code, body, task):
    """只从进程内终端调用。JSON RPC 和 Monitor 仍执行原预览限制。"""
    from . import live_map
    signed = read_release(code)
    if (signed != task or body.get('siteId') != BCLEAR or body.get('switchMap') is not False
            or body.get('levelEv') is not True or body.get('profile') != 'ugv'
            or (body.get('levelFlight') or {}).get('importDigest') != RELEASES[code]):
        raise ValueError('双廊终端任务与本趟绑定不符')
    site = plan.task_site(signed)
    if site.ugv['map_id'] != MNPQ_MAP:
        raise ValueError('双廊终端须使用已核验的 B-clear 原 ID 绑定')
    live_map.verify_active()
