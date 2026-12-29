"""双廊终端发行件。仅本机安装且摘要匹配的完整签名任务可以申请原 ID 执行。"""
from pathlib import Path

from . import archive, plan
from map_manager.site import BCLEAR, MNPQ_MAP
from map_manager.validator import digest
from tools.uav.mn_pace import D05S2C3, D05S2C3_DIGEST, D05S2C3T, D05S2C3T_DIGEST, EXPERIMENT, TIMED

# 对整个规范任务做摘要，含场地、地图、策略、每站航点和版本。旧预览件不能以同名替换。
RELEASES = {
    'D05': 'b189b3f19ed5bddf0148652cbb85f237f74c8ee029eff551cf64ecc8c247953b',
    D05S2C3: D05S2C3_DIGEST,
    D05S2C3T: D05S2C3T_DIGEST,
    'D06': '90274185ebe6275ef84e4c88f48da8e7a558aa3b3d5fefc6a24b15d7bd46a0d4',
}


def code_for(task):
    code = task['id'].split('-')[-1]
    if code in RELEASES and digest(task) == RELEASES[code]:
        return code
    return None


def d05_experiment(standard):
    """由已验签的 D05 生成独立实验件，站序、逐点时间及策略绑定保持一致。"""
    if code_for(standard) != 'D05':
        raise ValueError('须使用当前 D05 终端发行件')
    task = dict(standard, id='1228-D05S2C3', version='1.2.8',
                name='D05S2C3 双走廊 · V4 七层 · 终端 · 同列升降 S2 · 直行与随动 C3',
                pace=EXPERIMENT.as_dict())
    return plan.prepare(task, signed=True)


def d05_timed(experiment):
    """只从 1.2.8 签名源派生，显式修改每列第 2 至 6 点，保留原版供回退。"""
    if code_for(experiment) != D05S2C3:
        raise ValueError('D05S2C3T 须从当前 D05S2C3 终端发行件派生')
    stations = [dict(s, targets=[dict(p, hover_s=.5 if 1 <= j <= 5 else 1.)
                                 for j, p in enumerate(s['targets'])]) for s in experiment['stations']]
    task = dict(experiment, id='1228-D05S2C3T', version='1.2.9', stations=stations,
                name='D05S2C3T 双走廊 · V4 七层 · 终端 · S2+C3 · 中间点短停与换列优化', pace=TIMED.as_dict())
    return plan.prepare(task, signed=True)


def read_release(code):
    if code not in RELEASES:
        raise ValueError('未知双廊终端任务')
    path = Path.home()/'.config/orange-task/terminal'/(code+'.orangetask')
    with path.open('rb') as stream:
        task = archive.verify(stream.read(archive.MAX_ARCHIVE+1))
    if code_for(task) != code:
        raise ValueError(code+' 终端任务版本或内容不符，不可使用离线预览件')
    return task


def check_start(code, body, task):
    """只从进程内终端调用。JSON RPC 和 Monitor 仍执行原预览限制。"""
    from . import live_map
    signed = plan.prepare(read_release(code), signed=True)
    if (signed != task or body.get('siteId') != BCLEAR or body.get('switchMap') is not False
            or body.get('levelEv') is not True or body.get('profile') != 'ugv'
            or (body.get('levelFlight') or {}).get('importDigest') != RELEASES[code]
            or (body.get('levelFlight') or {}).get('pace') != signed.get('pace')):
        raise ValueError('双廊终端任务与本趟绑定不符')
    site = plan.task_site(signed)
    if site.ugv['map_id'] != MNPQ_MAP:
        raise ValueError('双廊终端须使用已核验的 B-clear 原 ID 绑定')
    live_map.verify_active()
