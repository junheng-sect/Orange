"""仅板端联网预览调用。原 ID 不能区分原 mnpq 和 B-clear，须核实车上的文件内容。"""
import shlex

from map_manager.site import REPLACEMENT_SHA, ROOT
from tools.ugv.robot_ssh import RobotSshClient, UgvBagError
from .registration import PREFIX


def verify_replacement():
    from tether_config import resolve_ugv_ws_urls

    # 固定只读命令，不接受任务或绑定文件传入路径。无响应或内容变化均拒绝预览。
    paths = [PREFIX+'.'+ext for ext in REPLACEMENT_SHA]
    command = 'sha256sum -- ' + ' '.join(shlex.quote(p) for p in paths)
    for endpoint in resolve_ugv_ws_urls(None, ROOT):
        try:
            status, data = RobotSshClient(endpoint).run(command)
        except UgvBagError:
            continue
        expected = [sha+'  '+path for sha, path in zip(REPLACEMENT_SHA.values(), paths)]
        if status or data.splitlines() != expected:
            raise ValueError('双走廊车图三件套与 B-clear 指纹不符，请重新核验地图')
        return
    raise ValueError('无法读取 M65 双走廊地图，请检查连接后重新预览')
