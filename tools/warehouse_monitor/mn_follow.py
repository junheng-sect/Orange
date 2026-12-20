"""Mac 端点 1 启动入口。默认只读，显式 --start-base 也仅启动受管底座。"""
import argparse
from http.client import HTTPConnection
import json
import sys
import time
import uuid
import webbrowser

SITE = 'mn_follow'
HOST = '127.0.0.1:8765'
URL = 'http://'+HOST+'/stack?siteId='+SITE


def request(path, body=None):
    conn = HTTPConnection(HOST, timeout=10)
    try:
        headers = {'Content-Type':'application/json', 'Origin':'http://'+HOST}
        conn.request('GET' if body is None else 'POST', path,
                     None if body is None else json.dumps(body), headers)
        response = conn.getresponse()
        result = json.load(response)
        if response.status >= 400:
            raise RuntimeError(result.get('error') or response.reason)
        return result
    finally:
        conn.close()


def prepare(stack, data):
    site = data['site']
    if (not stack.get('online') or stack.get('pending') or stack.get('active')
            or stack.get('profile') or stack.get('state') != 'stopped' or not stack.get('canOperate')):
        raise RuntimeError('监控离线、忙碌或底座已启动，请到网页核对状态')
    if (not site or not site['cacheOk'] or site['siteId'] != SITE or not site.get('roofOnly')
            or site['taskIds'] != ['uav_mn_follow'] or stack['protocol'] != data['protocol']):
        raise RuntimeError('点 1 自动场地、机图缓存或任务版本不符')
    actual = stack.get('actualMap')
    if not actual or (actual['mapId'],actual['floorId']) != (site['ugvMapId'],site['floorId']):
        raise RuntimeError('地图 2 或楼层未匹配，命令行不自动切图')
    return dict(protocol=data['protocol'], session=stack['session'], id=uuid.uuid4().hex,
                profile='ugv', siteId=SITE, siteSignature=site['siteSignature'],
                siteRevision=site['revision'], observedMap=actual, switchMap=False, confirmed=True)


def snapshot():
    # 网页监控在没有访问时暂停轮询。只读请求唤醒它，启动请求不做重试。
    for _ in range(12):
        stack = request('/api/stack')
        if stack.get('online') and stack.get('actualMap'):
            break
        time.sleep(.5)
    return prepare(stack, request('/tasks?siteId='+SITE))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start-base', action='store_true', help='确认后启动受管车载底座，不派发飞行任务')
    args = parser.parse_args()
    print(URL)
    body = snapshot()
    print('点 1 自动跟随 · 地图 2 匹配。仍需底座核验实际车位与重定位。')
    if not args.start_base:
        print('只读检查结束，未启动设备。')
        return
    print('底座检查通过后绞盘会自动收线。确认点 1 驻车、无人机着地上锁、CH6 低位和现场净空。')
    if input('输入 YES 启动车载底座，其他输入取消 > ').strip() != 'YES':
        return
    # 用户阅读提示时可能跨越监控轮询或板端重连。复核原会话，不重试写请求。
    current = snapshot()
    if dict(current, id=body['id']) != body:
        raise RuntimeError('会话或场地已变化，请重新核实')
    request('/api/stack/up', body)
    print('已请求启动底座。请在网页等待就绪，再手动准备并确认派发。')
    webbrowser.open(URL)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError, EOFError) as error:
        sys.exit(f'操作未确认，请在网页核实，勿重复发送。{error}')
