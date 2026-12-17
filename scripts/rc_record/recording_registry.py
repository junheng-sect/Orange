"""读受信任的本地专题配置。板端与离线分析共用，无 ROS / NumPy 依赖。"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re

import yaml

PROFILES = Path(__file__).with_name('profiles')
SOURCES = {'@ulog': '配对 ULog', '@flight': '任务记录 JSON', '@goal': '航点记录 JSON', '@car': '已对时 M65 车包'}
CLOUDS = {'/livox/lidar', '/cloud_registered', '/drone_nav/cloud', '/uav/_ego/cloud'}
BUILTINS = {'flight', 'tether', 'control', 'degeneracy'}
IDENT = re.compile(r'[a-z][a-z0-9_]*')
LARGE = {'sensor_msgs/PointCloud2', 'livox_ros_driver2/CustomMsg', 'sensor_msgs/Image', 'sensor_msgs/CompressedImage'}
TASK_CLASSES = {'always', 'raw', 'mavros', 'flight', 'imu', 'lio', 'tether', 'car', 'motion', 'follow', 'nav'}


class _Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value) or not all(isinstance(k, str) for k in result):
            raise ValueError('第 %d 行附近有重复或非字符串的键' % (node.start_mark.line + 1))
        return result


def _check(ok, where):
    if not ok:
        raise ValueError('专题配置无效：' + where)


def _names(values):
    return isinstance(values, list) and all(isinstance(v, str) and v.strip() for v in values)


def alternatives(value):
    return [value] if isinstance(value, str) else value


def inputs(spec):
    return {v for x in spec['required'] for v in alternatives(x)} | set(spec['optional'])


def _topic(key, raw):
    _check(re.fullmatch(r'/[a-zA-Z][a-zA-Z0-9_/]*', key) and isinstance(raw, dict), key)
    _check(not set(raw) - {'type', 'label', 'record', 'latched', 'hz', 'required_for', 'source'}, key)
    item = dict(dict(record=False, latched=False, hz=0, label=key, required_for=[], source='bag'), **raw)
    _check(isinstance(item.get('type'), str) and re.fullmatch(
        r'[a-zA-Z][a-zA-Z0-9_]*/[A-Za-z][a-zA-Z0-9_]*', item['type']), key + ' 消息类型')
    _check(type(item['hz']) in (float, int) and math.isfinite(item['hz']) and item['hz'] >= 0,
           key + ' hz')
    _check(item['source'] in ('bag', 'car') and isinstance(item['label'], str)
           and _names(item['required_for']) and all(type(item[k]) is bool for k in ('record', 'latched')), key)
    _check(all(tag in TASK_CLASSES or re.fullmatch('task:[a-z0-9_.-]+', tag)
               for tag in item['required_for']), key + ' 未知任务类别')
    _check(not item['record'] or (item['source'] == 'bag' and key not in CLOUDS and item['type'] not in LARGE),
           key + ' 车包、图像、点云不能自动加入机包')
    return item


def _section(key, raw, topics):
    _check(IDENT.fullmatch(key) and isinstance(raw, dict), key)
    fields = {'name', 'module', 'groups', 'description', 'hint', 'required', 'optional', 'partial', 'ulog', 'plots'}
    _check(not set(raw) - fields, key + ' 含未知键 ' + str(set(raw) - fields))
    spec = dict(dict(description='', hint='', optional=[], partial=[], ulog=[], plots=[]), **raw)
    _check(all(isinstance(spec.get(k), str) for k in ('name', 'module', 'description', 'hint'))
           and spec['name'].strip() and IDENT.fullmatch(spec['module']), key + ' 名称或模块')
    _check(_names(spec.get('groups')) and spec['groups'], key + ' 图表分组')
    _check(isinstance(spec.get('required'), list) and
           all(alternatives(x) and _names(alternatives(x)) for x in spec['required']), key + ' required')
    for field in ('optional', 'partial', 'ulog'):
        _check(_names(spec[field]), key + ' ' + field)
    deps = inputs(spec)
    absent = deps - set(topics) - set(SOURCES)
    _check(deps and not absent, key + ' 未登记的数据源 ' + ', '.join(sorted(absent)))
    _check(set(spec['partial']) <= deps, key + ' partial 必须是已声明的输入')
    _check(all(re.fullmatch('[a-z0-9_]+', k) for k in spec['ulog']) and
           (not spec['ulog'] or '@ulog' in deps), key + ' ULog 依赖')
    _check(isinstance(spec['plots'], list) and bool(spec['plots']) == (spec['module'] == 'fields'),
           key + ' 字段绘图请用 module: fields 并声明 plots')
    for plot in spec['plots']:
        _check(isinstance(plot, dict) and not set(plot) - {'topic','title','unit','fields'} and
               plot.get('topic') in deps and plot.get('topic') in topics and
               isinstance(plot.get('title'), str) and isinstance(plot.get('unit', ''), str) and
               isinstance(plot.get('fields'), dict) and plot['fields'] and
               all(re.fullmatch(r'[a-zA-Z][a-zA-Z_0-9]*(?:\.[a-zA-Z][a-zA-Z_0-9]*)*', path)
                   and isinstance(label, str) for path, label in plot['fields'].items()), key + ' plots')
    if spec['module'] not in BUILTINS:
        _check(all(d in topics and topics[d]['source'] == 'bag' and topics[d]['type'] not in LARGE
                   for d in deps), key + ' 扩展模块仅支持轻量机包消息')
    return spec


def load_profiles(folder=PROFILES):
    """合并前校验，文件之间允许引用已登记的话题，禁止覆盖。"""
    topics, raw_sections, timeline = {}, {}, []
    for path in sorted(Path(folder).glob('*.yaml'), key=lambda p: (p.name != 'base.yaml', p.name != 'builtins.yaml', p.name)):
        try:
            data = yaml.load(path.read_text(encoding='utf8'), Loader=_Loader)
            _check(isinstance(data, dict) and data.get('schema_version') == 1 and not
                   set(data) - {'schema_version', 'topics', 'sections', 'timeline'}, 'schema_version 或未知键')
            for name, records in (('topics', topics), ('sections', raw_sections)):
                _check(isinstance(data.get(name, {}), dict), name)
                for key, spec in data.get(name, {}).items():
                    _check(key not in records, key + ' 重复定义')
                    records[key] = _topic(key, spec) if name == 'topics' else spec
            if 'timeline' in data:
                _check(not timeline and _names(data['timeline']), 'timeline')
                timeline = data['timeline']
        except (ValueError, TypeError, yaml.YAMLError) as exc:
            raise ValueError('%s · %s' % (path.name, exc)) from exc
    _check(topics and raw_sections and timeline and set(timeline) <= set(topics), '缺少基础话题、专题或公共时间轴')
    sections = {k: _section(k, v, topics) for k, v in raw_sections.items()}
    occupied = set()
    for key, spec in sections.items():
        _check(spec['module'] in BUILTINS or not occupied.intersection(spec['groups']), key + ' 图表分组冲突')
        occupied.update(spec['groups'])
    return topics, sections, tuple(timeline)


TOPICS, SECTIONS, TIMELINE = load_profiles()
FINGERPRINT = hashlib.sha256(json.dumps([TOPICS, SECTIONS, TIMELINE], ensure_ascii=False).encode()).hexdigest()


def normalize(sections):
    if sections is None:
        return tuple(SECTIONS)
    if not isinstance(sections, (list, tuple, set, frozenset)) or not sections:
        raise ValueError('请至少勾选一个分析项目')
    if any(not isinstance(s, str) or s not in SECTIONS for s in sections):
        raise ValueError('分析范围含未知项目，请刷新页面')
    return tuple(key for key in SECTIONS if key in sections)


def section_inputs(sections):
    return set().union(*(inputs(SECTIONS[k]) for k in sections))


def recording_topics(sections=None):
    allowed = None
    if sections is not None:
        # Keep sync even when reviewing bag-only sections so later ULog pairing is possible.
        allowed = section_inputs(normalize(sections)) | set(TIMELINE) | {'/mavros/timesync_status'}
    return [k for k, v in TOPICS.items() if v['record'] and (allowed is None or k in allowed)]


def recording_plan(sections):
    keys = normalize(sections)
    deps = section_inputs(keys)
    names = recording_topics(sections)
    manual = [t for t in TOPICS if t in deps and t not in names and TOPICS[t]['source'] == 'bag']
    return dict(sections=keys, variable='RC_RECORD_SECTIONS=' + ','.join(keys) if sections is not None else '',
                topics=[dict(topic=t, type=TOPICS[t]['type'], latched=TOPICS[t]['latched']) for t in names],
                manual=manual, external=[label for k, label in SOURCES.items() if k in deps],
                registry_sha256=FINGERPRINT)


def _task_classes(name):
    raw = name == 'raw' or name.endswith('_raw')
    standalone = name == 'handheld'
    lidar_only = name.startswith('debug_lidar') or (name.startswith('mapping') and not name.endswith('_rc'))
    mavros = not raw and not lidar_only
    flight = mavros and not standalone
    sdk_car = name in ('continuous_follow', 'inspection_shuttle')
    tether = flight and (sdk_car or name.startswith(('tether_', 'handfly_winch')))
    car = tether and (sdk_car or bool(re.match(r'tether_test[2-7](?:_|$)', name)))
    follow = car and bool(re.match(r'tether_test[5-7](?:_|$)', name))
    nav = flight and (sdk_car or bool(re.match(
        r'(?:tether_test[1-7](?:_|$)|test(?:[1-9]|10|11)$|test_indoor|mission_|inspection)', name)))
    flags = dict(always=True, raw=raw, mavros=mavros, flight=flight, imu=not standalone,
                 lio=not standalone and not raw, tether=tether, car=car, motion=follow or sdk_car,
                 follow=follow, nav=nav)
    return {k for k, enabled in flags.items() if enabled} | {'task:' + name}


def quality_rules(prefix, requested=(), sections=None):
    name = str(prefix or '').lower()
    tags = _task_classes(name)
    selected = set(recording_topics(sections)) if sections is not None else None
    mandatory = {v for key in normalize(sections) for v in SECTIONS[key]['required'] if isinstance(v, str)
                 } if selected is not None else set()
    rules = {}
    for topic, info in TOPICS.items():
        if info['source'] != 'bag':
            continue
        if not (info['hz'] or info['required_for'] or topic in mandatory):
            continue
        if topic.startswith('/tether_test') and topic.split('/')[1] != name:
            continue
        if topic in CLOUDS:
            if topic not in requested and not (topic == '/livox/lidar' and ('raw' in tags or selected is None)):
                continue
        elif selected is not None and topic not in selected:
            continue
        required = (bool(tags.intersection(info['required_for'])) or (topic in CLOUDS and topic in requested)
                    or (topic in mandatory and topic != '/mavros/setpoint_raw/local'))
        rules[topic] = dict(label=info['label'], hz=float(info['hz']), required=required)
    return rules


def main():
    parser = argparse.ArgumentParser(description='离线检查录包与分析专题配置')
    parser.add_argument('--sections', nargs='+', choices=list(SECTIONS), help='只预览这些专题的录制清单')
    parser.add_argument('--prefix', default='flight', help='任务前缀')
    parser.add_argument('--json', action='store_true', help='输出可供脚本读取的清单')
    args = parser.parse_args()
    plan = recording_plan(args.sections)
    if args.json:
        print(json.dumps(dict(plan, quality=quality_rules(args.prefix, sections=args.sections)),
                         ensure_ascii=False, indent=2))
        return
    print('配置 %s · %d 个专题' % (FINGERPRINT[:12], len(SECTIONS)))
    for key, spec in SECTIONS.items():
        print('  %-16s %s' % (key, spec['name']))
    rules = quality_rules(args.prefix, sections=args.sections)
    for topic in recording_topics(args.sections):
        rule = rules.get(topic, {})
        print('%s  %-42s %s' % ('必录' if rule.get('required') else '订阅', topic, TOPICS[topic]['type']))
    if plan['variable']:
        print(plan['variable'])
    if plan['manual']:
        print('未自动订阅的可选输入', '、'.join(plan['manual']))
    if plan['external']:
        print('配套文件', '、'.join(plan['external']))


if __name__ == '__main__':
    main()
