"""Review IDs index observations. Only the confirmed event can identify an error."""
from types import MappingProxyType

ERROR_POLICY_VERSION = 3
AIRBORNE = frozenset(('TAKEOFF', 'ROUTE', 'HOVER', 'LAND_REQUEST', 'LANDING'))

# Original symbols are decoded only while reviewing historical records.
V2_NAMES = MappingProxyType({
    'E01': '定位与状态估计失效',
    'E02': '飞控通信失效',
    'E04': '飞行路径或高度越界',
    'E05': '避障不可用',
    'E06': '控制参考非法',
    'E07': '控制权丢失',
    'E08': '控制流失效',
    'E09': '触地异常',
    'E10': '小车碰撞风险',
    'E11': '车顶偏心恢复失败'
})
LEGACY_ERROR_NAMES = MappingProxyType(dict(V2_NAMES, E01='主定位失效', E02='飞控或估计失效', E03='空中对齐失锁'))
OLD_WARNS = MappingProxyType({
    'W01': ('阶段或动作超时', 'D23 D24 D26 D27 D29 F29 F31 F32 G17 M24 M29 P09 P18 P24 S27'),
    'W02': ('阶段切换或控制请求被拒', 'D03 D16 D18 D20 D21 D22 D25 D28 F01 F13 F18 F19 G07 G10 G16 G18 G19 G20 M03 M21 M27 M28 S11 X20 X21'),
    'W03': ('协同或参考链路退化', 'D07 D09 F20 F21 F22 F23 F24 F28 L10 L11 L15 L16 L17 M11 M13 M14 M25 M26'),
    'W04': ('绞盘通信或运行故障', 'J14 J15 J16'),
    'W05': ('载荷或数据落盘失败', 'O03 O07 S20 S22'),
})

# Sources describe where to investigate. Runtime decisions always use explicit evidence.
ERRORS = MappingProxyType({
    '0101': ('定位断流', 'P05 L02'),
    '0102': ('定位数据或参考失效', 'P02 G05'),
    '0103': ('状态估计失效', 'G11 L05'),
    '0201': ('飞控连接失效', 'D10 D11'),
    '0301': ('控制指令流失效', 'G14 G10 M25'),
    '0302': ('控制指令失效', 'G13 P25 P26'),
    '0303': ('控制时钟异常', 'G08 G09'),
    '0401': ('自动控制权丢失', 'D15'),
    '0402': ('控制权冲突', 'G06'),
    '0501': ('安全活动区域失守', 'F17 P14'),
    '0601': ('路径规划器失效', 'P23'),
    '0701': ('碰撞安全失效', 'M10 F03 P15 F27'),
    '0702': ('避障功能失效', 'P04 F28'),
    '0801': ('动作执行失控', 'G23 G24'),
    '0802': ('机车协同安全失效', 'F30 S05 S08 S10 M04'),
})
WARNS = MappingProxyType({
    '0104': ('疑似定位跳变', 'P02'),
    '0105': ('多源定位一致性异常', 'G04 G05'),
    '0106': ('定位更新间隔异常', 'P05 L02 F20 F21 F22 F23 F24 L15 L16 L17 M13 M14 M26'),
    '0107': ('辅助重定位异常', 'D07 D09 L10 L11'),
    '0202': ('飞控通信异常', 'D10 D12'),
    '0304': ('控制指令更新间隔异常', 'G14 G10 M25'),
    '0305': ('控制指令数值异常', 'G13 P25 P26'),
    '0403': ('控制权复核异常', 'G07'),
    '0502': ('接近安全区域边界', 'F17'),
    '0503': ('目标或参考指令越界', 'P14'),
    '0602': ('规划器心跳异常', 'P23'),
    '0603': ('有效路径规划超时', 'P18'),
    '0604': ('轨迹验证异常', 'P24'),
    '0703': ('避障制动触发', 'P15 F27 M10 F03'),
    '0704': ('避障数据异常', 'P04 F28 M11'),
    '0803': ('动作执行超时', 'D23 D24 D26 D27 D29 F29 F31 F32 G17 M24 M29 P09 S27'),
    '0804': ('动作执行偏差', 'F01 F06 F07 F15 F25 F30 S02 S03 S05 S08 G23 M04'),
    '0805': ('动作请求异常', 'D03 D16 D18 D20 D21 D22 D25 D28 F13 F18 F19 G16 G18 G19 G20 M03 M21 M27 M28 S10 S11 X20 X21'),
    '0901': ('绞盘通信异常', 'J14 J15'),
    '0902': ('绞盘控制异常', 'J16 J04 J05 J09 J12'),
    '1001': ('数据完整性异常', 'O03 O07 S20 S22'),
})
INFOS = MappingProxyType({
    'I01': ('关键未就绪阻塞', 'A07 A13 A17 D01 D02 D04 D05 D19 F02 F08 F12 L12 M01 M02 M20'),
    'I02': ('人工接管或主动取消', 'D14 J17'),
    'I03': ('车顶慢降偏心重试', 'S09'),
})
# For test7 M23 describes nominal XY/yaw and remaining length after a valid stop.
# Neither this measurement nor 1001 authorizes a control action. Live parking,
# M21 arrival evidence and the running controller's corridor remain independent.
OFFLINE_METRICS = frozenset(
    'F14 F16 F26 M05 M15 M16 M17 M18 M19 M22 M23 P10 S04 S07 S24 S26 X17'.split())

ERROR_NAMES = MappingProxyType({code: entry[0] for code, entry in ERRORS.items()})
LEVELS = MappingProxyType({code: level for level, group in
                           (('ERROR', ERRORS), ('WARN', WARNS), ('INFO', INFOS)) for code in group})
REVIEW_IDS = frozenset('%s%02d' % (prefix, i) for prefix, count in
                       dict(A=18, D=29, F=32, G=24, J=18, L=25, M=29, O=8, P=26, S=27, X=21).items()
                       for i in range(1, count+1))


def _sources(group):
    return MappingProxyType({src: code for code, (_, sources) in group.items() for src in sources.split()})


PRIMARY = _sources(ERRORS)
WARN_BY_SOURCE = _sources(WARNS)
OLD_WARN_BY_SOURCE = _sources(OLD_WARNS)
INFO_BY_SOURCE = _sources(INFOS)
PNC_FAULTS = MappingProxyType({
    'brake_map': ('0701', 'M10'), 'other_command': ('0402', 'G06'),
    'second_path': ('0402', 'G06'), 'lost': ('0103', 'L05'),
    'localization': ('0103', 'L05'), 'pose_timeout': ('0101', 'L02'),
    'map_change': ('0102', 'G05'), 'unexpected_velocity': ('0801', 'G23'),
    'heartbeat': ('0301', 'M25'), 'output_unavailable': ('0301', 'G14'),
    'control_gap': ('0301', 'G14'), 'control_overrun': ('0301', 'G14'),
})


def review_error_names(policy_version):
    return {1: LEGACY_ERROR_NAMES, 2: V2_NAMES, 3: ERROR_NAMES}.get(policy_version, {})


def can_abort(code):
    return isinstance(code, str) and code in ERRORS


def error_event(code, reason):
    if not can_abort(code):
        raise ValueError('未注册的 ERROR 编号 ' + str(code))
    return dict(code=code, level=LEVELS[code], name=ERROR_NAMES[code], reason=reason)


def normalize_warn_code(code, version=ERROR_POLICY_VERSION):
    group, sources = (OLD_WARNS, OLD_WARN_BY_SOURCE) if version in (1, 2) else (WARNS, WARN_BY_SOURCE)
    return (code, '') if code in group else (sources.get(code), code)


def review_level(source, initial=None):
    """Index only. A source can report a warning and a separately confirmed failure."""
    return (WARN_BY_SOURCE.get(source) or INFO_BY_SOURCE.get(source) or PRIMARY.get(source)
            or ('OFFLINE' if source in OFFLINE_METRICS else 'DROP'))
