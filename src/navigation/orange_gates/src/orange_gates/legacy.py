"""Historical dictionaries for existing journal readers only."""
from types import MappingProxyType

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
V3_ERRORS = MappingProxyType({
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
V3_WARNS = MappingProxyType({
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

V3_NAMES = MappingProxyType({k: v[0] for k, v in V3_ERRORS.items()})
INFO_BY_SOURCE = {s: k for k, (_, sources) in INFOS.items() for s in sources.split()}


def warning_group(version):
    return {1: OLD_WARNS, 2: OLD_WARNS, 3: V3_WARNS}.get(version, {})


def normalize_warning(code, version):
    group = warning_group(version)
    if code in group:
        return code, ''
    return next(((k, code) for k, (_, ids) in group.items() if code in ids.split()), (None, code))
