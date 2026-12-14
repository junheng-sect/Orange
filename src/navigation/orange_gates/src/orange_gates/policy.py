"""Review IDs index observations. Only the confirmed event can identify an error."""
from types import MappingProxyType

ERROR_POLICY_VERSION = 2

# title, confirmed evidence, response, original review IDs
ERRORS = MappingProxyType({
    'E01': ('定位与状态估计失效', '定位无效、PX4 估计无效或 LIO/PX4 配对、对齐异常',
            '停止依赖失效估计的自动运动，对齐失效时撤销对齐', 'P02 P05 L02 L05 G05 G11'),
    'E02': ('飞控通信失效', '飞控明确断连、心跳或必要反馈缺失、过期',
            '停止自动任务，现场核实飞控实际状态', 'D10 D11 D12'),
    'E04': ('飞行路径或高度越界', '执行路径占据、越界或超出室内限高', '阻止危险航段', 'P14 F17 F27'),
    'E05': ('避障不可用', 'EGO 紧急制动、规划心跳或空中避障点云失效', '制动并停止自动运动', 'P04 P15 P23'),
    'E06': ('控制参考非法', '非有限指令、动力学超限、轨迹瞬跳', '拒绝危险指令', 'G13 P25 P26'),
    'E07': ('控制权丢失', '连接正常时非预期退出 OFFBOARD 或真实竞争发布者', '让权，不自动抢回', 'D15 G06'),
    'E08': ('控制流失效', '所需控制指令断流或 ROS 时钟异常', '制动，拒绝失效指令', 'G08 G09 G14'),
    'E09': ('触地异常', '下钻、下压异常或触地、上锁确认超时', '停止异常下降，禁止自动复飞', 'G23 G24'),
    'E10': ('小车碰撞风险', '小车或载机扫掠体命中障碍或越界', '急停并确认车况，飞机受控等待接管', 'M10 F03'),
    'E11': ('车顶偏心恢复失败', '偏心且无法安全恢复，或重试用尽', '暂停下降，允许悬停时维持监护等接管', 'F30 S05 S08 S10'),
})
# Only for offline reconstruction. Retired codes must never authorize a runtime abort.
ERROR_NAMES = MappingProxyType({code: entry[0] for code, entry in ERRORS.items()})
LEGACY_ERROR_NAMES = MappingProxyType(dict(ERROR_NAMES, E01='主定位失效', E02='飞控或估计失效', E03='空中对齐失锁'))
PRIMARY = {source: code for code, (_, _, _, ids) in ERRORS.items() for source in ids.split()}
AIRBORNE = frozenset(('TAKEOFF', 'ROUTE', 'HOVER', 'LAND_REQUEST', 'LANDING'))


def review_error_names(policy_version):
    return LEGACY_ERROR_NAMES if policy_version == 1 else ERROR_NAMES


# Shared by track_lap and scan_transfer. Only explicit faults in the active session.
PNC_FAULTS = MappingProxyType({
    'brake_map': ('E10', 'M10'),
    'other_command': ('E07', 'G06'), 'second_path': ('E07', 'G06'),
    'heartbeat': ('E08', 'G08'), 'no_heartbeat': ('E08', 'G08'),
    'output_unavailable': ('E08', 'G08'), 'control_gap': ('E08', 'G08'),
    'control_overrun': ('E08', 'G08'),
})


def error_event(code, reason):
    if code not in ERRORS:
        raise ValueError('未注册的 ERROR 编号 ' + str(code))
    return dict(code=code, name=ERRORS[code][0], reason=reason)


def can_abort(code):
    """Only an explicit, registered ERROR may request automatic termination.

    A review source such as F27 is not, by itself, evidence of a fault.
    """
    return isinstance(code, str) and code in ERRORS


# Warnings report a condition. The guarded action may still need fresh evidence.
# M27 covers pending authorization. Losing the fixed P (test6) or P2 (test7)
# parking reference invalidates the landing target, including during descent.
WARNS = MappingProxyType({
    'W01': ('阶段或动作超时', 'D23 D24 D26 D27 D29 F29 F31 F32 G17 M24 M29 P09 P18 P24 S27'),
    'W02': ('阶段切换或控制请求被拒', 'D03 D16 D18 D20 D21 D22 D25 D28 F01 F13 F18 F19 G07 G10 G16 G18 G19 G20 M03 M21 M27 M28 S11 X20 X21'),
    'W03': ('协同或参考链路退化', 'D07 D09 F20 F21 F22 F23 F24 F28 L10 L11 L15 L16 L17 M11 M13 M14 M25 M26'),
    'W04': ('绞盘通信或运行故障', 'J14 J15 J16'),
    'W05': ('载荷或数据落盘失败', 'O03 O07 S20 S22'),
})
INFOS = MappingProxyType({
    'I01': ('关键未就绪阻塞', 'A07 A13 A17 D01 D02 D04 D05 D19 F02 F08 F12 L12 M01 M02 M20'),
    'I02': ('人工接管或主动取消', 'D14 J17'),
    'I03': ('车顶慢降偏心重试', 'S09'),
})
# For test7 M23 describes nominal XY/yaw and remaining length after a valid stop.
# Neither this measurement nor W05 authorizes a control action. Live parking,
# M21 arrival evidence and the running controller's corridor remain independent.
OFFLINE_METRICS = frozenset(
    'F06 F07 F14 F15 F16 F25 F26 G04 M05 M15 M16 M17 M18 M19 M22 M23 P10 S02 S03 S04 S07 S24 S26 X17'.split())
WARN_BY_SOURCE = {src: code for code, (_, sources) in WARNS.items() for src in sources.split()}
INFO_BY_SOURCE = {src: code for code, (_, sources) in INFOS.items() for src in sources.split()}


def normalize_warn_code(code):
    if code in WARNS:
        return code, ''
    return WARN_BY_SOURCE.get(code), code


def review_level(source, initial=None):
    """The review is descriptive. Never infer a confirmed runtime error from a review ID."""
    return (PRIMARY.get(source) or WARN_BY_SOURCE.get(source) or INFO_BY_SOURCE.get(source)
            or ('OFFLINE' if source in OFFLINE_METRICS else 'DROP'))
