"""只读 ROS1 主包，输出以主包开始时间为零的单坐标系回放。"""
from bisect import bisect_right
from collections import defaultdict
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from statistics import median

BODY_POSE = "/uav/pose_map"
UAV = "/uav/odom"
POSE = "/uav/pose"
GOAL = "/uav/goal"
ALIGN_GOAL = "/uav/align_goal"
FOLLOW_POSE = "/uav/follow_pose"
FOLLOW = "/uav/follow_target"
CABLE = "/winch/endpoints"
CHANNELS = {"/uav/state", "/winch/state", "/winch/duty", "/winch/distance"}
NAV = "/uav_nav/odom"
ODOM = "/fastlio/odom_world"
RELOC_POSE = "/uav_reloc/pose"
RESULT = "/uav_reloc/result"
STATUS = "/uav_reloc/status"
TARGET = "/uav_nav/roof_follow_command"
UGV = "/ugv/pose_map"
UGV_STATUS = "/map/status"
ENDS = "/tether_winch_control/endpoints"
EXTENDED = "/mavros/extended_state"
STATE = "/mavros/state"
TOPICS = CHANNELS | {BODY_POSE, UAV, POSE, GOAL, ALIGN_GOAL, FOLLOW, FOLLOW_POSE, CABLE, NAV, ODOM, RELOC_POSE, RESULT, STATUS, TARGET, UGV, UGV_STATUS, ENDS,
          EXTENDED, STATE, "/tf_static", "/tf"}
NS = 1_000_000_000
BAD_DATA = (ValueError, TypeError, AttributeError, IndexError, KeyError, OverflowError)


def _xyz(value):
    if len(value) != 3 or not all(math.isfinite(n) for n in value):
        raise ValueError("无效坐标")
    return tuple(float(n) for n in value)


def _point(p):
    return _xyz((p.x, p.y, p.z))


def _unit(q):
    if len(q) != 4 or not all(math.isfinite(n) for n in q):
        raise ValueError("无效四元数")
    norm = math.hypot(*q)
    if abs(norm - 1) > .01:
        raise ValueError("非单位四元数")
    return tuple(n / norm for n in q)


def _quat(q):
    return _unit((q.x, q.y, q.z, q.w))


def _mul(q, r):
    a, b, c, d = q
    x, y, z, w = r
    return (d*x + a*w + b*z - c*y, d*y - a*z + b*w + c*x,
            d*z + a*y - b*x + c*w, d*w - a*x - b*y - c*z)


@dataclass(frozen=True)
class _Transform:
    translation: tuple
    rotation: tuple

    def apply(self, p):
        x, y, z, w = self.rotation
        rotated = _mul(_mul(self.rotation, (*p, 0)), (-x, -y, -z, w))
        return _xyz(tuple(a + b for a, b in zip(self.translation, rotated)))

    def inverse(self):
        x, y, z, w = self.rotation
        q = (-x, -y, -z, w)
        return _Transform(_Transform((0, 0, 0), q).apply(tuple(-v for v in self.translation)), q)

    def matches(self, other):
        return (other is not None and math.dist(self.translation, other.translation) <= 1e-4
                and abs(sum(a*b for a, b in zip(self.rotation, other.rotation))) >= 1 - 1e-8)


IDENTITY = _Transform((0, 0, 0), (0, 0, 0, 1))


def _frame(header):
    return header.frame_id.strip("/")


def _time(msg, fallback):
    stamp = getattr(getattr(msg, "header", None), "stamp", None)
    if stamp and stamp.sec >= 0 and 0 <= stamp.nanosec < NS:
        return int(stamp.sec * NS + stamp.nanosec) or fallback
    return fallback


def _map_name(raw):
    if not isinstance(raw, str):
        return ""
    path = Path(raw)
    name = path.parent.name if path.name == "map_world.pcd" else path.name
    return name if re.fullmatch(r"[A-Za-z0-9_-]{1,160}", name) else ""


def _decode(topic, msg):
    if topic in CHANNELS:
        if topic.endswith("state"):
            return str(msg.data)
        return msg.data if math.isfinite(msg.data) else None
    if topic in (BODY_POSE, UAV, POSE, GOAL, ALIGN_GOAL, FOLLOW, FOLLOW_POSE, NAV, ODOM, UGV, RELOC_POSE):
        pose = msg.pose.pose if topic in (NAV, ODOM, UAV) else msg.pose
        return _frame(msg.header), (_point(pose.position), _quat(pose.orientation))
    if topic == TARGET:
        return _frame(msg.header), (_point(msg.position), _unit((0, 0, math.sin(msg.yaw/2), math.cos(msg.yaw/2))))
    if topic in (ENDS, CABLE):
        if len(msg.poses) != 2:
            raise ValueError("系留端点数量无效")
        return _frame(msg.header), (_point(msg.poses[0].position), _point(msg.poses[1].position))
    if topic == EXTENDED:
        return int(msg.landed_state)
    if topic == STATE:
        return (bool(msg.armed), str(msg.mode)) if msg.connected else None
    if topic == UGV_STATUS and hasattr(msg, "ugv_ready"):
        return bool(msg.ugv_ready)
    value = json.loads(msg.data)
    if topic == UGV_STATUS:
        return all(value.get(key) is not False for key in ("valid", "map_ok", "uav_map_ok", "drone_map_ok", "online"))
    if topic == STATUS:
        valid = value.get("valid") is True and value.get("state") == "LOCALIZED"
    else:
        valid = value.get("ok") is True and value.get("confirmed") is True
    if not valid:
        return None
    key = value.get("map_key")
    version = key if isinstance(key, str) else ""
    transform = None
    if topic == RESULT:
        tf = value["transform"]
        transform = _Transform(_xyz(tf["translation"]), _unit(tf["q_xyzw"]))
    return _map_name(value.get("map") or value.get("map_path")), version, transform


def _read(path, progress, warn):
    # Keep rosbags optional for users who only open the live console.
    import sys
    sys.path.append(str(Path(__file__).resolve().parents[2]))
    from scripts.flight_archive import legacy
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    with path.open("rb") as stream:
        if stream.read(13) != b"#ROSBAG V2.0\n":
            raise ValueError("请选择已封包的 ROS1 bag v2 文件")
    rows = defaultdict(list)
    with AnyReader([path], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
        mapping = legacy.sources(reader.connections)
        connections = [c for c in reader.connections if mapping.get(c.topic) in TOPICS]
        if not connections or not reader.message_count:
            raise ValueError("录包没有支持的无人机或小车位姿话题")
        start, end = int(reader.start_time), int(reader.end_time)
        total = sum(c.msgcount for c in connections)
        for i, (conn, record, raw) in enumerate(reader.messages(connections=connections)):
            if i % 5000 == 0:
                progress(5 + int(70*i / max(1, total)), "解析位姿、系留与飞行状态")
            topic, stamp = mapping[conn.topic], record
            try:
                msg = legacy.normalize(conn.topic, reader.deserialize(raw, conn.msgtype), warn)
                if msg is None:
                    continue
            except Exception:
                warn(f"{topic} 消息解码失败，已跳过损坏的样本")
                rows[topic].append(((record - start) / NS, None))
                continue
            try:
                if topic in ("/tf_static", "/tf"):
                    expected = ("map", "uav_map") if topic == "/tf_static" else ("uav_map", "uav_odom")
                    for tr in msg.transforms:
                        edge = (_frame(tr.header), tr.child_frame_id.strip("/"))
                        if edge != expected and edge != expected[::-1]:
                            continue
                        # Static TF was latched before the start of recording.
                        stamp = start if topic == "/tf_static" else _time(tr, record)
                        tf = _Transform(_point(tr.transform.translation), _quat(tr.transform.rotation))
                        rows[topic].append(((stamp - start)/NS, tf if edge == expected else tf.inverse()))
                    continue
                stamp = _time(msg, record)
                if not start <= stamp < end:
                    warn(f"{topic} 存在超出录包时间窗的消息头，已跳过")
                    continue
                value = _decode(topic, msg)
            except BAD_DATA:
                warn(f"{topic} 有无效数据，对应区间已断开")
                value = None
            rows[topic].append(((stamp - start)/NS, value))
    for samples in rows.values():
        samples.sort(key=lambda pair: pair[0])
    return start, (end - start) / NS, rows


class _Timeline:
    """Look up only past evidence, tracking invalid intervals even between two poses."""

    def __init__(self, samples, ttl=math.inf):
        self.times, self.values, self.ttl = [], [], ttl
        epoch = 0
        for t, value in samples:
            previous = self.values[-1][0] if self.values else None
            changed = (not value.matches(previous)) if isinstance(value, _Transform) else value != previous
            if not self.times or t - self.times[-1] > ttl or changed:
                epoch += 1
            self.times.append(t)
            self.values.append((value, epoch))

    def at(self, t):
        i = bisect_right(self.times, t) - 1
        if i < 0 or t - self.times[i] > self.ttl:
            return None, -1
        return self.values[i]


def _track(rows, topic, frame, project, guard=None, endpoints=False):
    samples = rows.get(topic, [])
    intervals = [b[0] - a[0] for a, b in zip(samples, samples[1:]) if b[0] > a[0]]
    gap = min(.35, 3 * median(intervals)) if intervals else .35
    points = []
    previous = None
    segment = -1
    for t, value in samples:
        if not value or value[0] != frame:
            previous = None
            continue
        tf, epoch = project(t)
        healthy, state = guard.at(t) if guard else (True, 0)
        if tf is None or not healthy:
            previous = None
            continue
        p, q = value[1]
        xyz = tf.apply(p)
        tail = tf.apply(q) if endpoints else _mul(tf.rotation, q)
        if points and points[-1][0] == t:
            points.pop()
        if previous != (epoch, state) or not points or t - points[-1][0] > gap:
            segment += 1
        points.append([t, *xyz, *tail, segment])
        previous = epoch, state
    return points


PHASES = {
    "PREFLIGHT": "预检", "WAIT_ARM": "等待解锁", "COUNTDOWN": "起飞倒计时",
    "OFFBOARD_ENTRY": "切换 OFFBOARD", "TAKEOFF": "起飞", "HOVER": "悬停",
    "ROUTE": "执行航线", "LAND_REQUEST": "请求降落", "LANDING": "降落",
    "DONE": "完成", "ABORTED": "中止", "WAIT_OFFBOARD": "等待 OFFBOARD",
    "RETURN": "返航", "HOLD": "定点等待",
}


def _events(rows, start, duration, flight, goal):
    events = []

    def add(t, label, kind="info"):
        if t is not None and 0 <= t <= duration:
            events.append(dict(t=t, label=label, kind=kind))

    def when(item, *keys):
        for key in keys:
            value = item.get(key)
            if type(value) in (int, float) and math.isfinite(value) and value > 0:
                return (round(value * NS) - start) / NS
        return None

    # An already-airborne first sample is not evidence of takeoff at t=0.
    previous = None
    for t, state in rows.get(EXTENDED, []):
        if state in (1, 2):
            if previous == 1 and state == 2:
                add(t, "飞控确认离地", "takeoff")
            elif previous == 2 and state == 1:
                add(t, "飞控确认着地", "landing")
            previous = state
        elif state not in (3, 4):
            previous = None
    previous = None
    for t, state in rows.get(STATE, []):
        if state and previous:
            if state[0] != previous[0]:
                add(t, "飞控解锁" if state[0] else "飞控上锁")
            if state[1] and state[1] != previous[1]:
                add(t, "飞控模式 · " + state[1])
        previous = state
    previous = None
    for t, value in rows.get("/uav/state", []):
        if value and value != previous:
            add(t, "UAV · " + value, "phase")
        previous = value
    initial = None
    for p in flight.get("phases") or []:
        if not isinstance(p, dict) or not p.get("phase"):
            continue
        phase = str(p["phase"])
        label = PHASES.get(phase, phase)
        t = when(p, "ros", "wall")
        if t is not None and t < 0:
            if initial is None or t >= initial[0]:
                initial = (t, label)
        else:
            add(t, "任务阶段 · " + label, "phase")
    end = when(flight, "end_ros", "end_wall")
    if (initial and (end is None or end >= 0)
            and not any(e["t"] == 0 and e["kind"] == "phase" for e in events)):
        add(0., "开始时 · " + initial[1], "phase")
    for i, leg in enumerate(goal.get("legs") or [], 1):
        if isinstance(leg, dict):
            name = leg.get("direction") or leg.get("name") or ""
            add(when(leg, "sent_ros", "sent_wall", "start_wall"), f"航段 {i} {name}".rstrip())
    if flight.get("end") and flight.get("end") != "RUNNING":
        add(when(flight, "end_ros", "end_wall"), "任务结束 · " + str(flight["end"]))
    return sorted(events, key=lambda e: e["t"])


def _map_info(rows, flight, goal, warn):
    # Relocalizer cache keys hash the PCD, metadata AND configuration. They
    # cannot be substituted for map_world.pcd SHA-256 or a display cache key.
    identities = [value for topic in (RESULT, STATUS) for _, value in rows.get(topic, []) if value]
    names = {name for name, _, _ in identities if name}
    keys = {key for _, key, _ in identities if key}
    names.update(filter(None, (_map_name(doc.get("map_id")) for doc in (flight, goal))))
    hashes = {str(doc.get("map_sha256")).lower() for doc in (flight, goal)
              if re.fullmatch("[a-fA-F0-9]{64}", str(doc.get("map_sha256")))}
    if len(names) > 1 or len(keys) > 1 or len(hashes) > 1:
        warn("重定位地图或版本发生冲突，已停用跨坐标系叠加和地图航点")
        return "", "", "", False
    return next(iter(names), ""), next(iter(keys), ""), next(iter(hashes), ""), True


def _coordinates(rows, consistent, warn):
    result = _Timeline(rows.get(RESULT, []))
    status = _Timeline(rows.get(STATUS, []), 2.5)
    dynamic = _Timeline(rows.get("/tf", []), 1.25)
    static = [tf for _, tf in rows.get("/tf_static", [])]
    world_to_map = None
    if consistent and static:
        if static[0] and all(static[0].matches(tf) for tf in static[1:]):
            world_to_map = static[0].inverse()
        else:
            warn("map 与 uav_map 的静态变换无效或发生改变，已停止车机叠加")

    def localized(t, direct=False):
        solution, revision = result.at(t)
        valid, health = status.at(t)
        observed, sequence = dynamic.at(t)
        if status.times and t >= status.times[0] and not valid:
            return None, -1
        if status.times and t < status.times[0]:
            health = 1  # First positive heartbeat does not interrupt a confirmed solution.
        if not solution and (result.times or not direct):
            return None, -1
        if solution and dynamic.times and not solution[2].matches(observed):
            return None, -1
        return IDENTITY if direct else solution[2], (revision, health, sequence)

    def raw(_):
        return IDENTITY, 0

    def direct(t):
        return localized(t, direct=True)

    uav, source = [], ""
    frame = "uav_map"
    if consistent:
        for topic, origin, transform in ((POSE, "uav_map", direct),
                                         (UAV, "uav_odom", localized),
                                         (NAV, "uav_odom", localized),
                                         (RELOC_POSE, "uav_map", direct),
                                         (ODOM, "uav_odom", localized)):
            uav = _track(rows, topic, origin, transform)
            if uav:
                source = topic
                break
    if not uav:
        for topic in (UAV, POSE, NAV, ODOM):
            uav = _track(rows, topic, "uav_odom", raw)
            if uav:
                frame, source = "uav_odom", topic
                warn("缺少可信的地图重定位，按 uav_odom 显示无人机本地轨迹")
                break
    if not uav and rows.get(BODY_POSE) and consistent:
        frame = "uav_map" if world_to_map else "map"
        uav = _track(rows, BODY_POSE, "map", (lambda _: (world_to_map, 0)) if world_to_map else raw)
        if uav:
            source = BODY_POSE
    if not uav and not world_to_map:
        frame = "map"

    def project_world(_):
        return world_to_map, 0

    cable = CABLE if rows.get(CABLE) else ENDS
    ugv = ends = []
    if frame != "uav_odom":
        convert = raw if frame == "map" else project_world
        ugv_health = _Timeline(rows[UGV_STATUS], 2.5) if rows.get(UGV_STATUS) else None
        ugv = _track(rows, UGV, "map", convert, guard=ugv_health)
        ends = _track(rows, cable, "map", convert, endpoints=True)
    if rows.get(UGV) and not ugv:
        warn("小车位姿无效或缺少同图变换，未叠加小车轨迹")
    if rows.get(cable) and not ends:
        warn("缺少有效的同坐标系系留端点，未绘制连线")
    # A single test7 can send goals in all three frames. Use the TF at
    # command time. Older lightweight bags have pose + TF but no result.
    def odom_to_map(t):
        if result.times:
            return localized(t)
        valid, revision = direct(t)
        tf, epoch = dynamic.at(t)
        return (tf if valid else None), (epoch, revision)

    goals, target = [], []
    follow = FOLLOW_POSE if rows.get(FOLLOW_POSE) else FOLLOW
    if uav:
        transforms = ({"uav_map": direct, "map": project_world, "uav_odom": odom_to_map}
                      if frame == "uav_map" else {"uav_odom": raw})
        for t, value in sorted(rows.get(GOAL, [])+rows.get(ALIGN_GOAL, []), key=lambda row: row[0]):
            if not value or value[0] not in transforms:
                warn("目标坐标系无法转换，已跳过对应航点")
                continue
            tf, _ = transforms[value[0]](t)
            if tf:
                goals.append(list(tf.apply(value[1][0])))
            else:
                warn("目标时刻缺少有效变换，已跳过对应航点")
        if rows.get(follow):
            for origin, project in transforms.items():
                target.extend(_track(rows, follow, origin, project))
            target.sort(key=lambda p: p[0])
            if not target:
                warn("随动目标缺少有效变换")
    if uav and not rows.get(follow):
        target = _track(rows, TARGET, "uav_odom", localized if frame == "uav_map" else raw)
    if not uav and not ugv:
        raise ValueError("未找到可回放的无人机或小车位姿，请检查话题和坐标系")
    return dict(frame=frame, uav=uav, ugv=ugv, target=target, ends=ends, goals=goals,
                channels={k: rows[k] for k in CHANNELS if rows.get(k)},
                sources=dict(uav=source, ugv=UGV if ugv else ""))


def parse_bag(path: Path, flight=None, goal=None, progress=None):
    """读取主包及调用方已核对的配套记录，绝不打开记录中引用的路径。"""
    flight, goal = flight or {}, goal or {}
    progress = progress or (lambda *_: None)
    warnings = {}

    def warn(message):
        warnings[message] = None

    progress(1, "读取 ROS1 录包索引")
    start, duration, rows = _read(Path(path), progress, warn)
    progress(78, "核对重定位与车机坐标系")
    map_id, key, sha, consistent = _map_info(rows, flight, goal, warn)
    data = _coordinates(rows, consistent, warn)
    progress(93, "整理航点与飞行事件")
    goals = data.pop("goals")
    if not goals and consistent and data["frame"] == "uav_map":
        for point in goal.get("goals_map") or []:
            try:
                goals.append(list(_xyz(point)))
            except BAD_DATA:
                warn("任务记录中存在无效地图航点，已跳过")
    events = _events(rows, start, duration, flight, goal)
    progress(100, "轨迹已解析")
    return dict(duration=duration, startNs=str(start), mapId=map_id, relocKey=key, pcdSha=sha,
                goals=goals, events=events, warnings=list(warnings), **data)
