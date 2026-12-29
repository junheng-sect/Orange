"""只运行于隔离容器。使用真实先验，独立坐标逐个查 EGO，远离走廊的单束合成回波维持时序。"""

import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path
import numpy as np
import yaml

if (not __debug__ or not Path("/.dockerenv").exists() or os.listdir("/sys/class/net") != ["lo"]
        or os.getenv("ROS_MASTER_URI") != "http://127.0.0.1:11431" or os.getenv("ROS_IP") != "127.0.0.1"):
    raise RuntimeError("仅允许在隔离容器内用环回 ROS Master 进行完整校验")
from tools.orange_task import plan
from map_manager.site import MN_LEVEL, BCLEAR
from map_manager.four_stations import flight_site
from map_manager.calib import se2
from uav_mapping.prior_grid import verify
from tools.uav.missions.four_route import check_long_flight
from tools.uav.missions.roof_route import controller_config
from math_util import rotation, Spline, xyz, yaw, rz
import rospy
import tf2_ros
import rosnode
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Point, Vector3, Quaternion, TransformStamped
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import Empty, String, Bool, Header
from sensor_msgs.msg import PointCloud2
from traj_utils.msg import Bspline
from traj_utils.srv import CheckTrajectory

code, history = sys.argv[1:]
assert code in ("S", "D")
data = json.loads((Path("/out") / (code + ".json")).read_bytes())
assert history in data["transforms"]
folder = Path("/out") / code / history
folder.mkdir(parents=True, exist_ok=True)
base = plan.load_site(MN_LEVEL if code == "S" else BCLEAR, validate_routes=False, allow_unbound=True)
virtual = os.getenv("VIRTUAL_WALLS") == "1"
profile = "aisle-virtual" if virtual else "aisle-rack"
_, track, _ = plan.resources(base, profile)
if code == "D":
    assert plan.resources(base, profile + "-second")[1]["planning"] == track["planning"]
site = flight_site(base, track)
prior = site.verify_map(site.mapping)
assert data["map_id"] == site.uav["map_id"] and data["sha"] == site.uav["map_sha256"]
if not virtual:
    prior = site.mapping / site.uav["prior_grid"]
    assert verify(site.mapping, prior) == data["sha"]
window = track["planning"]
cfg = dict(controller_config(site), press_policy=window["press_policy"])
(folder / "uav.yaml").write_text(yaml.safe_dump(cfg))
backend = os.getenv('EGO_BACKEND', 'column')
if backend not in ('column','incremental','rolling','concurrent'):
    raise ValueError(backend)
rolling = backend in ('rolling','concurrent')
if backend != 'column':
    window['map_backend'] = 'rolling' if rolling else backend
args = [
    "roslaunch",
    "--wait",
    "/tmp/ego_probe.launch",
    "enable_output:=false",
    "relative_follow:=true",
    "config:=" + str(folder / "uav.yaml"),
    "map_dir:=" + str(site.mapping),
    "prior_grid_file:=" + ("" if virtual else str(prior)),
    "column_inflation:=true" if backend == 'column' else "incremental:=true",
    "rolling:="+str(rolling).lower(), "concurrent:="+str(backend=='concurrent').lower(),
]
if virtual:
    args.extend(["virtual_walls_file:="+str(prior),
                 "virtual_walls_sha256:="+window["virtual_walls"]["sha256"],
                 "virtual_map_sha256:="+data["sha"]])
for field in ["ego_size_x", "ego_size_y", "ego_center_x", "ego_ceil_z"]:
    args.append(field + ":=" + str(window[field + "_m"]))
raw = data["transforms"][history]
M = se2(**site.uav["map_from_uav_map"])
M[:3, 3] += M[:3, :3] @ raw["translation"]
M[:3, :3] = M[:3, :3] @ rotation(raw["q_xyzw"])
points = data["points"]
for p in points:
    p["odom"] = M[:3, :3].T @ (p["xyz"] - M[:3, 3])
track.update(labels=["检查", "逐点"], stations=[dict(targets=points)])
rospy.init_node("rack_probe")
tf = tf2_ros.TransformBroadcaster()
tr = TransformStamped()
tr.header.frame_id = "uav_map"
tr.child_frame_id = "uav_odom"
tr.transform.translation = Vector3(*raw["translation"])
tr.transform.rotation = Quaternion(*raw["q_xyzw"])
topics = [
    ("/uav_reloc/result", String),
    ("/uav_reloc/status", String),
    ("/uav/odom", Odometry),
    ("/uav/_ego/sensor_odom", Odometry),
    ("/uav/_ego/cloud", PointCloud2),
    ("/uav/_ego/segment", PoseArray),
    ("/uav/_ego/cancel", Empty),
]
result, status, odom, sensor, cloud, segment, cancel = pub = [
    rospy.Publisher(k, v, queue_size=2) for k, v in topics
]
last = {}
stamps = []


def capture(m, k):
    now = time.monotonic()
    if k == "s":
        stamps.append(now)
    last[k] = m
    last[k + "_at"] = now


subs = [
    rospy.Subscriber(k, t, lambda m, x=x: capture(m, x))
    for x, k, t in [
        ("b", "/uav/_ego/bspline", Bspline),
        ("s", "/uav/_ego/status", String),
        ("p", "/uav_ego/grid_map/prior_ready", Bool),
    ]
]
last_cloud = 0.0


def send(x):
    global last_cloud
    t = rospy.Time.now()
    tr.header.stamp = t
    tf.sendTransform(tr)
    result.publish(json.dumps(dict(confirmed=True, map=str(site.mapping))))
    status.publish(json.dumps(dict(valid=True, state="LOCALIZED")))
    h = Header(stamp=t, frame_id="uav_odom")
    o = Odometry(header=h, child_frame_id="uav_control")
    o.pose.pose.position = Point(*x)
    o.pose.pose.orientation.w = 1.0
    odom.publish(o)
    # 空间证据来自实图先验。合成射线远离全部候选，仅保持实时地图的时间戳更新。
    y = Odometry(header=h, child_frame_id="lidar")
    y.pose.pose.position = Point(*x) if rolling else Point(-7.0, -6.0, 1.0)
    y.pose.pose.orientation.w = 1.0
    if time.monotonic() - last_cloud >= 0.095:
        sensor.publish(y)
        cloud.publish(create_cloud_xyz32(h, [(x[0],x[1]+6,x[2])] if rolling else [(-7.0, -7.0, 1.0)]))
        last_cloud = time.monotonic()


def until(pred, x, timeout=5):
    end = time.monotonic() + timeout
    while not pred():
        if time.monotonic() >= end or process.poll() is not None:
            raise RuntimeError(
                (
                    list(last),
                    getattr(last.get("p"), "data", None),
                    getattr(last.get("s"), "data", None),
                    rosnode.get_node_names(),
                )
            )
        send(x)
        time.sleep(0.052)


def waiting():
    return last.get("s") and last["s"].data == "1" and last.get("p") and last["p"].data


def pose(x, h=0.0):
    return Pose(Point(*x), Quaternion(0.0, 0.0, math.sin(h / 2), math.cos(h / 2)))


def no_output():
    assert "/mavros/setpoint_raw/local" not in dict(rospy.get_published_topics())


def stats(v):
    return dict(zip(["n", "p50", "p95", "p99", "max"], [len(v)] + np.percentile(v, [50, 95, 99, 100]).tolist()))


def memory():
    pid = next(
        p.parent
        for p in Path("/proc").glob("[0-9]*/cmdline")
        if p.read_bytes().split(b"\0")[0].endswith(b"/ego_planner_node")
    )
    return {k: int(v) for k, v in re.findall(r"^(VmRSS|VmHWM):\s+(\d+)", (pid / "status").read_text(), re.M)}


def sample():
    global last_cloud
    start = time.monotonic()
    x = points[0]["odom"]
    until(
        lambda: (
            all(p.get_num_connections() for p in pub) and waiting() and rospy.has_param("/uav/loaded_config")
        ),
        x,
        30,
    )
    ready = time.monotonic() - start
    print(code, "EGO ready", ready, "s", flush=True)
    check_long_flight(site, track, folder, rospy.get_param)
    no_output()
    grid = rospy.get_param("/uav_ego/grid_map")
    assert grid.get("concurrent_active", False) == (backend=="concurrent")
    print("grid", {k: v for k, v in grid.items() if k.startswith(("map_size", "map_center", "column", "nav_"))})
    stamps.clear()
    check = rospy.ServiceProxy("/uav_ego/check_trajectory", CheckTrajectory, persistent=True)

    def pathcheck(*positions):
        return check(
            RosPath(
                header=Header(frame_id="uav_odom"), poses=[PoseStamped(pose=pose(pos)) for pos in positions]
            )
        )

    if os.getenv('EGO_SCENARIOS') == '1':
        assert rolling and virtual and code=='S' and history=='b3c8854f'
        from scenarios import scenarios
        scenarios(pathcheck,pose,send,until,waiting,last,segment,cancel,sensor,cloud)
        no_output()
        return dict(scenarios=True)
    rows = []
    previous = time.monotonic()
    for p in points:
        if rolling and np.linalg.norm(p['odom'][:2]-x[:2]) > 3.0:
            x=p['odom']
            last_cloud=0
            send(x)
            time.sleep(.08)
        if time.monotonic() - previous > 0.052:
            send(x)
            previous = time.monotonic()
        r = pathcheck(p["odom"])
        p["clear"] = r.valid
        rows.append([p["id"], *p["odom"], r.valid, r.reason])
    with (folder / "centers.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(["id", "odom_x", "odom_y", "odom_z", "valid", "reason"])
        w.writerows(rows)
    counts = Counter(row[-1].split(" at ")[0] for row in rows)
    print("all", len(rows), counts)
    extrema = np.array([r[1:4] for r in rows])
    print("odom min, max", extrema.min(0), extrema.max(0))
    assert not any("outside flight volume" in r[-1] or "stale map" in r[-1] for r in rows)
    legs = []
    # 只在最后一次历史变换抽测样条。每排的两端和最高点各取一段站内直线。
    faces = sorted({p["id"][:3] for p in points}) if history == list(data["transforms"])[-1] else []
    for face in faces:
        candidates = defaultdict(list)
        for p in points:
            if p["id"][:3] == face and p["clear"] and "-V" not in p["id"]:
                candidates[p["station"]].append(p)
        for end in ("first", "last", "high"):
            pairs = []
            for group in candidates.values():
                group.sort(key=lambda p: p["odom"][2])
                pairs.extend(zip(group, group[1:]))
            pairs.sort(
                key=lambda ab: ab[1]["odom"][2] if end == "high" else ab[1]["odom"][0], reverse=end != "first"
            )
            for a, b in pairs:
                x, y = a["odom"], b["odom"]
                send(x)
                time.sleep(0.055)
                if not pathcheck(x, y).valid:
                    continue
                until(waiting, x)
                h = yaw(M[:3, :3].T @ rz(math.radians(a["yaw_deg"])))
                last.pop("b", None)
                t = rospy.Time.now()
                start = time.monotonic()
                segment.publish(PoseArray(Header(stamp=t, frame_id="uav_odom"), [pose(x, h), pose(y, h)]))
                until(lambda: "b" in last and last["b"].start_time >= t, x)
                elapsed = 1000 * (last["b_at"] - start)
                msg = last["b"]
                curve = Spline([xyz(p).tolist() for p in msg.pos_pts], msg.knots)
                err = max(np.linalg.norm(curve(0)[0] - x), np.linalg.norm(curve(curve.duration)[0] - y))
                cancel.publish(Empty())
                time.sleep(0.055)
                send(y)
                until(waiting, y)
                legs.append(
                    dict(
                        face=face,
                        edge=end,
                        a=a["id"],
                        b=b["id"],
                        start=x.tolist(),
                        finish=y.tolist(),
                        receive_ms=elapsed,
                        max_error_m=float(err),
                    )
                )
                print(end, a["id"], b["id"], round(elapsed, 2), "ms", err)
                assert err < 1.0e-6
                break
            else:
                raise RuntimeError("no clear segment " + face + " " + end)
    for _ in range(15):
        send(x)
        time.sleep(0.052)
    no_output()
    return dict(
        map_id=data["map_id"],
        source_sha256=data["source_sha256"],
        history=history,
        prior_sha256=window["virtual_walls"]["sha256"] if virtual else window["prior_sha256"],
        grid=grid,
        launch_to_ready_s=ready,
        check_counts=counts,
        segments=legs,
        status_gap_ms=stats(np.diff(stamps) * 1000),
        spline_ms=stats([p["receive_ms"] for p in legs]) if legs else None,
        memory_KiB=memory(),
    )


with (folder / "launch.log").open("w") as log:
    process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
    try:
        info = sample()
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=15)
updates = [float(v) for v in re.findall(r"cloud_update_ms=([0-9.]+)", (folder / "launch.log").read_text())]
info["cloud_update_ms"] = stats(updates)
for name in ("ray_ms", "inflate_ms", "slide_ms", "commit_ms", "init_ms", "plan_ms", "flips"):
    values=[float(v) for v in re.findall(r"\b"+name+r"=([0-9.eE+-]+)", (folder/"launch.log").read_text())]
    if values:
        info[name]=stats(values)
print("timings", {k: v for k, v in info.items() if k.endswith(("_ms", "KiB"))})
(folder / "summary.json").write_text(json.dumps(info, ensure_ascii=False, indent=2))
