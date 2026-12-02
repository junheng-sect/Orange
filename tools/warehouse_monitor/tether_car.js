const $ = id => document.getElementById(id);
const now = () => performance.now();
const sameFloor = (a, b) => a?.floorId === b?.floorId && a?.mapId === b?.mapId;
const poseMsg = p => {
  const yaw = p.yawDeg * Math.PI / 180;
  return {
    header: {
      frame_id: 'map'
    },
    pose: {
      position: {
        x: p.x,
        y: p.y,
        z: 0
      },
      orientation: {
        x: 0,
        y: 0,
        z: Math.sin(yaw / 2),
        w: Math.cos(yaw / 2)
      }
    }
  };
};
export function connectCar(urls) {
  const car = {
    online: false,
    pose: null,
    floor: null,
    battery: null,
    loc: null,
    androidLoc: null,
    speed: null,
    charge: null,
    points: [],
    session: 0
  };
  let preview = null,
    version = 0,
    moving = false,
    navAt = -Infinity,
    stopped = false;
  let joyTimer = null,
    velocity = [0, 0],
    fast = false;
  const msg = text => {
    $('car-message').textContent = text;
  };
  const ros = new window.CarRosbridge(urls, state => {
    car.online = state === 'open';
    if (!car.online) {
      release();
      ++car.session;
      ++version;
      preview = null;
      moving = false;
      navAt = -Infinity;
      stopped = false;
      Object.assign(car, {
        floor: null,
        pose: null,
        battery: null,
        loc: null,
        androidLoc: null,
        speed: null,
        points: [],
        charge: null
      });
      updateChoices();
    }
    for (const id of ['car-stop', 'car-pause', 'car-resume', 'car-points', 'car-joy']) $(id).disabled = !car.online;
  });
  car.fresh = () => car.online && !!car.pose && now() - car.pose.at < 1500;
  car.locLost = () => car.loc === 1 || car.androidLoc === 9;
  car.localized = () => car.fresh() && (car.loc !== null || car.androidLoc !== null) && (car.loc === null || [3, 13].includes(car.loc)) && (car.androidLoc === null || car.androidLoc === 10);
  const busy = () => moving || !stopped && now() - navAt < 3000;
  function updateChoices() {
    $('point').replaceChildren(...car.points.map(p => new Option(p.name, String(p.id))));
    $('car-confirm').disabled = true;
    $('car-preview').disabled = !car.points.length;
  }
  async function points() {
    const floor = car.floor,
      seq = ++version;
    preview = null;
    $('car-confirm').disabled = true;
    if (!car.online || !floor) return;
    try {
      const r = await ros.call('/list_navi_points');
      if (seq !== version || !sameFloor(car.floor, floor)) return;
      car.points = (r.list_navi_points || []).map(p => ({
        name: p.point_name,
        id: p.point_id,
        x: p.x,
        y: p.y,
        yawDeg: p.z
      }));
      updateChoices();
    } catch (e) {
      if (seq === version) msg(e.message);
    }
  }
  ros.subscribe('/tracked_pose', 'geometry_msgs/PoseStamped', m => {
    const p = m.pose.position,
      q = m.pose.orientation;
    const yawDeg = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * 180 / Math.PI;
    if ([p.x, p.y, yawDeg].every(Number.isFinite)) car.pose = {
      x: p.x,
      y: p.y,
      yawDeg,
      at: now()
    };
  }, 100);
  for (const [topic, key] of [['/power_report', 'battery'], ['/location_status', 'loc'], ['/androidmsg_locationstatus', 'androidLoc'], ['/androidmsg_chargestatus', 'charge']]) ros.subscribe(topic, 'std_msgs/Int16', m => {
    car[key] = m.data;
  });
  ros.subscribe('/raw_odom', 'nav_msgs/Odometry', m => {
    car.speed = m.twist.twist.linear.x;
  }, 200);
  ros.subscribe('/navigation_status', 'map_msgs/NavigationStatusResult', m => {
    if (m.status === 1) navAt = now();
    if (m.status === 2) {
      moving = false;
      navAt = -Infinity;
      stopped = false;
    }
  });
  ros.subscribe('/current_floormap', 'map_msgs/RobotFloorMap', m => {
    if (!sameFloor(m, car.floor)) {
      if (car.floor) {
        car.pose = null;
        car.loc = null;
        car.androidLoc = null;
        release();
        msg('车图已切换，请重新选择点位');
      }
      ++car.session;
      car.points = [];
      updateChoices();
      car.floor = m;
      void points();
    }
  });
  for (const [topic, type] of [['/navi_stop', 'std_msgs/Int16'], ['/task_op', 'std_msgs/Int16'], ['/cmd_vel', 'geometry_msgs/Twist']]) ros.advertise(topic, type);
  function twist(v, w) {
    ros.publish('/cmd_vel', {
      linear: {
        x: v,
        y: 0,
        z: 0
      },
      angular: {
        x: 0,
        y: 0,
        z: w
      }
    });
  }
  function release() {
    if (joyTimer === null) return;
    clearInterval(joyTimer);
    joyTimer = null;
    velocity = [0, 0];
    twist(0, 0);
    $('stick-knob').style.transform = '';
  }
  function stop() {
    if (!ros.isOpen()) return;
    release();
    preview = null;
    ++version;
    $('car-confirm').disabled = true;
    moving = false;
    stopped = true;
    const ws = ros.ws;
    const send = () => {
      if (ros.ws === ws) ros.publish('/navi_stop', {
        data: 5
      });
    };
    send();
    setTimeout(send, 100);
    setTimeout(send, 200);
    msg('已发小车停止指令');
  }
  $('car-stop').onpointerdown = stop;
  $('car-stop').onclick = e => {
    if (e.detail === 0) stop();
  };
  $('car-pause').onclick = () => {
    if (ros.publish('/task_op', {
      data: 1
    })) msg('已发暂停');
  };
  $('car-resume').onclick = () => {
    release();
    if (ros.publish('/task_op', {
      data: 2
    })) {
      stopped = false;
      msg('已发继续');
    }
  };
  $('car-points').onclick = () => {
    $('point-form').hidden = !$('point-form').hidden;
    if (!$('point-form').hidden) void points();
  };
  $('point').onchange = () => {
    preview = null;
    ++version;
    $('car-confirm').disabled = true;
  };
  $('car-preview').onclick = async () => {
    const p = car.points.find(p => String(p.id) === $('point').value),
      start = car.pose,
      seq = ++version;
    preview = null;
    $('car-confirm').disabled = true;
    if (!p || !car.fresh() || car.locLost() || busy() || joyTimer !== null) return msg('请确认小车定位有效且空闲');
    try {
      const r = await ros.call('/get_plan_movebase', {
        start: poseMsg(start),
        goal: poseMsg(p)
      }, 8000);
      if (seq !== version) return;
      const path = (r.path || []).map(q => q.pose.position);
      if (path.length < 2 || !path.every(q => Number.isFinite(q.x) && Number.isFinite(q.y))) return msg('未获得可用路径');
      let length = 0;
      for (let i = 1; i < path.length; i++) length += Math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
      preview = {
        p,
        start,
        floor: car.floor
      };
      $('car-confirm').disabled = false;
      msg('前往「' + p.name + '」 · 规划路径 ' + length.toFixed(2) + ' m');
    } catch (e) {
      if (seq === version) msg(e.message);
    }
  };
  $('car-confirm').onclick = async () => {
    const plan = preview;
    preview = null;
    $('car-confirm').disabled = true;
    if (!plan || !sameFloor(car.floor, plan.floor) || !car.fresh() || car.locLost() || busy() || joyTimer !== null || Math.hypot(car.pose.x - plan.start.x, car.pose.y - plan.start.y) > .1 || Math.abs((car.pose.yawDeg - plan.start.yawDeg + 540) % 360 - 180) > 12) return msg('车端状态已变化，请重新预览');
    moving = true;
    stopped = false;
    try {
      const r = await ros.call('/navi_targegoalplan', {
        type: 0,
        floor_id: plan.floor.floorId,
        map_id: plan.floor.mapId,
        point_id: plan.p.id
      }, 10000);
      if (sameFloor(car.floor, plan.floor) && moving) msg('点位指令已下发 · status ' + r.status);
    } catch (e) {
      msg('点位指令结果待确认 · ' + e.message);
    }
  };
  $('car-joy').onclick = () => {
    release();
    $('joy-area').hidden = !$('joy-area').hidden;
  };
  $('joy-speed').onclick = () => {
    fast = !fast;
    $('joy-speed').textContent = fast ? '快速 0.4 m/s' : '慢速 0.2 m/s';
  };
  const stick = $('stick');
  let pointer = null;
  function position(e) {
    const r = stick.getBoundingClientRect(),
      radius = r.width / 2;
    let x = (e.clientX - r.left - radius) / radius,
      y = (e.clientY - r.top - radius) / radius;
    const n = Math.max(1, Math.hypot(x, y));
    x /= n;
    y /= n;
    velocity = [Math.abs(y) < .15 ? 0 : -y * (fast ? .4 : .2), Math.abs(x) < .15 ? 0 : -x * (fast ? .6 : .4)];
    $('stick-knob').style.transform = 'translate(' + x * radius * .65 + 'px,' + y * radius * .65 + 'px)';
  }
  stick.onpointerdown = e => {
    if (!car.online || busy() || joyTimer !== null) return msg('小车离线或正在导航');
    pointer = e.pointerId;
    stick.setPointerCapture(pointer);
    position(e);
    twist(...velocity);
    joyTimer = setInterval(() => {
      if (busy() || !car.online) release();else twist(...velocity);
    }, 100);
  };
  stick.onpointermove = e => {
    if (joyTimer !== null && e.pointerId === pointer) position(e);
  };
  for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) stick.addEventListener(event, e => {
    if (e.pointerId === pointer) release();
  });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) release();
  });
  window.addEventListener('pagehide', release);
  window.addEventListener('blur', release);
  ros.connect();
  return car;
}
