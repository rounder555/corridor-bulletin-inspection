/* rosbridge 适配层：把 ROS 2 话题映射成与本地模拟一致的状态结构 */
window.RosBridge = function (url, topics, onStatus) {
  'use strict';

  const state = {
    clock: 0,
    phase: 'live',
    robot: { x: 0, y: 0, yaw: 0, v: 0, w: 0 },
    peds: [],
    path: [],
    scan: [],
    results: [],
    mileage: 0,
    minDist: null,
    status: '已连接',
    events: [],
    image: null,
    inspection: null,
    /* T-0008：Nav2 点位导航 */
    plan: [],
    goals: [],
    nav: null
  };

  let ws = null;
  let alive = false;
  let retry = null;
  let seq = 0;
  const pending = Object.create(null);
  const imgCanvas = document.createElement('canvas');
  const imgCtx = imgCanvas.getContext('2d');

  function emit(text, level) {
    state.events.push({ type: 'log', text: text, level: level || 'sys', t: state.clock });
  }

  function send(obj) {
    if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj));
  }

  /* 服务调用（T-0007）：返回 Promise，拒绝时 message 为服务端的可检索短码 */
  function callService(service, type, args) {
    return new Promise(function (resolve, reject) {
      const id = 'call_service:' + service + ':' + (++seq);
      const timer = setTimeout(function () {
        if (pending[id]) { delete pending[id]; reject(new Error('服务调用超时')); }
      }, 5000);
      pending[id] = { resolve: resolve, reject: reject, timer: timer };
      if (!ws || ws.readyState !== 1) {
        delete pending[id];
        clearTimeout(timer);
        reject(new Error('rosbridge 未连接'));
        return;
      }
      send({ op: 'call_service', id: id, service: service, type: type, args: args || {} });
    });
  }

  function publish(topic, type, msg) {
    send({ op: 'publish', topic: topic, type: type, msg: msg });
  }

  function subscribe(topic, type, throttle, extra) {
    const req = { op: 'subscribe', topic: topic, type: type, queue_length: 1, throttle_rate: throttle || 100 };
    if (extra) Object.keys(extra).forEach(function (k) { req[k] = extra[k]; });
    send(req);
  }

  let lastOdom = null;

  function handleOdom(msg) {
    const p = msg.pose.pose.position;
    const q = msg.pose.pose.orientation;
    /* 导航模式下机器人位置由 /odom 提供（map 与 odom 同坐标，见 D-038） */
    state.robot.x = p.x;
    state.robot.y = p.y;
    state.robot.yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    state.robot.v = msg.twist.twist.linear.x;
    state.robot.w = msg.twist.twist.angular.z;

    if (lastOdom) {
      const dd = Math.hypot(p.x - lastOdom.x, p.y - lastOdom.y);
      if (dd > 1.0) {
        /* 传送（重置回起点 / 外部 set_entity_state）：清掉旧轨迹，且不计入里程，
           否则地图会从旧位置拉一条横穿走廊的直线 */
        state.path = [];
      } else if (dd > 0.005) {
        state.mileage += dd;
      }
    }
    lastOdom = { x: p.x, y: p.y };

    const last = state.path[state.path.length - 1];
    if (!last || Math.hypot(p.x - last.x, p.y - last.y) > 0.08) {
      state.path.push({ x: p.x, y: p.y });
      if (state.path.length > 4000) state.path.shift();
    }
  }

  function handleScan(msg) {
    const out = [];
    const a0 = msg.angle_min;
    const inc = msg.angle_increment;
    const r = state.robot;
    let near = null;
    for (let i = 0; i < msg.ranges.length; i++) {
      const d = msg.ranges[i];
      if (!isFinite(d) || d <= 0.02) continue;
      if (near === null || d < near) near = d;
      const a = r.yaw + a0 + inc * i;
      out.push({ x: r.x + Math.cos(a) * d, y: r.y + Math.sin(a) * d, d: d });
    }
    state.scan = out;
    state.minDist = near;
  }

  /* ---------- T-0008：Nav2 点位导航 ---------- */
  function posePoint(pose) {
    if (!pose || !pose.position) return null;
    return { x: pose.position.x, y: pose.position.y, z: pose.position.z || 0 };
  }

  function handlePlan(msg) {
    const out = [];
    const poses = (msg && msg.poses) || [];
    for (let i = 0; i < poses.length; i++) {
      const p = posePoint(poses[i].pose);
      if (p) out.push(p);
    }
    state.plan = out;
  }

  function handleGoals(msg) {
    const out = [];
    const poses = (msg && msg.poses) || [];
    for (let i = 0; i < poses.length; i++) {
      const p = posePoint(poses[i].pose);
      if (p) out.push(p);
    }
    state.goals = out;
  }

  function handleNavStatus(msg) {
    try {
      state.nav = JSON.parse(msg.data);
    } catch (e) {
      state.nav = null;
    }
  }

  /* 点图设点：发 /goal_pose（map 系） */
  function publishGoal(x, y, yaw) {
    const now = Date.now();
    const half = (Number(yaw) || 0) / 2;
    publish(topics.goalPose, 'geometry_msgs/PoseStamped', {
      header: { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1000000 }, frame_id: 'map' },
      pose: {
        position: { x: Number(x), y: Number(y), z: 0.0 },
        orientation: { x: 0.0, y: 0.0, z: Math.sin(half), w: Math.cos(half) }
      }
    });
  }

  function clearGoals() {
    return callService('/nav/clear_goals', 'std_srvs/Empty', {});
  }

  function handleResult(msg) {
    const rec = {
      id: msg.notice_id || ('notice_' + (state.results.length + 1)),
      label: msg.notice_id ? msg.notice_id.slice(-2) : '--',
      title: msg.notice_text || '(未识别)',
      subtitle: '来自 /recognition/notice_results',
      confidence: typeof msg.confidence === 'number' ? msg.confidence : 0,
      status: msg.status === 0 ? 'OK' : (msg.status === 1 ? 'LOW_CONF' : 'UNKNOWN'),
      x: msg.pose ? msg.pose.pose.position.x : 0,
      y: msg.pose ? msg.pose.pose.position.y : 0,
      z: msg.pose ? msg.pose.pose.position.z : 0,
      time: state.clock
    };
    state.results.push(rec);
    state.events.push({ type: 'recognition', rec: rec, t: state.clock });
    emit('ROS 识别结果 ' + rec.id + ' · ' + rec.title + ' · 置信度 ' + (rec.confidence * 100).toFixed(1) + '%',
      rec.status === 'OK' ? 'ok' : 'warn');
  }

  function handleImage(msg) {
    if (msg.format === 'png' || msg.format === 'jpg') {
      const mime = msg.format === 'jpg' ? 'image/jpeg' : 'image/png';
      const im = new Image();
      im.onload = function () {
        if (imgCanvas.width !== im.width || imgCanvas.height !== im.height) {
          imgCanvas.width = im.width;
          imgCanvas.height = im.height;
        }
        imgCtx.drawImage(im, 0, 0);
        state.image = imgCanvas;
      };
      im.src = 'data:' + mime + ';base64,' + msg.data;
      return;
    }

    const w = msg.width, h = msg.height;
    if (!w || !h) return;
    if (imgCanvas.width !== w || imgCanvas.height !== h) {
      imgCanvas.width = w; imgCanvas.height = h;
    }
    const bin = atob(msg.data);
    const n = w * h;
    const img = imgCtx.createImageData(w, h);
    const enc = (msg.encoding || 'rgb8').toLowerCase();

    if (enc === 'rgb8' || enc === 'bgr8') {
      const swap = enc === 'bgr8';
      for (let i = 0; i < n; i++) {
        const s = i * 3, o = i * 4;
        const b1 = bin.charCodeAt(s), b2 = bin.charCodeAt(s + 1), b3 = bin.charCodeAt(s + 2);
        img.data[o] = swap ? b3 : b1;
        img.data[o + 1] = b2;
        img.data[o + 2] = swap ? b1 : b3;
        img.data[o + 3] = 255;
      }
    } else if (enc === 'rgba8') {
      for (let i = 0; i < n; i++) {
        const s = i * 4, o = i * 4;
        img.data[o] = bin.charCodeAt(s);
        img.data[o + 1] = bin.charCodeAt(s + 1);
        img.data[o + 2] = bin.charCodeAt(s + 2);
        img.data[o + 3] = 255;
      }
    } else {
      return;
    }

    imgCtx.putImageData(img, 0, 0);
    state.image = imgCanvas;
  }

  function onMessage(ev) {
    let m;
    try { m = JSON.parse(ev.data); } catch (e) { return; }
    if (m.op === 'service_response') {
      const p = pending[m.id];
      if (!p) return;
      delete pending[m.id];
      clearTimeout(p.timer);
      const values = m.values || {};
      if (m.result === false) p.reject(new Error(values.message || '服务调用失败'));
      else p.resolve(values);
      return;
    }
    if (m.op !== 'publish' || !m.msg) return;
    if (m.topic === topics.inspection) { state.inspection = m.msg; return; }
    if (m.topic === topics.odom) handleOdom(m.msg);
    else if (m.topic === topics.scan) handleScan(m.msg);
    else if (m.topic === topics.result) handleResult(m.msg);
    else if (m.topic === topics.camera) handleImage(m.msg);
    else if (m.topic === topics.plan) handlePlan(m.msg);
    else if (m.topic === topics.goals) handleGoals(m.msg);
    else if (m.topic === topics.navStatus) handleNavStatus(m.msg);
  }

  function setCameraActive(on) {
    if (!ws || ws.readyState !== 1) return;
    if (on) subscribe(topics.camera, 'sensor_msgs/Image', 1000);
    else send({ op: 'unsubscribe', topic: topics.camera });
  }

  function connect() {
    if (onStatus) onStatus('connecting');
    try {
      ws = new WebSocket(url);
    } catch (e) {
      if (onStatus) onStatus('error');
      return;
    }

    ws.onopen = function () {
      alive = true;
      state.status = '已连接';
      if (onStatus) onStatus('open');
      emit('已连接 rosbridge ' + url, 'sys');
      subscribe(topics.odom, 'nav_msgs/Odometry');
      subscribe(topics.scan, 'sensor_msgs/LaserScan');
      setCameraActive(!document.hidden);
      subscribe(topics.result, 'corridor_interfaces/msg/NoticeResult');
      if (topics.inspection) subscribe(topics.inspection, 'corridor_interfaces/msg/InspectionState', 200);
      /* T-0008：导航可视化（规划路径 / 目标队列 / 状态 / 定位） */
      if (topics.plan) subscribe(topics.plan, 'nav_msgs/Path', 500);
      if (topics.goals) subscribe(topics.goals, 'nav_msgs/Path', 500);
      if (topics.navStatus) subscribe(topics.navStatus, 'std_msgs/String', 500);
      if (!window.__camVisHooked) {
        window.__camVisHooked = true;
        document.addEventListener('visibilitychange', function () { setCameraActive(!document.hidden); });
      }
    };

    ws.onmessage = onMessage;

    ws.onclose = function () {
      alive = false;
      state.status = '连接断开';
      if (onStatus) onStatus('closed');
      retry = setTimeout(connect, 4000);
    };

    ws.onerror = function () {
      if (onStatus) onStatus('error');
    };
  }

  function close() {
    if (retry) { clearTimeout(retry); retry = null; }
    if (ws) {
      ws.onclose = null;
      ws.close();
      ws = null;
    }
    alive = false;
  }

  return {
    state: state,
    connect: connect,
    close: close,
    isAlive: function () { return alive; },
    callService: callService,
    publish: publish,
    publishGoal: publishGoal,
    clearGoals: clearGoals
  };
};
