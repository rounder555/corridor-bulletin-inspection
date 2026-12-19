/* 本地模拟数据源：巡检状态机 + 动态行人 + 局部避让 + 识别事件 */
window.createSim = function () {
  'use strict';

  const D = window.WORLD.data;

  const state = {
    clock: 0,
    phase: 'idle',          // idle | drive | align | dwell | done
    idx: 0,
    dwell: 0,
    robot: { x: D.start.x, y: D.start.y, yaw: D.start.yaw, v: 0, w: 0 },
    peds: D.pedestrians.map(function (p) { return Object.assign({}, p, { baseY: p.y }); }),
    path: [{ x: D.start.x, y: D.start.y }],
    scan: [],
    results: [],
    mileage: 0,
    minDist: null,
    status: '待命',
    avoiding: false,
    events: []
  };

  function norm(a) {
    while (a > Math.PI) a -= Math.PI * 2;
    while (a < -Math.PI) a += Math.PI * 2;
    return a;
  }

  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

  function log(text, level) {
    state.events.push({ type: 'log', text: text, level: level || 'sys', t: state.clock });
  }

  function reset() {
    state.clock = 0;
    state.phase = 'idle';
    state.idx = 0;
    state.dwell = 0;
    state.robot = { x: D.start.x, y: D.start.y, yaw: D.start.yaw, v: 0, w: 0 };
    state.peds = D.pedestrians.map(function (p) { return Object.assign({}, p, { baseY: p.y }); });
    state.path = [{ x: D.start.x, y: D.start.y }];
    state.scan = window.WORLD.raycast(D.start.x, D.start.y, state.peds);
    state.results = [];
    state.mileage = 0;
    state.minDist = null;
    state.status = '待命';
    state.avoiding = false;
    state.events.length = 0;
  }

  function start() {
    if (state.phase === 'done') reset();
    if (state.phase === 'idle') {
      state.phase = 'drive';
      state.status = '巡航中';
      log('巡检任务启动 · 共 ' + D.route.length + ' 个航点 / ' + D.boards.length + ' 块公告栏', 'sys');
    }
  }

  function emitRecognition(board) {
    const noise = (Math.random() - 0.5) * 0.04;
    const conf = clamp(board.conf + noise, 0.3, 0.99);
    const rec = {
      id: board.id,
      label: board.label,
      title: board.title,
      subtitle: board.subtitle,
      confidence: Math.round(conf * 1000) / 1000,
      status: conf >= window.APP_CONFIG.thresholds.lowConfidence ? 'OK' : 'LOW_CONF',
      x: board.x,
      y: board.side * D.yMax,
      z: board.z0 + board.h / 2,
      time: state.clock
    };
    state.results.push(rec);
    state.events.push({ type: 'recognition', rec: rec, t: state.clock });
    log('识别 ' + board.id + ' · ' + board.title + ' · 置信度 ' + (conf * 100).toFixed(1) + '%',
      rec.status === 'OK' ? 'ok' : 'warn');
  }

  function updateMinDist() {
    const r = state.robot;
    let best = Infinity;
    for (const p of state.peds) best = Math.min(best, Math.hypot(p.x - r.x, p.y - r.y) - 0.28);
    for (const o of D.obstacles) best = Math.min(best, Math.hypot(o.x - r.x, o.y - r.y) - o.r);
    if (isFinite(best)) state.minDist = state.minDist === null ? best : Math.min(state.minDist, best);
  }

  function tick(dt) {
    if (state.phase === 'idle' || state.phase === 'done') return;
    state.clock += dt;

    /* 行人往返 + 遇机器人侧身让行 */
    for (const p of state.peds) {
      p.x += p.dir * p.speed * dt;
      if (p.x > 7.5) { p.x = 7.5; p.dir = -1; }
      if (p.x < -7.5) { p.x = -7.5; p.dir = 1; }

      const adx = Math.abs(p.x - state.robot.x);
      const ady = Math.abs(p.y - state.robot.y);
      const near = adx < 1.3 && ady < 0.9;
      const wantY = near ? (p.baseY >= 0 ? 1.02 : -1.02) : p.baseY;
      p.y += (wantY - p.y) * Math.min(1, dt * 2.4);
    }

    const r = state.robot;

    if (state.phase === 'drive') {
      const wp = D.route[state.idx];
      const dx = wp.x - r.x, dy = wp.y - r.y;
      const dist = Math.hypot(dx, dy);
      const wantYaw = Math.atan2(dy, dx);
      const err = norm(wantYaw - r.yaw);

      let v = 0, w = 0;
      if (Math.abs(err) > 1.1) {
        w = clamp(err * 1.9, -1.1, 1.1);
      } else {
        v = clamp(dist * 1.1 + 0.06, 0, 0.45);
        w = clamp(err * 2.2, -1.5, 1.5);
      }

      /* 动态行人避让：只看正前方 1.9 m、横向 0.75 m 范围 */
      let blocked = false;
      const sy = Math.sin(r.yaw), cy = Math.cos(r.yaw);
      for (const p of state.peds) {
        const Z = (p.x - r.x) * cy + (p.y - r.y) * sy;
        const X = (p.x - r.x) * sy - (p.y - r.y) * cy;
        if (Z > 0 && Z < 1.9 && Math.abs(X) < 0.75) {
          if (Z < 1.0) blocked = true;
          else v = Math.min(v, 0.14);
        }
      }

      if (blocked) {
        v = 0;
        state.status = '避让中';
        if (!state.avoiding) { state.avoiding = true; log('前方 1.0 m 内检测到行人，停车避让', 'warn'); }
      } else {
        if (state.avoiding) { state.avoiding = false; log('行人让行，继续巡检', 'ok'); }
        state.status = Math.abs(err) > 1.1 ? '调整朝向' : '巡航中';
      }

      updateMinDist();

      r.x += cy * v * dt;
      r.y += sy * v * dt;
      r.yaw = norm(r.yaw + w * dt);
      r.v = v; r.w = w;
      state.mileage += v * dt;

      const last = state.path[state.path.length - 1];
      if (Math.hypot(r.x - last.x, r.y - last.y) > 0.06) {
        state.path.push({ x: r.x, y: r.y });
        if (state.path.length > 4000) state.path.shift();
      }

      if (dist < 0.14) {
        if (wp.look) {
          state.phase = 'align';
          state.status = '识别中';
        } else {
          state.idx += 1;
          if (state.idx >= D.route.length) {
            state.phase = 'park';
            state.status = '巡检完成';
            r.v = 0; r.w = 0;
            log('巡检完成 · 里程 ' + state.mileage.toFixed(1) + ' m · 共识别 ' + state.results.length + ' 块公告栏', 'ok');
          }
        }
      }
    } else if (state.phase === 'align') {
      const wp = D.route[state.idx];
      const board = D.boards.filter(function (b) { return b.id === wp.look; })[0];
      const by = board.side * D.yMax;
      const wantYaw = Math.atan2(by - r.y, board.x - r.x);
      const err = norm(wantYaw - r.yaw);
      const w = clamp(err * 2.6, -1.4, 1.4);

      r.v = 0; r.w = w;
      r.yaw = norm(r.yaw + w * dt);

      if (Math.abs(err) < 0.05) {
        state.phase = 'dwell';
        state.dwell = wp.stop;
        log('对位 ' + board.id + ' · 距离 ' + Math.hypot(board.x - r.x, by - r.y).toFixed(2) + ' m，开始识别', 'sys');
      }
    } else if (state.phase === 'dwell') {
      r.v = 0; r.w = 0;
      state.dwell -= dt;
      if (state.dwell <= 0) {
        const wp = D.route[state.idx];
        const board = D.boards.filter(function (b) { return b.id === wp.look; })[0];
        if (board) emitRecognition(board);
        state.idx += 1;
        if (state.idx >= D.route.length) {
          state.phase = 'park';
          state.status = '巡检完成';
          log('巡检完成 · 里程 ' + state.mileage.toFixed(1) + ' m · 共识别 ' + state.results.length + ' 块公告栏', 'ok');
        } else {
          state.phase = 'drive';
          state.status = '巡航中';
        }
      }
    } else if (state.phase === 'park') {
      /* 回到走廊起点后转向东侧，留一个可看的收尾视角 */
      const err = norm(0 - r.yaw);
      const w = clamp(err * 2.2, -1.2, 1.2);
      r.v = 0; r.w = w;
      r.yaw = norm(r.yaw + w * dt);
      if (Math.abs(err) < 0.03) {
        r.yaw = 0;
        r.w = 0;
        state.phase = 'done';
      }
    }

    state.scan = window.WORLD.raycast(r.x, r.y, state.peds);
  }

  reset();
  return { state: state, tick: tick, reset: reset, start: start };
};
