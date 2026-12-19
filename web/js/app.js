/* 页面主控：渲染循环、控制按钮、指标与结果面板 */
(function () {
  'use strict';

  const cfg = window.APP_CONFIG;
  const D = window.WORLD.data;
  const sim = window.createSim();

  const el = function (id) { return document.getElementById(id); };

  const ui = {
    run: el('btn-run'),
    reset: el('btn-reset'),
    source: el('source-select'),
    speedSeg: el('speed-seg'),
    chipSource: el('chip-source'),
    chipLink: el('chip-link'),
    chipStatus: el('chip-status'),
    chipClock: el('chip-clock'),
    map: el('map'),
    cam: el('cam'),
    camTag: el('cam-tag'),
    camToggle: el('cam-toggle'),
    resBody: el('res-body'),
    resCount: el('res-count'),
    logList: el('log-list'),
    logCount: el('log-count'),
    camNearest: el('cam-nearest'),
    camDist: el('cam-dist'),
    camState: el('cam-state'),
    m: {
      mileage: el('m-mileage'),
      found: el('m-found'),
      conf: el('m-conf'),
      mindist: el('m-mindist'),
      speed: el('m-speed'),
      progress: el('m-progress'),
      nav: el('m-nav')
    },
    navSub: el('m-nav-sub')
  };

  const S = {
    mode: cfg.dataSource || 'mock',
    running: false,
    speed: 2
  };

  /* ---------- 巡检控制（T-0007，rosbridge 模式可用）---------- */
  const CTL_STATE_TEXT = { 0: '空闲', 1: '巡检中', 2: '已暂停', 3: '完成', 4: '故障', 5: '手动' };
  const CTL_CMD = { START: 0, PAUSE: 1, RESUME: 2, STOP: 3, RESET: 4, SET_SPEED: 5, ENTER_MANUAL: 6, EXIT_MANUAL: 7 };
  const CTL = {
    clientId: (window.crypto && typeof window.crypto.randomUUID === 'function')
      ? window.crypto.randomUUID()
      : 'web-' + Math.random().toString(16).slice(2) + '-' + Date.now().toString(16),
    hbTimer: null,
    driveTimer: null,
    pressed: new Set(),
    lastDetail: ''
  };

  const ctl = {
    panel: null,
    state: el('ctl-state'),
    start: el('ctl-start'),
    pause: el('ctl-pause'),
    resume: el('ctl-resume'),
    stop: el('ctl-stop'),
    reset: el('ctl-reset'),
    estop: el('ctl-estop'),
    estopRelease: el('ctl-estop-release'),
    manual: el('ctl-manual'),
    manualExit: el('ctl-manual-exit'),
    speed: el('ctl-speed'),
    speedVal: el('ctl-speed-val'),
    banner: el('estop-banner'),
    clearGoals: el('nav-clear')
  };

  let bridge = null;
  let lastResultCount = -1;
  let logSeen = 0;

  /* ---------- 工具 ---------- */
  function fmtTime(t) {
    const s = Math.max(0, Math.floor(t));
    const mm = String(Math.floor(s / 60)).padStart(2, '0');
    const ss = String(s % 60).padStart(2, '0');
    return mm + ':' + ss;
  }

  function fit(canvas) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(1, Math.round(rect.width));
    const h = Math.max(1, Math.round(rect.height));
    const pw = Math.round(w * dpr), ph = Math.round(h * dpr);
    if (canvas.width !== pw || canvas.height !== ph) {
      canvas.width = pw;
      canvas.height = ph;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx: ctx, W: w, H: h };
  }

  function view() {
    if (S.mode === 'rosbridge') {
      if (bridge) return bridge.state;
      return { clock: 0, robot: { x: 0, y: 0, yaw: 0, v: 0, w: 0 }, peds: [], path: [], scan: [], results: [], mileage: 0, minDist: null, status: '未连接', idx: 0, events: [] };
    }
    return sim.state;
  }

  /* ---------- 面板 ---------- */
  function pushLog(ev) {
    if (ui.logList.firstChild && ui.logList.firstChild.classList.contains('empty')) {
      ui.logList.innerHTML = '';
    }
    const li = document.createElement('li');
    li.className = ev.level || 'sys';
    const t = document.createElement('span');
    t.className = 't';
    t.textContent = fmtTime(ev.t);
    const msg = document.createElement('span');
    msg.className = 'msg';
    msg.textContent = ev.text;
    li.appendChild(t);
    li.appendChild(msg);
    ui.logList.appendChild(li);
    while (ui.logList.children.length > 60) ui.logList.removeChild(ui.logList.firstChild);
    ui.logList.scrollTop = ui.logList.scrollHeight;
    ui.logCount.textContent = String(ui.logList.children.length);
  }

  function drainEvents(s) {
    if (!s.events) return;
    while (logSeen < s.events.length) {
      const ev = s.events[logSeen++];
      if (ev.type === 'log') pushLog(ev);
    }
  }

  function setMetric(node, main, unit, cls) {
    node.className = 'm-value' + (cls ? ' ' + cls : '');
    node.innerHTML = main + (unit ? '<i>' + unit + '</i>' : '');
  }

  function renderResults(s) {
    const n = s.results.length;
    ui.resCount.textContent = n + ' / ' + D.boards.length;
    if (n === lastResultCount) return;
    lastResultCount = n;

    if (!n) {
      ui.resBody.innerHTML = '<tr class="empty"><td colspan="6">尚未开始巡检</td></tr>';
      return;
    }

    const rows = s.results.map(function (r) {
      const pct = Math.round(r.confidence * 100);
      const cls = r.status === 'OK' ? 'ok' : (r.status === 'LOW_CONF' ? 'warn' : 'unk');
      const label = r.status === 'OK' ? 'OK' : (r.status === 'LOW_CONF' ? 'LOW' : 'UNK');
      return '<tr>' +
        '<td class="mono">' + r.id + '</td>' +
        '<td class="title">' + r.title + '<small>' + r.subtitle + '</small></td>' +
        '<td><span class="bar"><i style="width:' + pct + '%"></i></span><span class="mono">' + pct + '%</span></td>' +
        '<td class="mono">(' + r.x.toFixed(2) + ', ' + r.y.toFixed(2) + ')</td>' +
        '<td><span class="badge ' + cls + '">' + label + '</span></td>' +
        '<td class="mono">' + fmtTime(r.time) + '</td>' +
        '</tr>';
    });
    ui.resBody.innerHTML = rows.join('');
  }

  function nearestBoard(r) {
    let best = null;
    for (const b of D.boards) {
      const by = b.side * D.yMax;
      const d = Math.hypot(b.x - r.x, by - r.y);
      if (!best || d < best.d) best = { b: b, d: d };
    }
    return best;
  }

  function updatePanels(s) {
    const r = s.robot;

    ui.chipClock.textContent = fmtTime(s.clock);

    const st = s.status || '待命';
    const nav = s.nav;
    const NAV_TEXT = {
      navigating: '导航中', paused: '导航暂停', waiting_nav2: '等待 Nav2',
      succeeded: '已到达', failed: '导航失败', idle: '待命'
    };
    const stText = (nav && NAV_TEXT[nav.state]) ? NAV_TEXT[nav.state] : st;
    ui.chipStatus.textContent = stText;
    ui.chipStatus.className = 'chip status' +
      (stText === '巡检完成' || stText === '已到达' ? ' done'
        : (stText === '避让中' || stText === '导航暂停' ? ' warn' : ''));

    const total = D.boards.length;
    const found = s.results.length;
    const avg = found ? s.results.reduce(function (a, b) { return a + b.confidence; }, 0) / found : 0;

    setMetric(ui.m.mileage, s.mileage.toFixed(1), 'm');
    setMetric(ui.m.found, String(found), '/ ' + total, found === total ? 'ok' : '');
    setMetric(ui.m.conf, found ? (avg * 100).toFixed(1) : '—', found ? '%' : '', found && avg >= 0.9 ? 'ok' : '');
    if (s.minDist === null) {
      setMetric(ui.m.mindist, '—', '');
    } else {
      const bad = s.minDist < cfg.thresholds.minSafeDistance;
      setMetric(ui.m.mindist, s.minDist.toFixed(2), 'm', bad ? 'danger' : 'ok');
    }
    setMetric(ui.m.speed, (r.v || 0).toFixed(2), 'm/s');

    const routeLen = D.route.length;
    const prog = Math.min(100, Math.round(((s.idx || 0) / routeLen) * 100));
    setMetric(ui.m.progress, String(prog), '%', prog >= 100 ? 'ok' : '');

    /* T-0008：目标点队列与剩余距离 */
    const goals = (s.goals || []).length;
    setMetric(ui.m.nav, String(goals), '个', goals ? 'ok' : '');
    ui.navSub.textContent = (nav && nav.remaining_m >= 0)
      ? '剩余 ' + nav.remaining_m.toFixed(2) + ' m'
      : '点图设点';

    const nb = nearestBoard(r);
    if (nb) {
      ui.camNearest.textContent = nb.b.label + ' · ' + nb.b.title;
      ui.camDist.textContent = nb.d.toFixed(2) + ' m';
    }
    ui.camState.textContent = st;

    updateControl(s.inspection);

    renderResults(s);
  }

  /* ---------- 巡检控制实现（T-0007）---------- */
  function ctlLog(text, level) {
    const v = view();
    pushLog({ type: 'log', text: text, level: level || 'sys', t: (v && v.clock) || 0 });
  }

  function roslinkReady() {
    return S.mode === 'rosbridge' && bridge && bridge.isAlive();
  }

  function callCommand(cmd, speed) {
    if (!roslinkReady()) {
      ctlLog('控制命令不可用：请先切到「ROS 2 / rosbridge」数据源', 'warn');
      return;
    }
    bridge.callService(cfg.control.commandService, cfg.control.commandType, {
      command: cmd,
      speed_limit_mps: Number(speed || 0),
      client_id: CTL.clientId
    }).then(function (v) {
      if (v.accepted) ctlLog('控制命令 ' + cmd + ' 已执行 → ' + (CTL_STATE_TEXT[v.state] || v.state), 'ok');
      else ctlLog('控制命令 ' + cmd + ' 被拒绝：' + (v.message || '未知原因'), 'warn');
    }).catch(function (e) {
      ctlLog('控制命令调用失败：' + e.message, 'warn');
    });
  }

  function callEstop(engage) {
    if (!roslinkReady()) {
      ctlLog('急停不可用：未连接 rosbridge', 'warn');
      return;
    }
    bridge.callService(cfg.control.estopService, cfg.control.estopType, {
      engage: !!engage,
      client_id: CTL.clientId
    }).then(function (v) {
      if (v.estop) collectKeys();
      ctlLog(engage ? '急停已下发（estop=true）' : '急停已解除，需再点「停止」回到空闲',
        engage ? 'warn' : 'ok');
    }).catch(function (e) {
      ctlLog('急停调用失败：' + e.message, 'warn');
    });
  }

  function manualStep() {
    if (!roslinkReady()) return;
    const speed = Number(ctl.speed.value);
    let lin = 0, ang = 0;
    if (CTL.pressed.has('w') || CTL.pressed.has('ArrowUp')) lin += speed;
    if (CTL.pressed.has('s') || CTL.pressed.has('ArrowDown')) lin -= speed * 0.6;
    if (CTL.pressed.has('a') || CTL.pressed.has('ArrowLeft')) ang += 0.6;
    if (CTL.pressed.has('d') || CTL.pressed.has('ArrowRight')) ang -= 0.6;
    bridge.publish(cfg.topics.cmdVel, 'geometry_msgs/Twist', {
      linear: { x: lin, y: 0.0, z: 0.0 },
      angular: { x: 0.0, y: 0.0, z: ang }
    });
  }

  function driveLoop(on) {
    if (on) {
      if (!CTL.driveTimer) CTL.driveTimer = setInterval(manualStep, 100);
    } else if (CTL.driveTimer) {
      clearInterval(CTL.driveTimer);
      CTL.driveTimer = null;
    }
  }

  function collectKeys() {
    CTL.pressed.clear();
    window.RenderCam.key('w', false);
    window.RenderCam.key('s', false);
    if (roslinkReady()) {
      bridge.publish(cfg.topics.cmdVel, 'geometry_msgs/Twist', {
        linear: { x: 0.0, y: 0.0, z: 0.0 },
        angular: { x: 0.0, y: 0.0, z: 0.0 }
      });
    }
  }

  function setControlEnabled(on) {
    [ctl.start, ctl.pause, ctl.resume, ctl.stop, ctl.reset,
      ctl.estop, ctl.estopRelease, ctl.manual, ctl.manualExit].forEach(function (b) {
      b.disabled = !on;
    });
    Array.prototype.forEach.call(document.querySelectorAll('.dpad .btn'), function (b) {
      b.disabled = !on;
    });
  }

  function updateControl(msg) {
    if (!msg) {
      ctl.state.textContent = S.mode === 'rosbridge' ? '等待控制面…' : '未连接（请切到 ROS 2）';
      ctl.banner.classList.remove('on');
      setControlEnabled(false);
      if (CTL.hbTimer) { clearInterval(CTL.hbTimer); CTL.hbTimer = null; }
      driveLoop(false);
      return;
    }

    const s = msg.state;
    const estop = !!msg.estop;
    ctl.state.textContent = (CTL_STATE_TEXT[s] || s) + ' · ' + (msg.mode || '-') +
      ' · ' + Number(msg.speed_limit_mps || 0).toFixed(2) + ' m/s';
    ctl.banner.classList.toggle('on', estop);

    if ((msg.detail || '') !== CTL.lastDetail) {
      CTL.lastDetail = msg.detail || '';
      if (CTL.lastDetail) {
        ctlLog('控制面 detail：' + CTL.lastDetail,
          (CTL.lastDetail === 'watchdog' || CTL.lastDetail === 'lease_timeout') ? 'warn' : 'sys');
      }
    }

    const locked = estop || s === 4;
    ctl.start.disabled = locked || !(s === 0 || s === 3);
    ctl.pause.disabled = locked || s !== 1;
    ctl.resume.disabled = locked || s !== 2;
    ctl.stop.disabled = !(s === 1 || s === 2 || s === 5 || (s === 4 && !estop));
    ctl.reset.disabled = !(s === 0 || s === 3);
    ctl.estop.disabled = estop;
    ctl.estopRelease.disabled = !estop;
    ctl.manual.disabled = locked || !(s === 0 || s === 3);
    ctl.manualExit.disabled = s !== 5;
    Array.prototype.forEach.call(document.querySelectorAll('.dpad .btn'), function (b) {
      b.disabled = !(s === 5 && !estop);
    });

    /* 心跳：手动 / 自动运行（含暂停）都要发，否则 10 s 租约超时会被控制面停车 */
    const hbOn = !estop && roslinkReady() && (s === 1 || s === 2 || s === 5);
    if (hbOn && !CTL.hbTimer) {
      CTL.hbTimer = setInterval(function () {
        if (roslinkReady()) bridge.publish(cfg.topics.heartbeat, 'std_msgs/Empty', {});
      }, 1000);
      ctlLog(s === 5 ? '手动模式：1 Hz 心跳已启动' : '自动导航：1 Hz 心跳已启动', 'ok');
    } else if (!hbOn && CTL.hbTimer) {
      clearInterval(CTL.hbTimer);
      CTL.hbTimer = null;
      driveLoop(false);
      CTL.pressed.clear();
      ctlLog('心跳已停止', 'sys');
    }

    ctl.clearGoals.disabled = !roslinkReady();
  }

  /* ---------- 数据源切换 ---------- */
  function useMock() {
    if (bridge) { bridge.close(); bridge = null; }
    S.mode = 'mock';
    S.running = false;
    sim.reset();
    logSeen = 0;
    lastResultCount = -1;
    ui.logList.innerHTML = '<li class="empty">等待开始</li>';
    ui.logCount.textContent = '0';
    ui.chipSource.textContent = 'MOCK';
    ui.chipLink.textContent = '本地模拟';
    ui.chipLink.style.color = '';
    ui.run.disabled = false;
    ui.run.textContent = '开始巡检';
    updateControl(null);
    updatePanels(sim.state);
  }

  function useRosBridge() {
    S.mode = 'rosbridge';
    S.running = true;
    sim.reset();
    logSeen = 0;
    lastResultCount = -1;
    ui.logList.innerHTML = '<li class="empty">正在连接 rosbridge…</li>';
    ui.chipSource.textContent = 'ROS2';
    ui.chipLink.textContent = '连接中';
    ui.run.disabled = true;
    ui.run.textContent = '实时监控中';

    bridge = window.RosBridge(cfg.rosbridge.url, cfg.topics, function (st) {
      if (st === 'open') {
        ui.chipLink.textContent = 'rosbridge 已连接';
        ui.chipLink.style.color = '#2ee6a8';
      } else if (st === 'closed' || st === 'error') {
        ui.chipLink.textContent = '连接失败 · 重试中';
        ui.chipLink.style.color = '#ff5f6d';
      } else if (st === 'connecting') {
        ui.chipLink.textContent = '连接中';
        ui.chipLink.style.color = '#ffb648';
      }
    });
    bridge.connect();
  }

  /* ---------- 控制 ---------- */
  ui.run.addEventListener('click', function () {
    if (S.mode === 'rosbridge') return;
    if (S.running) {
      S.running = false;
      ui.run.textContent = '继续巡检';
      return;
    }
    sim.start();
    S.running = true;
    ui.run.textContent = '暂停';
  });

  ui.reset.addEventListener('click', function () {
    if (S.mode === 'rosbridge') return;
    sim.reset();
    S.running = false;
    logSeen = 0;
    lastResultCount = -1;
    ui.run.textContent = '开始巡检';
    ui.logList.innerHTML = '<li class="empty">等待开始</li>';
    ui.logCount.textContent = '0';
    updatePanels(sim.state);
  });

  ui.speedSeg.addEventListener('click', function (e) {
    const btn = e.target.closest('.seg-btn');
    if (!btn) return;
    Array.prototype.forEach.call(ui.speedSeg.children, function (b) {
      b.classList.toggle('active', b === btn);
    });
    S.speed = parseFloat(btn.dataset.speed);
  });

  ui.source.addEventListener('change', function () {
    if (ui.source.value === 'rosbridge') useRosBridge();
    else useMock();
  });

  /* ---------- 巡检控制绑定（T-0007）---------- */
  ctl.start.addEventListener('click', function () { callCommand(CTL_CMD.START, 0); });
  ctl.pause.addEventListener('click', function () { callCommand(CTL_CMD.PAUSE, 0); });
  ctl.resume.addEventListener('click', function () { callCommand(CTL_CMD.RESUME, 0); });
  ctl.stop.addEventListener('click', function () {
    callCommand(CTL_CMD.STOP, 0);
    if (roslinkReady()) bridge.clearGoals().catch(function () {});
  });
  ctl.reset.addEventListener('click', function () {
    callCommand(CTL_CMD.RESET, 0);
    if (roslinkReady()) {
      /* D-055：控制面收到 RESET 后会发 /inspection/reset，nav_bridge 清队列并回起点、
         odom_path_publisher 清轨迹；这里再把看板本地的目标/规划残影一并抹掉 */
      bridge.clearGoals().catch(function () {});
      bridge.state.plan = [];
      bridge.state.goals = [];
      bridge.state.path = [];   /* 已走轨迹（绿线）也要清，否则回起点后旧轨迹还挂着 */
      bridge.state.nav = null;
      ctlLog('已重置：小车回起点、路径点与轨迹已清空', 'sys');
    }
  });
  ctl.estop.addEventListener('click', function () { callEstop(true); });
  ctl.estopRelease.addEventListener('click', function () { callEstop(false); });
  ctl.manual.addEventListener('click', function () {
    callCommand(CTL_CMD.ENTER_MANUAL, Number(ctl.speed.value));
  });
  ctl.manualExit.addEventListener('click', function () { callCommand(CTL_CMD.EXIT_MANUAL, 0); });

  /* ---------- 点图设点 + 清空（T-0008 / D-038）---------- */
  ui.map.addEventListener('click', function (e) {
    if (S.mode !== 'rosbridge' || !roslinkReady()) {
      ctlLog('点图设点需要「ROS 2 / rosbridge」数据源与 Nav2 导航模式', 'warn');
      return;
    }
    const rect = ui.map.getBoundingClientRect();
    const g = window.RenderMap.geom(rect.width, rect.height);
    const p = g.toWorld(e.clientX - rect.left, e.clientY - rect.top);
    if (p.x < D.xMin || p.x > D.xMax || p.y < D.yMin || p.y > D.yMax) return;
    const n = (view().goals || []).length;
    if (n >= cfg.nav.maxGoals) {
      ctlLog('目标点已达上限 ' + cfg.nav.maxGoals + ' 个', 'warn');
      return;
    }
    bridge.publishGoal(p.x, p.y, 0);
    ctlLog('设目标点 (' + p.x.toFixed(2) + ', ' + p.y.toFixed(2) + ')，已加入队列', 'ok');
  });

  ctl.clearGoals.addEventListener('click', function () {
    if (!roslinkReady()) {
      ctlLog('清空路径点需要先连接 rosbridge', 'warn');
      return;
    }
    bridge.clearGoals().then(function () {
      ctlLog('已清空目标点队列', 'sys');
    }).catch(function (err) {
      ctlLog('清空失败：' + err.message, 'warn');
    });
  });

  ctl.speed.addEventListener('input', function () {
    ctl.speedVal.textContent = Number(ctl.speed.value).toFixed(2);
  });
  ctl.speed.addEventListener('change', function () {
    const ins = bridge && bridge.state.inspection;
    if (ins && ins.state === 5) callCommand(CTL_CMD.SET_SPEED, Number(ctl.speed.value));
  });

  Array.prototype.forEach.call(document.querySelectorAll('.dpad .btn'), function (btn) {
    const dir = btn.getAttribute('data-dir');
    const press = function (ev) {
      ev.preventDefault();
      if (btn.disabled) return;
      CTL.pressed.add(dir);
      driveLoop(true);
      manualStep();
    };
    const release = function () {
      CTL.pressed.delete(dir);
      manualStep();
    };
    btn.addEventListener('mousedown', press);
    btn.addEventListener('mouseup', release);
    btn.addEventListener('mouseleave', release);
    btn.addEventListener('touchstart', press);
    btn.addEventListener('touchend', release);
  });

  const DRIVE_KEYS = ['w', 'a', 's', 'd', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'];

  /* ---------- 视角切换（2026-12-18：空格切第一/第三人称，第一人称 W/S 匀速调俯仰）---------- */
  function syncCamTag() {
    const third = window.RenderCam.view.mode === 'third';
    ui.camTag.textContent = third
      ? 'CAM-01 · 第三人称跟随 · 空格切换'
      : 'CAM-01 · 第一人称 · 空格切换 / W↑ S↓';
  }

  function toggleView() {
    const m = window.RenderCam.toggle();
    syncCamTag();
    ctlLog(m === 'third' ? '视角切换：第三人称跟随' : '视角切换：第一人称', 'sys');
  }

  window.addEventListener('keydown', function (e) {
    const tag = e.target && e.target.tagName;
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;

    if (e.code === 'Space' || e.key === ' ') {
      e.preventDefault();
      if (e.repeat) return;
      toggleView();
      return;
    }

    /* 第一人称下 W/S 调俯仰（第三人称仍留给手动遥控） */
    const k = String(e.key).toLowerCase();
    if (k === 'w' || k === 's') {
      if (window.RenderCam.view.mode !== 'first') return;
      e.preventDefault();
      window.RenderCam.key(k, true);
    }
  });

  window.addEventListener('keyup', function (e) {
    const k = String(e.key).toLowerCase();
    if (k === 'w' || k === 's') window.RenderCam.key(k, false);
  });

  /* 按钮等效空格（输入法/焦点占用空格时的兜底）；点完主动失焦，避免空格又触发按钮 */
  ui.camToggle.addEventListener('click', function (e) {
    if (e.currentTarget && e.currentTarget.blur) e.currentTarget.blur();
    toggleView();
  });

  window.addEventListener('keydown', function (e) {
    if (DRIVE_KEYS.indexOf(e.key) < 0) return;
    if (e.target && e.target.tagName === 'INPUT') return;
    /* 第一人称下 W/S 已被视角俯仰占用，不再驱动车体 */
    if (window.RenderCam.view.mode === 'first' && (e.key === 'w' || e.key === 's')) return;
    const ins = bridge && bridge.state.inspection;
    if (!ins || ins.state !== 5 || ins.estop) return;
    e.preventDefault();
    CTL.pressed.add(e.key);
    driveLoop(true);
    manualStep();
  });
  window.addEventListener('keyup', function (e) {
    if (DRIVE_KEYS.indexOf(e.key) < 0) return;
    CTL.pressed.delete(e.key);
    manualStep();
  });
  window.addEventListener('blur', collectKeys);

  /* ---------- 主循环 ---------- */
  let last = performance.now();
  let uiTimer = 0;

  function frame(now) {
    let dt = (now - last) / 1000;
    last = now;
    if (dt > 0.12) dt = 0.12;

    if (S.mode === 'mock' && S.running) sim.tick(dt * S.speed);
    if (S.mode === 'rosbridge' && bridge) bridge.state.clock += dt;

    const s = view();
    drainEvents(s);

    const m = fit(ui.map);
    window.RenderMap.draw(m.ctx, m.W, m.H, s);

    const c = fit(ui.cam);
    window.RenderCam.update(dt);
    const opts = (S.mode === 'rosbridge' && s.image) ? { image: s.image } : null;
    window.RenderCam.draw(c.ctx, c.W, c.H, s, opts);

    uiTimer += dt;
    if (uiTimer > 0.12) {
      uiTimer = 0;
      updatePanels(s);
    }

    requestAnimationFrame(frame);
  }

  /* ---------- 初始化 ---------- */
  ui.chipSource.textContent = S.mode === 'mock' ? 'MOCK' : 'ROS2';
  syncCamTag();
  updatePanels(sim.state);

  if (S.mode === 'rosbridge') {
    ui.source.value = 'rosbridge';
    useRosBridge();
  }

  requestAnimationFrame(frame);
})();
