// 巡检控制台前端逻辑（T-0007）
// 交互映射见 docs/CONTROL.md §5：命令走服务，按钮态由 /inspection/state 驱动。
(function () {
  'use strict';

  const STATE_TEXT = {
    0: '空闲', 1: '巡检中', 2: '已暂停', 3: '完成', 4: '故障', 5: '手动'
  };
  const STATE_CLASS = {
    0: 'idle', 1: 'auto', 2: 'paused', 3: 'auto', 4: 'fault', 5: 'manual'
  };

  const CMD = {
    START: 0, PAUSE: 1, RESUME: 2, STOP: 3, RESET: 4,
    SET_SPEED: 5, ENTER_MANUAL: 6, EXIT_MANUAL: 7
  };

  const SVC_CMD = '/inspection/command';
  const SVC_ESTOP = '/inspection/estop';
  const TYPE_CMD = 'corridor_interfaces/srv/InspectionCommand';
  const TYPE_ESTOP = 'corridor_interfaces/srv/EmergencyStop';
  const TOPIC_STATE = '/inspection/state';
  const TYPE_STATE = 'corridor_interfaces/msg/InspectionState';
  const TOPIC_CMD_VEL = '/control/cmd_vel';
  const TOPIC_HEARTBEAT = '/control/heartbeat';

  const clientId = (function () {
    if (window.crypto && typeof window.crypto.randomUUID === 'function') {
      return window.crypto.randomUUID();
    }
    return 'web-' + Math.random().toString(16).slice(2) + '-' + Date.now().toString(16);
  })();

  let bridge = null;
  let state = null;
  let heartbeatTimer = null;
  let cmdTimer = null;
  const pressed = new Set();

  const $ = (id) => document.getElementById(id);

  function log(text, kind) {
    const box = $('log');
    const line = document.createElement('div');
    const stamp = new Date().toLocaleTimeString('zh-CN', { hour12: false });
    line.textContent = '[' + stamp + '] ' + text;
    if (kind) line.className = kind;
    box.appendChild(line);
    box.scrollTop = box.scrollHeight;
    while (box.childElementCount > 300) box.removeChild(box.firstChild);
  }

  function setButtons() {
    const s = state ? state.state : -1;
    const estop = !!(state && state.estop);
    const locked = estop || s === 4;
    $('btnStart').disabled = locked || !(s === 0 || s === 3);
    $('btnPause').disabled = locked || s !== 1;
    $('btnResume').disabled = locked || s !== 2;
    $('btnStop').disabled = estop ? false : !(s === 1 || s === 2 || s === 5);
    $('btnReset').disabled = s !== 0 && s !== 3;
    $('btnEstop').disabled = estop;
    $('btnEstopRelease').disabled = !estop;
    $('btnManual').disabled = locked || !(s === 0 || s === 3);
    $('btnManualExit').disabled = s !== 5;
    document.querySelectorAll('.pad button[data-dir]').forEach((b) => {
      b.disabled = !(s === 5) || estop;
    });
  }

  function renderState(msg) {
    state = msg;
    const s = msg.state;
    $('lamp').className = 'lamp ' + (STATE_CLASS[s] || 'idle');
    $('stateText').textContent = STATE_TEXT[s] || ('未知(' + s + ')');
    $('modeText').textContent = '模式：' + (msg.mode || '-');
    $('kvState').textContent = STATE_TEXT[s] || String(s);
    $('kvMode').textContent = msg.mode || '-';
    $('kvSpeed').textContent = Number(msg.speed_limit_mps).toFixed(2);
    $('kvProgress').textContent = (Number(msg.progress) * 100).toFixed(1) + ' %';
    $('kvRecognized').textContent = msg.recognized + ' / ' + msg.total;
    $('kvDetail').textContent = msg.detail || '-';
    $('kvClient').textContent = msg.mode === 'manual' ? '本页（手动）' : '-';
    $('estopBanner').className = msg.estop ? 'banner on' : 'banner';
    setButtons();

    // 手动(5)/自动运行(1)：1 Hz 心跳；两种模式都要保活，否则 10 s 租约会把车停下
    // 退出即停发，交给看门狗/租约兜底（页面关掉后自动巡检最多再跑 10 s）
    const needHeartbeat = (s === 5 || s === 1) && !msg.estop && bridge && bridge.ready;
    if (needHeartbeat && !heartbeatTimer) {
      heartbeatTimer = setInterval(() => {
        try { bridge.publish(TOPIC_HEARTBEAT, 'std_msgs/Empty', {}); } catch (e) { /* 忽略 */ }
      }, 1000);
      log(s === 5 ? '手动模式：心跳已启动（1 Hz）' : '自动巡检：心跳已启动（1 Hz）');
    } else if (!needHeartbeat && heartbeatTimer) {
      clearInterval(heartbeatTimer);
      heartbeatTimer = null;
      log('心跳已停止（本页不再持有控制权）');
    }
  }

  function updateSpeedLabel() {
    $('speedValue').textContent = Number($('speed').value).toFixed(2);
  }

  async function callCommand(command, speedLimit) {
    try {
      const values = await bridge.callService(SVC_CMD, TYPE_CMD, {
        command: command,
        speed_limit_mps: Number(speedLimit || 0),
        client_id: clientId
      });
      if (values.accepted) {
        log('命令 ' + command + ' 已执行 → 状态 ' + (STATE_TEXT[values.state] || values.state), 'ok');
      } else {
        log('命令 ' + command + ' 被拒绝：' + (values.message || '未知原因'), 'err');
      }
      return values;
    } catch (e) {
      log('命令 ' + command + ' 调用失败：' + e.message, 'err');
      return null;
    }
  }

  async function callEstop(engage) {
    try {
      const values = await bridge.callService(SVC_ESTOP, TYPE_ESTOP, {
        engage: engage,
        client_id: clientId
      });
      log(engage ? '急停已下发' : '急停已解除（需再点停止回到空闲）', engage ? 'err' : 'ok');
      return values;
    } catch (e) {
      log('急停调用失败：' + e.message, 'err');
      return null;
    }
  }

  function publishManual(linear, angular) {
    if (!bridge || !bridge.ready) return;
    try {
      bridge.publish(TOPIC_CMD_VEL, 'geometry_msgs/Twist', {
        linear: { x: linear, y: 0.0, z: 0.0 },
        angular: { x: 0.0, y: 0.0, z: angular }
      });
    } catch (e) { /* 连接断开时忽略 */ }
  }

  function manualStep() {
    const speed = Number($('speed').value);
    let linear = 0;
    let angular = 0;
    if (pressed.has('w') || pressed.has('ArrowUp')) linear += speed;
    if (pressed.has('s') || pressed.has('ArrowDown')) linear -= speed * 0.6;
    if (pressed.has('a') || pressed.has('ArrowLeft')) angular += 0.6;
    if (pressed.has('d') || pressed.has('ArrowRight')) angular -= 0.6;
    publishManual(linear, angular);
  }

  function startCmdLoop() {
    if (cmdTimer) return;
    cmdTimer = setInterval(() => {
      if (pressed.size > 0) manualStep();
    }, 100);
  }

  function bindKeys() {
    const keys = ['w', 'a', 's', 'd', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'];
    window.addEventListener('keydown', (e) => {
      if (keys.indexOf(e.key) >= 0) {
        e.preventDefault();
        pressed.add(e.key);
        startCmdLoop();
        manualStep();
      }
    });
    window.addEventListener('keyup', (e) => {
      if (keys.indexOf(e.key) >= 0) {
        pressed.delete(e.key);
        manualStep();
      }
    });
    window.addEventListener('blur', () => {
      pressed.clear();
      publishManual(0, 0);
    });
    window.addEventListener('beforeunload', () => {
      publishManual(0, 0);
    });
  }

  function bindButtons() {
    $('btnStart').onclick = () => callCommand(CMD.START, 0);
    $('btnPause').onclick = () => callCommand(CMD.PAUSE, 0);
    $('btnResume').onclick = () => callCommand(CMD.RESUME, 0);
    $('btnStop').onclick = () => callCommand(CMD.STOP, 0);
    $('btnReset').onclick = () => callCommand(CMD.RESET, 0);
    $('btnEstop').onclick = () => callEstop(true);
    $('btnEstopRelease').onclick = () => callEstop(false);
    $('btnManual').onclick = () => callCommand(CMD.ENTER_MANUAL, Number($('speed').value));
    $('btnManualExit').onclick = () => callCommand(CMD.EXIT_MANUAL, 0);

    document.querySelectorAll('.pad button[data-dir]').forEach((btn) => {
      const dir = btn.getAttribute('data-dir');
      const press = (ev) => {
        ev.preventDefault();
        pressed.add(dir);
        startCmdLoop();
        manualStep();
      };
      const release = () => {
        pressed.delete(dir);
        manualStep();
      };
      btn.addEventListener('mousedown', press);
      btn.addEventListener('mouseup', release);
      btn.addEventListener('mouseleave', release);
      btn.addEventListener('touchstart', press);
      btn.addEventListener('touchend', release);
    });

    $('speed').addEventListener('input', updateSpeedLabel);
    $('speed').addEventListener('change', () => {
      if (state && (state.state === 5)) {
        callCommand(CMD.SET_SPEED, Number($('speed').value));
      }
    });
  }

  function connect() {
    bridge = new RosBridge(9091);
    bridge.onStatus = (status, url) => {
      $('wsUrl').textContent = url || '-';
      if (status === 'connected') {
        log('已连接 rosbridge：' + url, 'ok');
        bridge.subscribe(TOPIC_STATE, TYPE_STATE, renderState, { throttle_rate: 200 });
      } else if (status === 'disconnected') {
        log('rosbridge 连接断开，2 s 后重连', 'err');
        state = null;
        setButtons();
      }
    };
    bridge.connect();
  }

  document.addEventListener('DOMContentLoaded', () => {
    $('clientIdHint').textContent = '本页 client_id：' + clientId;
    updateSpeedLabel();
    bindButtons();
    bindKeys();
    setButtons();
    connect();
  });
})();
