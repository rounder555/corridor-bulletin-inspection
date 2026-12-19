/* 世界模型：走廊几何、公告栏纹理、障碍、行人、巡检路线、雷达射线 */
window.WORLD = (function () {
  'use strict';

  const data = {
    xMin: -10, xMax: 10,
    yMin: -1.5, yMax: 1.5,
    height: 3,

    boards: [
      { id: 'notice_01', label: 'A', x: -6.0, side: 1, w: 1.2, h: 0.9, z0: 1.0,
        title: '社团招新', subtitle: '周五 18:30 · 体育馆', tag: '校园活动', conf: 0.95,
        theme: { bg: '#f6efe0', ink: '#8a2b1b', accent: '#c0392b', line: '#d9c7a6' } },
      { id: 'notice_02', label: 'B', x: 2.0, side: 1, w: 1.2, h: 0.9, z0: 1.0,
        title: '期末考试安排', subtitle: '1 月 6 日 — 1 月 17 日', tag: '教务通知', conf: 0.92,
        theme: { bg: '#edf3fb', ink: '#1b3f76', accent: '#2f6fd0', line: '#c2d4ea' } },
      { id: 'notice_03', label: 'C', x: -2.0, side: -1, w: 1.2, h: 0.9, z0: 1.0,
        title: '实验室安全须知', subtitle: '佩戴护具 · 禁止饮食', tag: '安全提示', conf: 0.88,
        theme: { bg: '#edf7ee', ink: '#1d5c34', accent: '#2f9e58', line: '#c3e0c9' } },
      { id: 'notice_04', label: 'D', x: 6.0, side: -1, w: 1.2, h: 0.9, z0: 1.0,
        title: '失物招领', subtitle: '图书馆一层 服务台', tag: '生活服务', conf: 0.94,
        theme: { bg: '#fdf6e4', ink: '#6b4c14', accent: '#d99a1f', line: '#e6d5a8' } }
    ],

    /* 与 corridor.world 一致：window_n0/n1 在北墙（y=+1.49），s0/s1 在南墙 */
    windows: [
      { x: -9.0, side: 1, w: 1.0, z0: 1.1, z1: 2.3 },
      { x: 6.0, side: 1, w: 1.0, z0: 1.1, z1: 2.3 },
      { x: -6.0, side: -1, w: 1.0, z0: 1.1, z1: 2.3 },
      { x: 9.0, side: -1, w: 1.0, z0: 1.1, z1: 2.3 }
    ],

    signs: [
      { x: 0.0, side: 1, text: '→ 东侧走廊' },
      { x: 0.0, side: -1, text: '← 西侧走廊' }
    ],

    /* 与 corridor.world 一致：垃圾桶 (-8,+1)/(+8,-1)、花盆 (-4,-1)/(+4,+1)、篮球 (-4,0)/(+4,0) */
    obstacles: [
      { type: 'trash', x: -8.0, y: 1.0, r: 0.15, h: 0.50, color: '#4a5a6a' },
      { type: 'trash', x: 8.0, y: -1.0, r: 0.15, h: 0.50, color: '#4a5a6a' },
      { type: 'pot', x: -4.0, y: -1.0, r: 0.22, h: 0.42, color: '#8a5a3b' },
      { type: 'pot', x: 4.0, y: 1.0, r: 0.22, h: 0.42, color: '#8a5a3b' },
      { type: 'ball', x: -4.0, y: 0.0, r: 0.12, h: 0.24, color: '#e06a12' },
      { type: 'ball', x: 4.0, y: 0.0, r: 0.12, h: 0.24, color: '#e06a12' }
    ],

    pedestrians: [
      { id: 'ped_01', x: -5.0, y: -0.40, dir: 1, speed: 0.55, color: '#ff7a59' },
      { id: 'ped_02', x: 4.2, y: 0.42, dir: -1, speed: 0.45, color: '#ffa06b' }
    ],

    /* 与 spawn_entity 一致（x=-8, y=0, yaw=0） */
    start: { x: -8.0, y: 0, yaw: 0 },

    /* 与 corridor_patrol 的航点一一对应：4 个公告栏停靠点 + 2 个篮球让位点（去/回各一次）+ 回起点 */
    route: [
      { x: -6.0, y: -0.51, look: 'notice_01', stop: 3.0 },
      { x: -4.0, y: 0.80 },
      { x: -2.0, y: 0.51, look: 'notice_03', stop: 3.0 },
      { x: 2.0, y: -0.51, look: 'notice_02', stop: 3.0 },
      { x: 4.0, y: -0.80 },
      { x: 6.0, y: 0.51, look: 'notice_04', stop: 3.0 },
      { x: 4.0, y: -0.80 },
      { x: -4.0, y: 0.80 },
      { x: -8.0, y: 0.0, stop: 0 }
    ]
  };

  /* ---------- 颜色明暗 ---------- */
  function shade(hex, k) {
    const n = parseInt(hex.slice(1), 16);
    const r = Math.min(255, Math.round(((n >> 16) & 255) * k));
    const g = Math.min(255, Math.round(((n >> 8) & 255) * k));
    const b = Math.min(255, Math.round((n & 255) * k));
    return 'rgb(' + r + ',' + g + ',' + b + ')';
  }

  /* ---------- 公告栏纹理 ---------- */
  const texCache = {};

  function boardTexture(board) {
    if (texCache[board.id]) return texCache[board.id];
    const W = 512, H = 384;
    const cv = document.createElement('canvas');
    cv.width = W; cv.height = H;
    const c = cv.getContext('2d');
    const th = board.theme;

    c.fillStyle = th.bg;
    c.fillRect(0, 0, W, H);

    c.strokeStyle = th.line;
    c.lineWidth = 6;
    c.strokeRect(14, 14, W - 28, H - 28);

    c.fillStyle = th.accent;
    c.fillRect(14, 14, W - 28, 58);

    c.fillStyle = '#ffffff';
    c.font = '600 26px "Microsoft YaHei", sans-serif';
    c.textBaseline = 'middle';
    c.fillText(board.tag, 34, 44);

    c.textAlign = 'right';
    c.font = '500 22px "Microsoft YaHei", sans-serif';
    c.fillText('公告栏 ' + board.label, W - 34, 44);
    c.textAlign = 'left';

    c.fillStyle = th.ink;
    c.font = '700 56px "Microsoft YaHei", sans-serif';
    c.fillText(board.title, 34, 150);

    c.fillStyle = th.ink;
    c.font = '400 26px "Microsoft YaHei", sans-serif';
    c.fillText(board.subtitle, 34, 208);

    c.fillStyle = th.line;
    for (let i = 0; i < 3; i++) {
      c.fillRect(34, 248 + i * 22, W - 68 - i * 60, 8);
    }

    c.fillStyle = th.accent;
    c.globalAlpha = 0.85;
    c.fillRect(34, 322, 120, 30);
    c.globalAlpha = 1;

    c.fillStyle = '#ffffff';
    c.font = '500 18px "Microsoft YaHei", sans-serif';
    c.fillText('扫码查看详情', 46, 338);

    texCache[board.id] = cv;
    return cv;
  }

  /* ---------- 2D 雷达射线 ---------- */
  function raycast(px, py, pedList, opts) {
    const RAYS = (opts && opts.rays) || 180;
    const MAX = (opts && opts.max) || 9.5;
    const circles = [];
    for (const o of data.obstacles) circles.push({ x: o.x, y: o.y, r: o.r });
    if (pedList) for (const p of pedList) circles.push({ x: p.x, y: p.y, r: 0.28 });

    const out = [];
    for (let i = 0; i < RAYS; i++) {
      const a = -Math.PI + (i / RAYS) * Math.PI * 2;
      const dx = Math.cos(a), dy = Math.sin(a);
      let t = Infinity;

      if (dx > 1e-6) t = Math.min(t, (data.xMax - px) / dx);
      else if (dx < -1e-6) t = Math.min(t, (data.xMin - px) / dx);
      if (dy > 1e-6) t = Math.min(t, (data.yMax - py) / dy);
      else if (dy < -1e-6) t = Math.min(t, (data.yMin - py) / dy);

      for (const c of circles) {
        const ox = px - c.x, oy = py - c.y;
        const b = ox * dx + oy * dy;
        const cc = ox * ox + oy * oy - c.r * c.r;
        const disc = b * b - cc;
        if (disc < 0) continue;
        const sq = Math.sqrt(disc);
        const t0 = -b - sq;
        if (t0 > 0.05 && t0 < t) t = t0;
      }

      if (!isFinite(t) || t > MAX) t = MAX;
      if (t < 0.03) t = 0.03;
      out.push({ x: px + dx * t, y: py + dy * t, d: t });
    }
    return out;
  }

  return { data: data, shade: shade, boardTexture: boardTexture, raycast: raycast };
})();
