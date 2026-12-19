/* 机器人第一视角：按位姿投影走廊、公告栏纹理、障碍与行人 */
window.RenderCam = {
  /* 视角状态（2026-12-18 用户需求）：空格切第一/第三人称；第一人称下 W/S 匀速调俯仰 */
  view: { mode: 'first', pitch: 0, pitchMax: 0.55, pitchMin: -0.45 },
  PITCH_RATE: 0.38,          // rad/s ≈ 22°/s，匀速（按住持续变化，松开即停）
  _keys: { w: false, s: false },

  toggle: function () {
    this.setMode(this.view.mode === 'first' ? 'third' : 'first');
    return this.view.mode;
  },

  setMode: function (mode) {
    this.view.mode = mode === 'third' ? 'third' : 'first';
    return this.view.mode;
  },

  /* W/S 按住状态（仅第一人称生效） */
  key: function (k, down) {
    if (k === 'w' || k === 's') this._keys[k] = !!down;
  },

  update: function (dt) {
    if (this.view.mode !== 'first') {
      this._keys.w = false;
      this._keys.s = false;
      return;
    }
    const d = this.PITCH_RATE * dt;
    if (this._keys.w) this.view.pitch = Math.min(this.view.pitchMax, this.view.pitch + d);
    if (this._keys.s) this.view.pitch = Math.max(this.view.pitchMin, this.view.pitch - d);
  },

  draw: function (ctx, W, H, s, opts) {
    'use strict';

    ctx.clearRect(0, 0, W, H);

    /* 真实图像模式（rosbridge 接入后）：真实相机只有第一人称画面 */
    if (opts && opts.image && this.view.mode === 'first') {
      const img = opts.image;
      const ir = img.width / img.height;
      const cr = W / H;
      let dw = W, dh = H, dx = 0, dy = 0;
      if (ir > cr) { dh = H; dw = H * ir; dx = (W - dw) / 2; }
      else { dw = W; dh = W / ir; dy = (H - dh) / 2; }
      ctx.fillStyle = '#05080c';
      ctx.fillRect(0, 0, W, H);
      ctx.drawImage(img, dx, dy, dw, dh);
      this.hud(ctx, W, H, s, true, { third: false, pitch: 0 });
      return;
    }

    const D = window.WORLD.data;
    const r = s.robot;
    const third = this.view.mode === 'third';
    let cam, pitch;
    if (third) {
      /* 第三人称：相机挂在车后上方，俯角固定，看得见车体与前方走廊 */
      const back = 2.6, up = 1.45;
      cam = {
        x: r.x - Math.cos(r.yaw) * back,
        y: r.y - Math.sin(r.yaw) * back,
        z: up,
        yaw: r.yaw
      };
      pitch = -0.22;
    } else {
      cam = { x: r.x, y: r.y, z: 0.62, yaw: r.yaw };
      pitch = this.view.pitch;
    }

    const fov = 74 * Math.PI / 180;
    const fx = (W / 2) / Math.tan(fov / 2);
    const cx = W / 2, cy = H / 2;
    const sinY = Math.sin(cam.yaw), cosY = Math.cos(cam.yaw);
    const cosP = Math.cos(pitch), sinP = Math.sin(pitch);

    /* 先按 yaw 旋转，再按俯仰 pitch 绕相机 x 轴旋转（抬头为正） */
    function toCam(px, py, pz) {
      const dx = px - cam.x, dy = py - cam.y;
      const X = dx * sinY - dy * cosY;
      const Zt = dx * cosY + dy * sinY;
      const Yw = pz - cam.z;
      return {
        X: X,
        Y: Yw * cosP - Zt * sinP,
        Z: Yw * sinP + Zt * cosP
      };
    }

    const NEAR = 0.14;

    function clipNear(poly) {
      const out = [];
      for (let i = 0; i < poly.length; i++) {
        const a = poly[i], b = poly[(i + 1) % poly.length];
        const ain = a.Z >= NEAR, bin = b.Z >= NEAR;
        if (ain) out.push(a);
        if (ain !== bin) {
          const t = (NEAR - a.Z) / (b.Z - a.Z);
          out.push({ X: a.X + (b.X - a.X) * t, Y: a.Y + (b.Y - a.Y) * t, Z: NEAR });
        }
      }
      return out;
    }

    function proj(c) {
      return [cx + fx * c.X / c.Z, cy - fx * c.Y / c.Z];
    }

    const items = [];

    /* 背景（远处雾） */
    const bg = ctx.createLinearGradient(0, 0, 0, H);
    bg.addColorStop(0, '#1a2330');
    bg.addColorStop(0.55, '#232f3e');
    bg.addColorStop(1, '#1b2431');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, W, H);

    function addQuad(pts, baseHex, o) {
      const camPts = pts.map(function (p) { return toCam(p[0], p[1], p[2]); });
      const clipped = clipNear(camPts);
      if (clipped.length < 3) return;
      let sum = 0;
      for (const c of clipped) sum += c.Z;
      let d = sum / clipped.length;
      d -= (o && o.bias) || 0;
      if (d <= 0.05) return;
      const k = Math.max(0.34, Math.min(1.06, 1.06 - d / 16));
      const fill = (o && o.fill) || window.WORLD.shade(baseHex, k);
      items.push({
        d: d,
        draw: function () {
          ctx.beginPath();
          for (let i = 0; i < clipped.length; i++) {
            const p = proj(clipped[i]);
            if (i === 0) ctx.moveTo(p[0], p[1]); else ctx.lineTo(p[0], p[1]);
          }
          ctx.closePath();
          ctx.fillStyle = fill;
          ctx.fill();
          if (o && o.stroke) {
            ctx.strokeStyle = o.stroke;
            ctx.lineWidth = 1;
            ctx.stroke();
          }
        }
      });
    }

    /* 吊顶 */
    const SEG = 1.0;
    for (let x = D.xMin; x < D.xMax - 1e-6; x += SEG) {
      const x2 = Math.min(x + SEG, D.xMax);
      addQuad([[x, D.yMin, D.height], [x2, D.yMin, D.height], [x2, D.yMax, D.height], [x, D.yMax, D.height]],
        '#2a3442', { bias: 0.4 });
    }

    /* 地面（带地砖明暗） */
    let k = 0;
    for (let x = D.xMin; x < D.xMax - 1e-6; x += SEG) {
      const x2 = Math.min(x + SEG, D.xMax);
      addQuad([[x, D.yMin, 0], [x2, D.yMin, 0], [x2, D.yMax, 0], [x, D.yMax, 0]],
        (k++ % 2 === 0) ? '#6e7986' : '#7a8592', { bias: 0.2 });
    }

    /* 地面安全标线 */
    for (let x = D.xMin; x < D.xMax - 1e-6; x += SEG) {
      const x2 = Math.min(x + SEG, D.xMax);
      [D.yMin + 1.25, D.yMax - 1.25].forEach(function (yy) {
        addQuad([[x, yy - 0.05, 0.012], [x2, yy - 0.05, 0.012], [x2, yy + 0.05, 0.012], [x, yy + 0.05, 0.012]],
          '#d9a63c', { bias: 0.12 });
      });
    }

    /* 墙面 */
    k = 0;
    for (let x = D.xMin; x < D.xMax - 1e-6; x += SEG) {
      const x2 = Math.min(x + SEG, D.xMax);
      const c1 = (k++ % 2 === 0) ? '#b3bec9' : '#acb7c2';
      addQuad([[x, D.yMin, 0], [x2, D.yMin, 0], [x2, D.yMin, D.height], [x, D.yMin, D.height]], c1);
      addQuad([[x, D.yMax, 0], [x2, D.yMax, 0], [x2, D.yMax, D.height], [x, D.yMax, D.height]], c1);
      /* 踢脚线 */
      addQuad([[x, D.yMin + 0.012, 0], [x2, D.yMin + 0.012, 0], [x2, D.yMin + 0.012, 0.12], [x, D.yMin + 0.012, 0.12]],
        '#5a6572', { bias: 0.05 });
      addQuad([[x, D.yMax - 0.012, 0], [x2, D.yMax - 0.012, 0], [x2, D.yMax - 0.012, 0.12], [x, D.yMax - 0.012, 0.12]],
        '#5a6572', { bias: 0.05 });
    }

    /* 走廊两端 */
    addQuad([[D.xMin, D.yMin, 0], [D.xMin, D.yMax, 0], [D.xMin, D.yMax, D.height], [D.xMin, D.yMin, D.height]], '#8b96a2');
    addQuad([[D.xMax, D.yMin, 0], [D.xMax, D.yMax, 0], [D.xMax, D.yMax, D.height], [D.xMax, D.yMin, D.height]], '#939eaa');

    /* 窗户 */
    for (const wn of D.windows) {
      const y = wn.side > 0 ? D.yMax - 0.03 : D.yMin + 0.03;
      const a = wn.x - wn.w / 2, b = wn.x + wn.w / 2;
      addQuad([[a, y, wn.z0], [b, y, wn.z0], [b, y, wn.z1], [a, y, wn.z1]], '#7fc6e8',
        { bias: 0.05, stroke: 'rgba(220, 240, 255, 0.7)' });
      addQuad([[a, y, wn.z0 - 0.06], [b, y, wn.z0 - 0.06], [b, y, wn.z0], [a, y, wn.z0]], '#cfd8e2', { bias: 0.05 });
    }

    /* 公告栏（按竖条切片，逐条做纹理映射） */
    const N = 8;
    for (const b of D.boards) {
      const tex = window.WORLD.boardTexture(b);
      const yWall = b.side > 0 ? D.yMax - 0.02 : D.yMin + 0.02;
      const x0 = b.x - b.w / 2, x1 = b.x + b.w / 2;
      const z0 = b.z0, z1 = b.z0 + b.h;

      for (let i = 0; i < N; i++) {
        const pa = x0 + (x1 - x0) * i / N;
        const pb = x0 + (x1 - x0) * (i + 1) / N;
        const camPts = [
          toCam(pa, yWall, z0), toCam(pb, yWall, z0),
          toCam(pb, yWall, z1), toCam(pa, yWall, z1)
        ];
        const clipped = clipNear(camPts);
        if (clipped.length < 3) continue;
        let sum = 0;
        for (const c of clipped) sum += c.Z;
        const d = sum / clipped.length - 0.06;
        if (d < 0.2) continue;

        items.push({
          d: d,
          draw: (function (idx) {
            return function () {
              const pts = clipped.map(proj);
              let xa = Infinity, xb = -Infinity, ya = Infinity, yb = -Infinity;
              for (const p of pts) {
                if (p[0] < xa) xa = p[0];
                if (p[0] > xb) xb = p[0];
                if (p[1] < ya) ya = p[1];
                if (p[1] > yb) yb = p[1];
              }
              const dw = xb - xa, dh = yb - ya;
              if (dw < 0.35 || dh < 0.35) return;

              ctx.save();
              ctx.beginPath();
              for (let j = 0; j < pts.length; j++) {
                if (j === 0) ctx.moveTo(pts[j][0], pts[j][1]);
                else ctx.lineTo(pts[j][0], pts[j][1]);
              }
              ctx.closePath();
              ctx.clip();
              const sw = tex.width / N;
              ctx.drawImage(tex, idx * sw, 0, sw, tex.height, xa, ya, dw, dh);
              ctx.restore();

              ctx.beginPath();
              for (let j = 0; j < pts.length; j++) {
                if (j === 0) ctx.moveTo(pts[j][0], pts[j][1]);
                else ctx.lineTo(pts[j][0], pts[j][1]);
              }
              ctx.closePath();
              ctx.strokeStyle = 'rgba(255, 255, 255, 0.30)';
              ctx.lineWidth = 1;
              ctx.stroke();
            };
          })(i)
        });
      }
    }

    /* 指示标识 */
    for (const sg of D.signs) {
      const y = sg.side > 0 ? D.yMax - 0.02 : D.yMin + 0.02;
      const a = sg.x - 0.3, b = sg.x + 0.3;
      addQuad([[a, y, 1.75], [b, y, 1.75], [b, y, 2.05], [a, y, 2.05]], '#2b6fa8', { bias: 0.05 });
    }

    /* 第三人称：把车体画出来（第一人称不画，避免挡住镜头） */
    if (third) {
      const BL = 0.36, BW = 0.32, BH = 0.22, BZ = 0.02;
      const cyaw = Math.cos(r.yaw), syaw = Math.sin(r.yaw);
      function corner(lx, ly, z) {
        return [r.x + lx * cyaw - ly * syaw, r.y + lx * syaw + ly * cyaw, z];
      }
      const lo = [corner(BL / 2, BW / 2, BZ), corner(BL / 2, -BW / 2, BZ),
        corner(-BL / 2, -BW / 2, BZ), corner(-BL / 2, BW / 2, BZ)];
      const hi = lo.map(function (p) { return [p[0], p[1], BZ + BH]; });
      addQuad(hi, '#33465a', { fill: '#33465a', stroke: 'rgba(46, 230, 168, 0.85)' });
      for (let i = 0; i < 4; i++) {
        const j = (i + 1) % 4;
        addQuad([lo[i], lo[j], hi[j], hi[i]], '#22303e',
          { fill: '#22303e', stroke: 'rgba(46, 230, 168, 0.45)' });
      }
      /* 车头朝向标记 */
      addQuad([corner(BL / 2 - 0.06, BW / 2 - 0.05, BZ + BH + 0.002),
        corner(BL / 2 - 0.06, -(BW / 2 - 0.05), BZ + BH + 0.002),
        corner(BL / 2, 0, BZ + BH + 0.002),
        corner(BL / 2 - 0.06, BW / 2 - 0.05, BZ + BH + 0.002)],
        '#2ee6a8', { fill: '#2ee6a8' });
    }

    /* 静态障碍 */
    const now = performance.now() / 1000;
    for (const o of D.obstacles) {
      const c = toCam(o.x, o.y, o.h / 2);
      if (c.Z < 0.3) continue;
      items.push({
        d: c.Z - 0.05,
        draw: (function (ob) {
          return function () {
            /* 底/顶都走同一条投影（含 pitch），否则俯仰时障碍物会和地面脱节 */
            const footP = proj(toCam(ob.x, ob.y, 0));
            const headP = proj(toCam(ob.x, ob.y, ob.h));
            const px = footP[0];
            const foot = footP[1];
            const top = headP[1];
            const wpx = ob.r * 2 * (fx / c.Z);
            const hpx = Math.max(2, foot - top);

            /* 影子 */
            ctx.beginPath();
            ctx.ellipse(px, foot, wpx * 0.62, wpx * 0.22, 0, 0, Math.PI * 2);
            ctx.fillStyle = 'rgba(0, 0, 0, 0.28)';
            ctx.fill();

            if (ob.type === 'trash') {
              ctx.fillStyle = window.WORLD.shade(ob.color, Math.max(0.45, Math.min(1.05, 1.1 - c.Z / 26)));
              ctx.beginPath();
              ctx.moveTo(px - wpx / 2, top + hpx * 0.1);
              ctx.lineTo(px + wpx / 2, top + hpx * 0.1);
              ctx.lineTo(px + wpx * 0.42, top + hpx);
              ctx.lineTo(px - wpx * 0.42, top + hpx);
              ctx.closePath();
              ctx.fill();
              ctx.beginPath();
              ctx.ellipse(px, top + hpx * 0.1, wpx / 2, wpx * 0.16, 0, 0, Math.PI * 2);
              ctx.fillStyle = 'rgba(190, 205, 220, 0.9)';
              ctx.fill();
            } else {
              ctx.fillStyle = window.WORLD.shade(ob.color, Math.max(0.45, Math.min(1.05, 1.1 - c.Z / 26)));
              ctx.beginPath();
              ctx.moveTo(px - wpx / 2, top);
              ctx.lineTo(px + wpx / 2, top);
              ctx.lineTo(px + wpx * 0.38, top + hpx);
              ctx.lineTo(px - wpx * 0.38, top + hpx);
              ctx.closePath();
              ctx.fill();
              /* 绿植 */
              ctx.beginPath();
              ctx.arc(px, top - hpx * 0.42, wpx * 0.52, 0, Math.PI * 2);
              ctx.fillStyle = window.WORLD.shade('#2f7d46', Math.max(0.5, 1.05 - c.Z / 28));
              ctx.fill();
            }
          };
        })(o)
      });
    }

    /* 行人 */
    for (const p of s.peds || []) {
      const c = toCam(p.x, p.y, 0.9);
      if (c.Z < 0.32) continue;
      items.push({
        d: c.Z - 0.08,
        draw: (function (ped) {
          return function () {
            const footP = proj(toCam(ped.x, ped.y, 0));
            const headP = proj(toCam(ped.x, ped.y, 1.7));
            const px = footP[0];
            const foot = footP[1];
            const top = headP[1];
            const hpx = Math.max(4, foot - top);
            const wpx = 0.46 * (fx / c.Z);
            const kk = Math.max(0.5, Math.min(1.05, 1.12 - c.Z / 26));
            const swing = Math.sin(now * 6 + (ped.id === 'ped_01' ? 0 : 1.6)) * 0.16;

            /* 影子 */
            ctx.beginPath();
            ctx.ellipse(px, foot, wpx * 0.65, wpx * 0.2, 0, 0, Math.PI * 2);
            ctx.fillStyle = 'rgba(0, 0, 0, 0.3)';
            ctx.fill();

            /* 腿 */
            ctx.strokeStyle = window.WORLD.shade('#2f3b4a', kk);
            ctx.lineWidth = Math.max(1.2, wpx * 0.18);
            ctx.beginPath();
            ctx.moveTo(px - wpx * 0.15, top + hpx * 0.62);
            ctx.lineTo(px - wpx * 0.15 + swing * wpx, foot);
            ctx.moveTo(px + wpx * 0.15, top + hpx * 0.62);
            ctx.lineTo(px + wpx * 0.15 - swing * wpx, foot);
            ctx.stroke();

            /* 躯干 */
            ctx.fillStyle = window.WORLD.shade(ped.color, kk);
            const tw = wpx * 0.72, th = hpx * 0.34;
            const tx = px - tw / 2, ty = top + hpx * 0.26;
            ctx.beginPath();
            if (ctx.roundRect) ctx.roundRect(tx, ty, tw, th, Math.max(2, tw * 0.22));
            else ctx.rect(tx, ty, tw, th);
            ctx.fill();

            /* 头 */
            ctx.beginPath();
            ctx.arc(px, top + hpx * 0.13, hpx * 0.075, 0, Math.PI * 2);
            ctx.fillStyle = window.WORLD.shade('#e6c9a8', kk);
            ctx.fill();
          };
        })(p)
      });
    }

    /* 从远到近绘制 */
    items.sort(function (a, b) { return b.d - a.d; });
    for (const it of items) it.draw();

    /* 暗角 */
    const vg = ctx.createRadialGradient(W / 2, H / 2, Math.min(W, H) * 0.28, W / 2, H / 2, Math.max(W, H) * 0.78);
    vg.addColorStop(0, 'rgba(0,0,0,0)');
    vg.addColorStop(1, 'rgba(0,0,0,0.55)');
    ctx.fillStyle = vg;
    ctx.fillRect(0, 0, W, H);

    this.hud(ctx, W, H, s, false, { third: third, pitch: pitch });
  },

  hud: function (ctx, W, H, s, isImage, viewInfo) {
    'use strict';
    const r = s.robot;
    const pad = 10;
    const third = !!(viewInfo && viewInfo.third);
    const pitchDeg = viewInfo ? (viewInfo.pitch || 0) * 180 / Math.PI : 0;

    /* 四角取景框 */
    ctx.strokeStyle = 'rgba(46, 230, 168, 0.55)';
    ctx.lineWidth = 1.4;
    const L = 14;
    [[pad, pad, 1, 1], [W - pad, pad, -1, 1], [pad, H - pad, 1, -1], [W - pad, H - pad, -1, -1]].forEach(function (c) {
      ctx.beginPath();
      ctx.moveTo(c[0] + L * c[2], c[1]);
      ctx.lineTo(c[0], c[1]);
      ctx.lineTo(c[0], c[1] + L * c[3]);
      ctx.stroke();
    });

    /* 中心准星 */
    ctx.strokeStyle = 'rgba(232, 238, 246, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(W / 2 - 8, H / 2); ctx.lineTo(W / 2 - 3, H / 2);
    ctx.moveTo(W / 2 + 3, H / 2); ctx.lineTo(W / 2 + 8, H / 2);
    ctx.moveTo(W / 2, H / 2 - 8); ctx.lineTo(W / 2, H / 2 - 3);
    ctx.moveTo(W / 2, H / 2 + 3); ctx.lineTo(W / 2, H / 2 + 8);
    ctx.stroke();

    /* 文字叠加 */
    ctx.font = '10px Consolas, monospace';
    ctx.textBaseline = 'top';
    ctx.textAlign = 'left';
    ctx.fillStyle = 'rgba(232, 238, 246, 0.78)';
    ctx.fillText('CAM-01  ' + (isImage ? 'RGB8' : 'SIM-RENDER') + '  ·  ' +
      (third ? 'THIRD' : 'FIRST'), pad + 6, pad + 6);

    ctx.textAlign = 'right';
    ctx.fillStyle = 'rgba(255, 95, 109, 0.95)';
    const blink = (performance.now() / 600 | 0) % 2 === 0;
    if (blink) {
      ctx.beginPath();
      ctx.arc(W - pad - 78, pad + 11, 3.4, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.fillStyle = 'rgba(232, 238, 246, 0.78)';
    ctx.fillText('REC', W - pad - 8, pad + 6);

    ctx.textAlign = 'left';
    ctx.textBaseline = 'bottom';
    ctx.fillStyle = 'rgba(160, 180, 200, 0.85)';
    ctx.fillText('x ' + r.x.toFixed(2) + '  y ' + r.y.toFixed(2) + '  yaw ' + (r.yaw * 180 / Math.PI).toFixed(0) + '°', pad + 6, H - pad - 4);
    ctx.textAlign = 'right';
    if (!third && !isImage) {
      ctx.fillStyle = 'rgba(232, 238, 246, 0.55)';
      ctx.fillText('空格 切视角 · W/S 调俯仰', W - pad - 8, H - pad - 20);
      ctx.fillStyle = 'rgba(160, 180, 200, 0.85)';
      ctx.fillText('pitch ' + pitchDeg.toFixed(0) + '°', W - pad - 8, H - pad - 4);
    } else {
      ctx.fillText('v ' + (r.v || 0).toFixed(2) + ' m/s', W - pad - 8, H - pad - 4);
    }
  }
};
