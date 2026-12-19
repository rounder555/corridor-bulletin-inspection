/* 2D 俯视地图：走廊、公告栏、障碍、行人、雷达点云、轨迹、识别标记 */
window.RenderMap = {
  /* 画布 ↔ 世界坐标映射（点图设点、绘制共用同一套比例） */
  geom: function (W, H) {
    'use strict';
    const D = window.WORLD.data;
    const padX = 46, padTop = 38, padBottom = 44;
    const sx = (W - padX * 2) / (D.xMax - D.xMin);
    const sy = Math.min(sx * 2.3, (H - padTop - padBottom) / (D.yMax - D.yMin));
    const spanY = (D.yMax - D.yMin) * sy;
    const top = padTop + ((H - padTop - padBottom) - spanY) / 2;
    return {
      sx: sx,
      sy: sy,
      X: function (x) { return padX + (x - D.xMin) * sx; },
      Y: function (y) { return top + (D.yMax - y) * sy; },
      toWorld: function (px, py) {
        return { x: D.xMin + (px - padX) / sx, y: D.yMax - (py - top) / sy };
      }
    };
  },

  draw: function (ctx, W, H, s) {
    'use strict';
    const D = window.WORLD.data;
    const cfg = window.APP_CONFIG;

    ctx.clearRect(0, 0, W, H);

    /* 背景网格 */
    ctx.save();
    ctx.strokeStyle = 'rgba(120, 160, 200, 0.055)';
    ctx.lineWidth = 1;
    for (let x = 0; x < W; x += 34) {
      ctx.beginPath(); ctx.moveTo(x + 0.5, 0); ctx.lineTo(x + 0.5, H); ctx.stroke();
    }
    for (let y = 0; y < H; y += 34) {
      ctx.beginPath(); ctx.moveTo(0, y + 0.5); ctx.lineTo(W, y + 0.5); ctx.stroke();
    }
    ctx.restore();

    /* 坐标映射：X 等比，Y 适度放大以便看清走廊宽度 */
    const G = window.RenderMap.geom(W, H);
    const sx = G.sx, sy = G.sy;
    const X = G.X;
    const Y = G.Y;

    /* 地面 */
    const fx0 = X(D.xMin), fx1 = X(D.xMax);
    const fy0 = Y(D.yMax), fy1 = Y(D.yMin);

    const g = ctx.createLinearGradient(0, fy0, 0, fy1);
    g.addColorStop(0, 'rgba(38, 55, 74, 0.55)');
    g.addColorStop(0.5, 'rgba(27, 41, 57, 0.62)');
    g.addColorStop(1, 'rgba(38, 55, 74, 0.55)');
    ctx.fillStyle = g;
    ctx.fillRect(fx0, fy0, fx1 - fx0, fy1 - fy0);

    /* 地面安全标线（虚线，两侧各一条） */
    ctx.save();
    ctx.setLineDash([10, 8]);
    ctx.strokeStyle = 'rgba(255, 182, 72, 0.42)';
    ctx.lineWidth = 1.6;
    [D.yMin + 0.25, D.yMax - 0.25].forEach(function (yy) {
      ctx.beginPath();
      ctx.moveTo(fx0, Y(yy));
      ctx.lineTo(fx1, Y(yy));
      ctx.stroke();
    });
    ctx.restore();

    /* 墙体 */
    ctx.strokeStyle = '#3a4f68';
    ctx.lineWidth = 5;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(fx0, fy0); ctx.lineTo(fx1, fy0);
    ctx.moveTo(fx0, fy1); ctx.lineTo(fx1, fy1);
    ctx.moveTo(fx0, fy0); ctx.lineTo(fx0, fy1);
    ctx.moveTo(fx1, fy0); ctx.lineTo(fx1, fy1);
    ctx.stroke();

    /* 窗户 */
    for (const wn of D.windows) {
      const wx = X(wn.x - wn.w / 2);
      const ww = wn.w * sx;
      const wy = wn.side > 0 ? fy0 - 3 : fy1 - 3;
      ctx.fillStyle = 'rgba(87, 201, 255, 0.55)';
      ctx.fillRect(wx, wy, ww, 6);
      ctx.strokeStyle = 'rgba(87, 201, 255, 0.9)';
      ctx.lineWidth = 1;
      ctx.strokeRect(wx, wy, ww, 6);
    }

    /* 指示标识 */
    for (const sg of D.signs) {
      const sxp = X(sg.x);
      const syp = sg.side > 0 ? fy0 - 11 : fy1 + 11;
      ctx.fillStyle = 'rgba(125, 142, 163, 0.85)';
      ctx.font = '9px "Microsoft YaHei", sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(sg.text, sxp, syp);
    }

    /* 公告栏 */
    for (const b of D.boards) {
      const bw = b.w * sx;
      const bx = X(b.x) - bw / 2;
      const th = 8;
      const by = b.side > 0 ? fy0 : fy1 - th;
      const done = s.results.some(function (r) { return r.id === b.id; });

      ctx.fillStyle = b.theme.accent;
      ctx.fillRect(bx, by, bw, th);

      if (done) {
        ctx.strokeStyle = 'rgba(46, 230, 168, 0.95)';
        ctx.lineWidth = 1.6;
        ctx.strokeRect(bx - 1, by - 1, bw + 2, th + 2);
      }

      ctx.fillStyle = 'rgba(8, 12, 18, 0.85)';
      ctx.font = '600 9px Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(b.label, bx + bw / 2, by + th / 2 + 0.5);

      /* 已识别钉子 */
      if (done) {
        const px = X(b.x);
        const py = b.side > 0 ? fy0 - 14 : fy1 + 14;
        ctx.beginPath();
        ctx.arc(px, py, 5, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(46, 230, 168, 0.16)';
        ctx.fill();
        ctx.strokeStyle = 'rgba(46, 230, 168, 0.9)';
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.fillStyle = '#2ee6a8';
        ctx.font = '700 8px Consolas, monospace';
        ctx.fillText('✓', px, py + 0.5);
        ctx.fillStyle = 'rgba(46, 230, 168, 0.85)';
        ctx.font = '9px "Microsoft YaHei", sans-serif';
        ctx.fillText(b.title, px, py + (b.side > 0 ? -11 : 12));
      }
    }

    /* 静态障碍 */
    for (const o of D.obstacles) {
      const ox = X(o.x), oy = Y(o.y);
      const rr = Math.max(4, o.r * sx);
      ctx.beginPath();
      ctx.arc(ox, oy, rr, 0, Math.PI * 2);
      ctx.fillStyle = o.type === 'pot' ? 'rgba(138, 90, 59, 0.75)'
        : (o.type === 'ball' ? 'rgba(230, 106, 18, 0.88)' : 'rgba(74, 90, 106, 0.85)');
      ctx.fill();
      ctx.strokeStyle = 'rgba(255, 182, 72, 0.55)';
      ctx.lineWidth = 1;
      ctx.stroke();
    }

    /* 雷达点云 */
    if (s.scan && s.scan.length) {
      ctx.save();
      for (const p of s.scan) {
        if (p.d >= 9.4) continue;
        const a = Math.max(0.12, 1 - p.d / 10) * 0.75;
        ctx.fillStyle = 'rgba(87, 201, 255, ' + a.toFixed(3) + ')';
        ctx.fillRect(X(p.x) - 1, Y(p.y) - 1, 2, 2);
      }
      ctx.restore();
    }

    /* 预设路线（仅本地模拟、且没有 Nav2 规划路径时显示） */
    if (!(s.plan && s.plan.length)) {
      ctx.save();
      ctx.setLineDash([5, 5]);
      ctx.strokeStyle = 'rgba(160, 190, 220, 0.22)';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      D.route.forEach(function (wp, i) {
        if (i === 0) ctx.moveTo(X(wp.x), Y(wp.y));
        else ctx.lineTo(X(wp.x), Y(wp.y));
      });
      ctx.stroke();
      ctx.restore();
    }

    /* Nav2 规划路径（实线，最短路径） */
    if (s.plan && s.plan.length > 1) {
      ctx.save();
      ctx.strokeStyle = 'rgba(120, 215, 255, 0.95)';
      ctx.lineWidth = 2.2;
      ctx.lineJoin = 'round';
      ctx.shadowColor = 'rgba(120, 215, 255, 0.5)';
      ctx.shadowBlur = 7;
      ctx.beginPath();
      ctx.moveTo(X(s.plan[0].x), Y(s.plan[0].y));
      for (let i = 1; i < s.plan.length; i++) ctx.lineTo(X(s.plan[i].x), Y(s.plan[i].y));
      ctx.stroke();
      ctx.restore();
    }

    /* 目标点队列（点图设点）：当前目标实心、排队目标空心 */
    if (s.goals && s.goals.length) {
      ctx.save();
      ctx.font = '700 9px Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      s.goals.forEach(function (g, i) {
        const gx = X(g.x), gy = Y(g.y);
        ctx.beginPath();
        ctx.arc(gx, gy, 7, 0, Math.PI * 2);
        if (i === 0) {
          ctx.fillStyle = 'rgba(255, 182, 72, 0.85)';
          ctx.fill();
        }
        ctx.strokeStyle = 'rgba(255, 182, 72, 0.95)';
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.fillStyle = i === 0 ? '#10161f' : 'rgba(255, 182, 72, 0.95)';
        ctx.fillText(String(i + 1), gx, gy + 0.5);
      });
      ctx.restore();
    }

    /* 已走轨迹 */
    if (s.path && s.path.length > 1) {
      ctx.save();
      ctx.strokeStyle = 'rgba(46, 230, 168, 0.92)';
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.shadowColor = 'rgba(46, 230, 168, 0.55)';
      ctx.shadowBlur = 8;
      ctx.beginPath();
      ctx.moveTo(X(s.path[0].x), Y(s.path[0].y));
      for (let i = 1; i < s.path.length; i++) ctx.lineTo(X(s.path[i].x), Y(s.path[i].y));
      ctx.stroke();
      ctx.restore();
    }

    /* 行人 */
    for (const p of s.peds || []) {
      const px = X(p.x), py = Y(p.y);
      ctx.beginPath();
      ctx.arc(px, py, 6, 0, Math.PI * 2);
      ctx.fillStyle = p.color || '#ff7a59';
      ctx.fill();
      ctx.strokeStyle = 'rgba(8, 12, 18, 0.9)';
      ctx.lineWidth = 1.4;
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(px, py, 10, 0, Math.PI * 2);
      ctx.strokeStyle = 'rgba(255, 122, 89, 0.28)';
      ctx.lineWidth = 1;
      ctx.stroke();
    }

    /* 相机视场（按屏幕角度绘制，避免非等比缩放把扇形拉歪） */
    const r = s.robot;
    const rpx = X(r.x), rpy = Y(r.y);
    const screenAng = Math.atan2(-Math.sin(r.yaw) * sy, Math.cos(r.yaw) * sx);
    const coneLen = 4.2 * sx;
    const half = 0.62;
    ctx.beginPath();
    ctx.moveTo(rpx, rpy);
    ctx.lineTo(rpx + Math.cos(screenAng - half) * coneLen, rpy + Math.sin(screenAng - half) * coneLen);
    ctx.lineTo(rpx + Math.cos(screenAng + half) * coneLen, rpy + Math.sin(screenAng + half) * coneLen);
    ctx.closePath();
    ctx.fillStyle = 'rgba(46, 230, 168, 0.07)';
    ctx.fill();

    /* 机器人 */
    ctx.save();
    ctx.translate(rpx, rpy);
    ctx.rotate(screenAng);
    ctx.beginPath();
    ctx.moveTo(11, 0);
    ctx.lineTo(-7, 7);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, -7);
    ctx.closePath();
    ctx.fillStyle = '#e8eef6';
    ctx.fill();
    ctx.strokeStyle = '#2ee6a8';
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.restore();

    /* 方位标注 */
    ctx.fillStyle = 'rgba(125, 142, 163, 0.7)';
    ctx.font = '10px "Microsoft YaHei", sans-serif';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText('◀ 西', 10, 8);
    ctx.textAlign = 'right';
    ctx.fillText('东 ▶', W - 10, 8);

    /* 比例尺 */
    const barLen = 2 * sx;
    const bx0 = fx0;
    const byy = fy1 + 26;
    ctx.strokeStyle = 'rgba(125, 142, 163, 0.7)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(bx0, byy); ctx.lineTo(bx0 + barLen, byy);
    ctx.moveTo(bx0, byy - 4); ctx.lineTo(bx0, byy + 4);
    ctx.moveTo(bx0 + barLen, byy - 4); ctx.lineTo(bx0 + barLen, byy + 4);
    ctx.stroke();
    ctx.fillStyle = 'rgba(125, 142, 163, 0.8)';
    ctx.font = '9.5px Consolas, monospace';
    ctx.textAlign = 'left';
    ctx.fillText('2 m', bx0 + barLen + 8, byy);

    /* 安全阈值提示 */
    if (s.minDist !== null && s.minDist < cfg.thresholds.minSafeDistance) {
      ctx.fillStyle = 'rgba(255, 95, 109, 0.95)';
      ctx.font = '600 11px "Microsoft YaHei", sans-serif';
      ctx.textAlign = 'right';
      ctx.fillText('间距告警 ' + s.minDist.toFixed(2) + ' m', fx1, byy);
    }
  }
};
