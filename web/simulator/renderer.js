(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory(require('./sim_engine.js'));
  } else {
    root.SimRenderer = factory(root.SimEngine);
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function (SimEngine) {
  'use strict';

  var STATE_COLORS = {
    idle: '#94a3b8',
    delivering: '#3b82f6',
    arrived: '#10b981',
    waiting_for_pickup: '#06b6d4',
    returning: '#8b5cf6',
    blocked: '#f59e0b',
    failsafe: '#ef4444'
  };

  function TrackRenderer(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
  }

  TrackRenderer.prototype.render = function (engine) {
    var canvas = this.canvas;
    var ctx = this.ctx;
    if (!ctx) return;

    var TRACK = SimEngine.TRACK;
    var rawDpr =
      typeof window !== 'undefined' &&
      Number.isFinite(window.devicePixelRatio) &&
      window.devicePixelRatio > 0
        ? window.devicePixelRatio
        : 1;
    var dpr = Math.min(2, rawDpr);
    var targetW = TRACK.WIDTH * dpr;
    var targetH = TRACK.HEIGHT * dpr;
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    ctx.save();
    ctx.scale(dpr, dpr);

    // Floor background
    ctx.fillStyle = '#0e1726';
    ctx.fillRect(0, 0, TRACK.WIDTH, TRACK.HEIGHT);

    // Subtle floor grid
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.08)';
    ctx.lineWidth = 1;
    for (var gx = 0; gx <= TRACK.WIDTH; gx += 30) {
      ctx.beginPath();
      ctx.moveTo(gx, 0);
      ctx.lineTo(gx, TRACK.HEIGHT);
      ctx.stroke();
    }
    for (var gy = 0; gy <= TRACK.HEIGHT; gy += 30) {
      ctx.beginPath();
      ctx.moveTo(0, gy);
      ctx.lineTo(TRACK.WIDTH, gy);
      ctx.stroke();
    }

    var status = engine.getStatus();

    // White reflective guide mat under tape
    ctx.fillStyle = '#d7e0ec';
    ctx.fillRect(
      TRACK.LINE_START_X - 20,
      TRACK.LINE_Y - 56,
      TRACK.LINE_END_X - TRACK.LINE_START_X + 40,
      112
    );

    // Main black tape line
    ctx.fillStyle = '#111827';
    ctx.fillRect(
      TRACK.LINE_START_X,
      TRACK.LINE_Y - TRACK.TAPE_HALF_WIDTH,
      TRACK.LINE_END_X - TRACK.LINE_START_X,
      TRACK.TAPE_HALF_WIDTH * 2
    );

    // Markers & Table Pads
    for (var i = 0; i < TRACK.MARKERS.length; i++) {
      var m = TRACK.MARKERS[i];
      var isTarget = status.targets.indexOf(m.id) !== -1;
      var isCurrent = status.currentTarget === m.id || (m.id === 0 && status.state === 'returning');

      // Black perpendicular marker bar
      ctx.fillStyle = '#0b0f17';
      ctx.fillRect(
        m.x - TRACK.MARKER_HALF_WIDTH,
        TRACK.LINE_Y - TRACK.MARKER_HALF_HEIGHT,
        TRACK.MARKER_HALF_WIDTH * 2,
        TRACK.MARKER_HALF_HEIGHT * 2
      );

      // Station box above track
      var padY = 44;
      ctx.fillStyle = isCurrent ? 'rgba(59, 130, 246, 0.25)' : 'rgba(30, 41, 59, 0.9)';
      ctx.strokeStyle = isCurrent ? '#60a5fa' : isTarget ? '#10b981' : '#334155';
      ctx.lineWidth = isCurrent ? 2.5 : 1.5;
      ctx.beginPath();
      ctx.roundRect(m.x - 42, padY, 84, 52, 8);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#f8fafc';
      ctx.font = 'bold 14px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(m.key, m.x, padY + 22);

      ctx.fillStyle = '#94a3b8';
      ctx.font = '12px system-ui, sans-serif';
      ctx.fillText(m.label, m.x, padY + 40);

      // Bottom marker index label
      ctx.fillStyle = '#94a3b8';
      ctx.font = '11px ui-monospace, monospace';
      ctx.fillText('M' + m.id, m.x, TRACK.LINE_Y + 78);
    }

    // Ultrasonic cone & obstacle
    var r = engine.robot;
    var rawDist = Number(engine.manualInputs.distanceCm);
    var dist = Number.isFinite(rawDist) ? rawDist : 400;
    var isBlockedDist = dist > 0 && dist < 20;
    var beamLen = Math.min(180, Math.max(24, dist * 1.4));

    ctx.save();
    ctx.translate(r.x, r.y);
    ctx.rotate(r.theta);

    // HC-SR04 detection cone
    ctx.fillStyle = isBlockedDist ? 'rgba(239, 68, 68, 0.24)' : 'rgba(6, 182, 212, 0.14)';
    ctx.strokeStyle = isBlockedDist ? 'rgba(239, 68, 68, 0.75)' : 'rgba(6, 182, 212, 0.45)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(24, 0);
    ctx.arc(24, 0, beamLen, -0.26, 0.26);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Draw obstacle box when < 120 cm
    if (dist > 0 && dist < 120) {
      var obsX = 24 + dist * 1.35;
      ctx.fillStyle = isBlockedDist ? '#ef4444' : '#f59e0b';
      ctx.strokeStyle = '#fef3c7';
      ctx.lineWidth = 1.5;
      ctx.fillRect(obsX, -18, 18, 36);
      ctx.strokeRect(obsX, -18, 18, 36);
    }

    // Robot Wheels
    ctx.fillStyle = '#1f2937';
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 1.2;
    ctx.fillRect(-16, -27, 26, 7);
    ctx.strokeRect(-16, -27, 26, 7);
    ctx.fillRect(-16, 20, 26, 7);
    ctx.strokeRect(-16, 20, 26, 7);

    // Robot 2WD Chassis
    var stateColor = STATE_COLORS[status.state] || '#94a3b8';
    ctx.fillStyle = '#1e293b';
    ctx.strokeStyle = stateColor;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.roundRect(-24, -20, 48, 40, 8);
    ctx.fill();
    ctx.stroke();

    // Cardboard Tray
    if (!engine.manualInputs.trayReleased) {
      ctx.fillStyle = '#d97706';
      ctx.strokeStyle = '#fde68a';
      ctx.lineWidth = 1.5;
      ctx.fillRect(-16, -12, 24, 24);
      ctx.strokeRect(-16, -12, 24, 24);
    } else {
      ctx.strokeStyle = '#6ee7b7';
      ctx.setLineDash([3, 3]);
      ctx.strokeRect(-16, -12, 24, 24);
      ctx.setLineDash([]);
    }

    // Status LED on rear chassis
    ctx.fillStyle = stateColor;
    ctx.beginPath();
    ctx.arc(-18, 0, 4, 0, Math.PI * 2);
    ctx.fill();

    // HC-SR04 module at nose
    ctx.fillStyle = '#38bdf8';
    ctx.fillRect(20, -9, 5, 18);

    ctx.restore();

    // IR Sensor Spots (world coordinates)
    drawSensorSpot(ctx, r.irLeftPos.x, r.irLeftPos.y, status.sensors.irLeftBlack, 'L');
    drawSensorSpot(ctx, r.irRightPos.x, r.irRightPos.y, status.sensors.irRightBlack, 'R');

    // Line-loss warning badge on canvas
    if (engine.manualInputs.forceLineLoss) {
      ctx.fillStyle = 'rgba(239, 68, 68, 0.9)';
      ctx.fillRect(TRACK.WIDTH - 220, 14, 204, 28);
      ctx.fillStyle = '#fff';
      ctx.font = 'bold 12px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('LINE LOSS FAULT ACTIVE', TRACK.WIDTH - 118, 32);
    }

    // Canvas HUD footer
    ctx.fillStyle = '#94a3b8';
    ctx.font = '12px ui-monospace, monospace';
    ctx.textAlign = 'left';
    ctx.fillText(
      'Pose: x=' + r.x.toFixed(0) + ' y=' + r.y.toFixed(0) + ' th=' + ((r.theta * 180) / Math.PI).toFixed(0) + ' deg | Sim t=' + (engine.simTimeMs / 1000).toFixed(1) + 's',
      16,
      TRACK.HEIGHT - 14
    );

    ctx.restore();
  };

  function drawSensorSpot(ctx, sx, sy, isBlack, label) {
    ctx.beginPath();
    ctx.arc(sx, sy, 5, 0, Math.PI * 2);
    ctx.fillStyle = isBlack ? '#f59e0b' : '#f8fafc';
    ctx.fill();
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = isBlack ? '#fef3c7' : '#334155';
    ctx.stroke();

    ctx.fillStyle = '#cbd5e1';
    ctx.font = '9px ui-monospace, monospace';
    ctx.textAlign = 'center';
    ctx.fillText(label, sx, sy - 7);
  }

  return {
    TrackRenderer: TrackRenderer
  };
});
