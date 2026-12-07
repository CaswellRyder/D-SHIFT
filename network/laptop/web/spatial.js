// Pure 3D spatial target mapper + mission timeline for the DTR laptop console.
// Zero external dependencies; renders a HiDPI perspective 3D grid on Canvas 2D.

const DEG2RAD = Math.PI / 180;
const TRAIL_MAX = 48;
const LOG_MAX = 60;
const CAM_W = 320;
const CAM_H = 240;

const TARGET_STYLE = {
  green_balloon: {color: '#16a34a', glow: 'rgba(22,163,74,0.32)', name: 'Green balloon', shape: 'sphere'},
  purple_balloon: {color: '#9333ea', glow: 'rgba(147,51,234,0.32)', name: 'Purple balloon', shape: 'sphere'},
  yellow_circle: {color: '#eab308', glow: 'rgba(234,179,8,0.34)', name: 'Yellow circle goal', shape: 'hoop'},
  yellow_square: {color: '#eab308', glow: 'rgba(234,179,8,0.34)', name: 'Yellow square goal', shape: 'square'},
  yellow_goal: {color: '#eab308', glow: 'rgba(234,179,8,0.34)', name: 'Yellow goal', shape: 'square'},
  orange_circle: {color: '#ea580c', glow: 'rgba(234,88,12,0.34)', name: 'Orange circle goal', shape: 'hoop'},
  orange_square: {color: '#ea580c', glow: 'rgba(234,88,12,0.34)', name: 'Orange square goal', shape: 'square'},
  orange_goal: {color: '#ea580c', glow: 'rgba(234,88,12,0.34)', name: 'Orange goal', shape: 'square'},
};

export function targetStyle(label) {
  return TARGET_STYLE[label] || {color: '#2563eb', glow: 'rgba(37,99,235,0.28)', name: label || 'Target', shape: 'sphere'};
}

// Convert a Target payload into body-frame 3D meters {fwd, right, up, estimated, rayOnly}.
// Body convention matches src/dtr/flight_telemetry.py: [forward_m, right_m, up_m].
export function targetPosition3D(t) {
  if (!t || typeof t !== 'object') return null;
  if (Array.isArray(t.body_m) && t.body_m.length === 3 && t.body_m.every(n => typeof n === 'number' && Number.isFinite(n))) {
    return {fwd: t.body_m[0], right: t.body_m[1], up: t.body_m[2], estimated: false, rayOnly: false};
  }
  const hasYaw = typeof t.yaw_deg === 'number' && Number.isFinite(t.yaw_deg);
  const hasTravel = typeof t.travel_m === 'number' && Number.isFinite(t.travel_m) && t.travel_m > 0;
  const hasElev = typeof t.elev_m === 'number' && Number.isFinite(t.elev_m);
  if (hasYaw && hasTravel) {
    const yawRad = t.yaw_deg * DEG2RAD;
    const up = hasElev ? t.elev_m : 0;
    const horiz = Math.sqrt(Math.max(0.04, t.travel_m * t.travel_m - up * up));
    return {fwd: horiz * Math.cos(yawRad), right: horiz * Math.sin(yawRad), up, estimated: true, rayOnly: false};
  }
  if (hasYaw) {
    const yawRad = t.yaw_deg * DEG2RAD;
    const r = 2.5;
    return {fwd: r * Math.cos(yawRad), right: r * Math.sin(yawRad), up: hasElev ? t.elev_m : 0, estimated: true, rayOnly: true};
  }
  if (Array.isArray(t.box) && t.box.length === 4 && t.box.every(n => typeof n === 'number' && Number.isFinite(n))) {
    const cx = (t.box[0] + t.box[2]) * 0.5;
    const cy = (t.box[1] + t.box[3]) * 0.5;
    const yawRad = ((cx / CAM_W) - 0.5) * 62 * DEG2RAD;
    const pitchRad = (0.5 - (cy / CAM_H)) * 49 * DEG2RAD;
    const r = 2.5;
    return {fwd: r * Math.cos(yawRad), right: r * Math.sin(yawRad), up: r * Math.sin(pitchRad), estimated: true, rayOnly: true};
  }
  return null;
}

export function deriveMissionStage(state, fresh) {
  const t = fresh ? state?.telemetry : null;
  const vis = t?.vision;
  const esp = fresh ? (state?.esp_status ?? t?.esp_status ?? null) : null;
  const visionFresh = vis?.ready === true && vis?.age_ms != null && vis.age_ms <= 2000;
  const phase = vis?.phase || null;
  const goal = vis?.goal || null;
  const intent = visionFresh && vis?.intent ? String(vis.intent).toUpperCase() : null;
  const fanRequested = visionFresh && vis?.fan === true;
  const fanActive = esp?.connected === true && esp?.fan_active === true;

  if (!fresh) {
    return {stage: 'offline', label: 'Pi link offline', detail: 'Join DTR-Drone-Bench Wi-Fi to view live 3D map and mission state.', caught: false, phase, goal, intent, fanRequested, fanActive};
  }
  if (!visionFresh) {
    return {stage: 'waiting', label: 'Waiting for vision', detail: vis?.error ? `Camera status: ${vis.error}` : 'Waiting for fresh camera detections…', caught: phase === 'goal', phase, goal, intent, fanRequested, fanActive};
  }
  if (phase === 'goal') {
    if (intent === 'ENTER') {
      return {stage: 'enter', label: `SCORING IN ${(goal || 'GOAL').toUpperCase()}`, detail: 'Balloon caught. Entering the goal and releasing the balloon.', caught: true, phase, goal, intent, fanRequested, fanActive};
    }
    if (intent === 'TRACK' || intent === 'AVOID') {
      return {stage: 'goal_track', label: `BALLOON CAUGHT · Tracking ${goal || ''} goal`.replace(/\s+/g, ' '), detail: 'Carrying balloon with suction ON toward scoring goal.', caught: true, phase, goal, intent, fanRequested, fanActive};
    }
    return {stage: 'caught', label: `BALLOON CAUGHT · Seeking ${goal || ''} goal`.replace(/\s+/g, ' '), detail: 'Goal phase started. Searching for the scoring hoop.', caught: true, phase, goal, intent, fanRequested, fanActive};
  }
  if (intent === 'FAN_ON' || fanRequested) {
    return {stage: 'capture', label: 'CAPTURING BALLOON (Suction ON)', detail: 'Suction engaged near the balloon. Checking for capture.', caught: false, phase, goal, intent, fanRequested, fanActive};
  }
  if (intent === 'TRACK') {
    return {stage: 'track', label: 'Tracking balloon', detail: 'Locked on the balloon. Adjusting yaw, altitude and range.', caught: false, phase, goal, intent, fanRequested, fanActive};
  }
  if (intent === 'LOST') {
    return {stage: 'search', label: 'Target briefly lost (holding)', detail: 'Waiting for re-acquisition before resuming 360° sweep.', caught: false, phase, goal, intent, fanRequested, fanActive};
  }
  return {stage: 'search', label: 'Searching for balloon', detail: 'Scanning 360° (right blade) + vertical altitude sweep.', caught: false, phase, goal, intent, fanRequested, fanActive};
}

function fmtTime(ms) {
  const d = new Date(ms);
  const pad = (n, w = 2) => String(n).padStart(w, '0');
  return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}.${Math.floor(d.getMilliseconds() / 100)}`;
}

function fmtPos(p) {
  if (!p) return '';
  const s = v => `${v >= 0 ? '+' : ''}${v.toFixed(2)}`;
  return `fwd ${p.fwd.toFixed(2)}m, right ${s(p.right)}m, up ${s(p.up)}m`;
}

export class MissionTracker {
  constructor() {
    this.events = [];
    this.trail = [];
    this.capturedCount = 0;
    this.scoredCount = 0;
    this.lastCapturedAt = null;
    this.lastScoredAt = null;
    this.prev = {
      fresh: null,
      phase: null,
      goal: null,
      intent: null,
      fanReq: null,
      fanEsp: null,
      targetLabel: null,
      avoidLabel: null,
      mode: null,
      armed: null,
      estop: null,
    };
  }

  clearEvents() {
    this.events = [];
  }

  clearTrail() {
    this.trail = [];
  }

  push(kind, title, detail, now) {
    this.events.unshift({time: fmtTime(now), kind, title, detail});
    if (this.events.length > LOG_MAX) this.events.length = LOG_MAX;
  }

  update(state, view, fresh, now = Date.now()) {
    const t = fresh ? state?.telemetry : null;
    const vis = t?.vision;
    const esp = fresh ? (state?.esp_status ?? t?.esp_status ?? null) : null;
    const visionFresh = vis?.ready === true && vis?.age_ms != null && vis.age_ms <= 2000;
    const phase = visionFresh ? (vis?.phase || null) : null;
    const goal = visionFresh ? (vis?.goal || null) : null;
    const intent = visionFresh && vis?.intent ? String(vis.intent).toUpperCase() : null;
    const fanReq = visionFresh ? vis?.fan === true : null;
    const fanEsp = esp?.connected === true ? esp.fan_active === true : null;
    const target = visionFresh ? (vis?.target || null) : null;
    const avoid = visionFresh ? (vis?.avoid || null) : null;
    const targetLabel = target?.label || null;
    const avoidLabel = avoid?.label || null;
    const pos = targetPosition3D(target);
    const avoidPos = targetPosition3D(avoid);
    const mode = view?.mode || null;
    const armed = view?.armed === true;
    const estop = view?.anyEstop === true;

    if (this.prev.fresh !== null && this.prev.fresh !== fresh) {
      this.push(fresh ? 'ok' : 'warn', fresh ? 'Pi link connected' : 'Pi link disconnected', fresh ? 'Receiving live telemetry' : 'Link stale or offline', now);
    }

    if (fresh) {
      if (this.prev.mode !== null && this.prev.mode !== mode) {
        this.push(mode === 'auto' ? 'auto' : mode === 'estop' ? 'danger' : 'info', `Mode → ${String(mode).toUpperCase()}`, view?.espConnected ? `ESP32 ${armed ? 'armed' : 'disarmed'}` : 'Bench mode', now);
      }
      if (this.prev.armed !== null && this.prev.armed !== armed) {
        this.push(armed ? 'warn' : 'info', armed ? 'ESP32 ARMED' : 'ESP32 disarmed', armed ? 'Motors live' : 'Motors safe', now);
      }
      if (this.prev.estop !== null && estop && !this.prev.estop) {
        this.push('danger', 'E-STOP LATCHED', 'All motors cut', now);
      }
    }

    if (visionFresh) {
      if (this.prev.phase === 'balloon' && phase === 'goal') {
        this.capturedCount += 1;
        this.lastCapturedAt = now;
        this.trail = [];
        this.push('caught', 'BALLOON CAUGHT!', `Switched to goal phase. Seeking the ${goal || 'selected'} goal (capture #${this.capturedCount}).`, now);
      } else if (this.prev.phase === 'goal' && phase === 'balloon') {
        this.scoredCount += 1;
        this.lastScoredAt = now;
        this.trail = [];
        this.push('scored', 'GOAL SCORED! Reset → Balloon', `Score #${this.scoredCount}. Searching for the next balloon.`, now);
      }

      if (this.prev.goal !== null && goal !== null && this.prev.goal !== goal) {
        this.push('info', `Scoring goal → ${goal.toUpperCase()}`, 'Updated target hoop color', now);
      }

      if (intent && intent !== this.prev.intent) {
        if (intent === 'FAN_ON') {
          this.push('capture', 'CAPTURE ENGAGED (FAN ON)', pos ? fmtPos(pos) : 'Suction fan active', now);
        } else if (intent === 'ENTER') {
          this.push('scored', 'GOAL ENTRY COMMITTED (ENTER)', pos ? fmtPos(pos) : 'Driving into goal + blow', now);
        } else if (intent === 'TRACK') {
          this.push('track', `Tracking ${targetStyle(targetLabel).name}`, pos ? fmtPos(pos) : 'Visual lock', now);
        } else if (intent === 'LOST') {
          this.push('warn', 'Target briefly lost', 'Holding before search sweep', now);
        } else if (intent === 'SEARCH' && this.prev.intent !== null) {
          this.push('info', 'Searching (360° + altitude sweep)', phase === 'goal' ? `Looking for ${goal || ''} goal` : 'Looking for balloons', now);
        }
      }

      if (this.prev.fanReq !== null && fanReq !== this.prev.fanReq) {
        this.push(fanReq ? 'capture' : 'info', fanReq ? 'Capture fan requested ON' : 'Capture fan requested OFF', '', now);
      }
      if (this.prev.fanEsp !== null && fanEsp !== null && fanEsp !== this.prev.fanEsp) {
        this.push(fanEsp ? 'capture' : 'info', fanEsp ? 'ESP32 suction fan ACTIVE' : 'ESP32 suction fan OFF', '', now);
      }

      if (targetLabel !== this.prev.targetLabel) {
        if (targetLabel) {
          this.push('track', `Target acquired: ${targetStyle(targetLabel).name}`, pos ? fmtPos(pos) : '', now);
        } else if (this.prev.targetLabel) {
          this.push('warn', `Target lost: ${targetStyle(this.prev.targetLabel).name}`, '', now);
        }
      }

      if (avoidLabel && avoidLabel !== this.prev.avoidLabel) {
        this.push('warn', `Avoid detected: ${targetStyle(avoidLabel).name}`, avoidPos ? fmtPos(avoidPos) : '', now);
      }

      if (pos) {
        const last = this.trail[this.trail.length - 1];
        if (!last || now - last.t >= 120 || Math.hypot(pos.fwd - last.fwd, pos.right - last.right, pos.up - last.up) > 0.05) {
          this.trail.push({...pos, label: targetLabel, t: now});
          if (this.trail.length > TRAIL_MAX) this.trail.shift();
        }
      }
    }

    this.prev = {
      fresh,
      phase: phase ?? this.prev.phase,
      goal: goal ?? this.prev.goal,
      intent: visionFresh ? intent : this.prev.intent,
      fanReq: visionFresh ? fanReq : this.prev.fanReq,
      fanEsp: fanEsp ?? this.prev.fanEsp,
      targetLabel: visionFresh ? targetLabel : null,
      avoidLabel: visionFresh ? avoidLabel : null,
      mode: fresh ? mode : this.prev.mode,
      armed: fresh ? armed : this.prev.armed,
      estop: fresh ? estop : this.prev.estop,
    };

    const stage = deriveMissionStage(state, fresh);
    return {
      stage,
      target,
      avoid,
      pos,
      avoidPos,
      visionFresh,
      trail: this.trail,
      events: this.events,
      capturedCount: this.capturedCount,
      scoredCount: this.scoredCount,
      recentlyScored: this.lastScoredAt !== null && now - this.lastScoredAt < 6000,
    };
  }
}

export class SpatialGridView {
  constructor(canvas) {
    this.canvas = canvas;
    this.yaw = -0.58;   // camera orbit azimuth (radians)
    this.pitch = 0.52;  // camera orbit elevation (radians)
    this.preset = 'iso';
    this.dragging = false;
    this.lastX = 0;
    this.lastY = 0;
    this.lastSnap = null;
    if (canvas && typeof canvas.addEventListener === 'function') {
      canvas.addEventListener('pointerdown', e => {
        this.dragging = true;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
        this.preset = 'custom';
        if (typeof canvas.setPointerCapture === 'function') canvas.setPointerCapture(e.pointerId);
      });
      canvas.addEventListener('pointermove', e => {
        if (!this.dragging) return;
        const dx = e.clientX - this.lastX;
        const dy = e.clientY - this.lastY;
        this.lastX = e.clientX;
        this.lastY = e.clientY;
        this.yaw -= dx * 0.008;
        this.pitch = Math.max(0.05, Math.min(1.48, this.pitch + dy * 0.008));
        if (this.lastSnap) this.render(this.lastSnap);
      });
      const stop = () => { this.dragging = false; };
      canvas.addEventListener('pointerup', stop);
      canvas.addEventListener('pointercancel', stop);
    }
  }

  setPreset(name) {
    this.preset = name;
    if (name === 'top') { this.yaw = 0; this.pitch = 1.48; }
    else if (name === 'side') { this.yaw = -Math.PI / 2; this.pitch = 0.06; }
    else { this.yaw = -0.58; this.pitch = 0.52; }
    if (this.lastSnap) this.render(this.lastSnap);
  }

  render(snap) {
    this.lastSnap = snap;
    const canvas = this.canvas;
    if (!canvas || typeof canvas.getContext !== 'function') return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const dpr = (typeof window !== 'undefined' && window.devicePixelRatio) || 1;
    const rect = typeof canvas.getBoundingClientRect === 'function' ? canvas.getBoundingClientRect() : {width: 560, height: 340};
    const w = Math.max(320, Math.round(rect.width || 560));
    const h = Math.max(240, Math.round(rect.height || 340));
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Dark instrument-grade spatial grid backdrop
    const bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, '#0b1526');
    bg.addColorStop(1, '#102038');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    // Dynamic range: default 5 m forward, auto-expands up to 9 m if target is further
    const maxTargetFwd = Math.max(snap?.pos?.fwd || 0, snap?.avoidPos?.fwd || 0, 4.5);
    const maxRange = Math.min(9, Math.max(5, Math.ceil(maxTargetFwd + 1)));
    const centerFwd = maxRange * 0.45;
    const camDist = maxRange * 1.55;
    const focal = Math.min(w, h) * 1.15;
    const cx = w * 0.48;
    const cy = h * 0.58;

    const cosY = Math.cos(this.yaw), sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch), sinP = Math.sin(this.pitch);

    // Project body-frame (fwd, right, up) into 2D screen coords
    const proj = (fwd, right, up) => {
      const x0 = right;
      const y0 = fwd - centerFwd;
      const z0 = up;
      // Rotate around vertical Z by yaw
      const rx = x0 * cosY - y0 * sinY;
      const ry = x0 * sinY + y0 * cosY;
      // Tilt around X by pitch
      const camY = ry * cosP - z0 * sinP;
      const camZ = ry * sinP + z0 * cosP;
      const depth = camDist - camY;
      if (depth < 0.25) return null;
      const scale = focal / depth;
      return {x: cx + rx * scale, y: cy - camZ * scale, scale, depth};
    };

    const drawLine3D = (a, b, color, width = 1, dash = null) => {
      const pa = proj(a[0], a[1], a[2]);
      const pb = proj(b[0], b[1], b[2]);
      if (!pa || !pb) return;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      if (dash) ctx.setLineDash(dash);
      ctx.beginPath();
      ctx.moveTo(pa.x, pa.y);
      ctx.lineTo(pb.x, pb.y);
      ctx.stroke();
      ctx.restore();
    };

    // 1. Floor grid at z = 0 (blimp altitude plane): fwd 0..maxRange, right -3..+3 m
    const halfW = 3;
    for (let x = -halfW; x <= halfW; x += 1) {
      drawLine3D([0, x, 0], [maxRange, x, 0], x === 0 ? 'rgba(96,165,250,0.42)' : 'rgba(148,163,184,0.18)', x === 0 ? 1.5 : 1);
    }
    for (let f = 0; f <= maxRange; f += 1) {
      drawLine3D([f, -halfW, 0], [f, halfW, 0], f === 0 ? 'rgba(96,165,250,0.42)' : 'rgba(148,163,184,0.18)', f === 0 ? 1.5 : 1);
      const lbl = proj(f, -halfW - 0.15, 0);
      if (lbl && f > 0) {
        ctx.fillStyle = 'rgba(148,163,184,0.72)';
        ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.fillText(`${f}m`, lbl.x - 18, lbl.y + 4);
      }
    }

    // 2. Vertical altitude reference posts at far corners (-1 m .. +2 m)
    for (const side of [-halfW, halfW]) {
      drawLine3D([maxRange, side, -1], [maxRange, side, 2], 'rgba(148,163,184,0.15)', 1, [3, 4]);
    }
    drawLine3D([maxRange, -halfW, 1], [maxRange, halfW, 1], 'rgba(148,163,184,0.12)', 1, [3, 4]);
    drawLine3D([maxRange, -halfW, 2], [maxRange, halfW, 2], 'rgba(148,163,184,0.10)', 1, [3, 4]);
    const z1 = proj(maxRange, halfW + 0.12, 1);
    if (z1) {
      ctx.fillStyle = 'rgba(148,163,184,0.65)';
      ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillText('+1m up', z1.x + 2, z1.y + 3);
    }
    const z2 = proj(maxRange, halfW + 0.12, 2);
    if (z2) {
      ctx.fillStyle = 'rgba(148,163,184,0.55)';
      ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillText('+2m up', z2.x + 2, z2.y + 3);
    }

    // 3. Camera 3D FOV frustum cone (~62 deg H x 49 deg V) out to 4 m
    const fovDist = Math.min(4.2, maxRange);
    const fovR = fovDist * Math.tan(31 * DEG2RAD);
    const fovU = fovDist * Math.tan(24.5 * DEG2RAD);
    const corners = [
      [fovDist, -fovR, fovU],
      [fovDist, fovR, fovU],
      [fovDist, fovR, -fovU],
      [fovDist, -fovR, -fovU],
    ];
    for (const c of corners) {
      drawLine3D([0, 0, 0], c, 'rgba(56,189,248,0.22)', 1, [4, 4]);
    }
    for (let i = 0; i < 4; i++) {
      drawLine3D(corners[i], corners[(i + 1) % 4], 'rgba(56,189,248,0.18)', 1);
    }
    // Floor projection of camera FOV edges
    drawLine3D([0, 0, 0], [fovDist, -fovR, 0], 'rgba(56,189,248,0.28)', 1);
    drawLine3D([0, 0, 0], [fovDist, fovR, 0], 'rgba(56,189,248,0.28)', 1);

    // 4. Axis labels
    const fwdLbl = proj(maxRange + 0.35, 0, 0);
    if (fwdLbl) {
      ctx.fillStyle = '#93c5fd';
      ctx.font = '600 11px -apple-system, BlinkMacSystemFont, sans-serif';
      ctx.fillText('FORWARD', fwdLbl.x - 28, fwdLbl.y + 4);
    }
    const rLbl = proj(0, halfW + 0.25, 0);
    if (rLbl) {
      ctx.fillStyle = '#94a3b8';
      ctx.font = '600 10px -apple-system, BlinkMacSystemFont, sans-serif';
      ctx.fillText('RIGHT', rLbl.x - 10, rLbl.y + 4);
    }
    const lLbl = proj(0, -halfW - 0.25, 0);
    if (lLbl) {
      ctx.fillStyle = '#94a3b8';
      ctx.font = '600 10px -apple-system, BlinkMacSystemFont, sans-serif';
      ctx.fillText('LEFT', lLbl.x - 22, lLbl.y + 4);
    }

    // 5. Blimp marker at origin (0, 0, 0)
    const origin = proj(0, 0, 0);
    const nose = proj(0.55, 0, 0);
    const wingL = proj(-0.18, -0.24, 0);
    const wingR = proj(-0.18, 0.24, 0);
    if (origin && nose && wingL && wingR) {
      ctx.save();
      ctx.fillStyle = '#38bdf8';
      ctx.strokeStyle = '#e0f2fe';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(nose.x, nose.y);
      ctx.lineTo(wingR.x, wingR.y);
      ctx.lineTo(origin.x, origin.y);
      ctx.lineTo(wingL.x, wingL.y);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#e0f2fe';
      ctx.font = '700 11px -apple-system, BlinkMacSystemFont, sans-serif';
      ctx.fillText('BLIMP', origin.x - 18, origin.y + 18);
      ctx.restore();
    }

    // 6. Recent 3D tracking trail
    const trail = snap?.trail || [];
    if (trail.length > 1) {
      for (let i = 1; i < trail.length; i++) {
        const a = trail[i - 1], b = trail[i];
        const alpha = 0.12 + 0.65 * (i / trail.length);
        const st = targetStyle(b.label);
        drawLine3D([a.fwd, a.right, a.up], [b.fwd, b.right, b.up], st.color, 2);
        const pb = proj(b.fwd, b.right, b.up);
        if (pb) {
          ctx.fillStyle = st.color;
          ctx.globalAlpha = alpha * 0.65;
          ctx.beginPath();
          ctx.arc(pb.x, pb.y, 2.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.globalAlpha = 1;
        }
      }
    }

    // Helper to draw a 3D target (marker + vertical stem + floor shadow + label)
    const drawTarget3D = (pos, meta, isAvoid) => {
      if (!pos) return;
      const st = targetStyle(meta?.label);
      const color = isAvoid ? '#ef4444' : st.color;
      // Floor projection shadow + vertical height stem
      drawLine3D([pos.fwd, pos.right, 0], [pos.fwd, pos.right, pos.up], color, isAvoid ? 1.5 : 2, [4, 3]);
      // Bearing line along floor from blimp
      drawLine3D([0, 0, 0], [pos.fwd, pos.right, 0], isAvoid ? 'rgba(239,68,68,0.35)' : 'rgba(255,255,255,0.22)', 1, [3, 3]);
      // Direct 3D sightline ray from blimp to target
      drawLine3D([0, 0, 0], [pos.fwd, pos.right, pos.up], isAvoid ? 'rgba(239,68,68,0.45)' : 'rgba(255,255,255,0.45)', 1.2, pos.rayOnly ? [6, 4] : null);

      const floorP = proj(pos.fwd, pos.right, 0);
      if (floorP) {
        ctx.save();
        ctx.strokeStyle = color;
        ctx.fillStyle = color;
        ctx.globalAlpha = 0.35;
        ctx.beginPath();
        ctx.ellipse(floorP.x, floorP.y, 8, 4, 0, 0, Math.PI * 2);
        ctx.fill();
        ctx.globalAlpha = 0.85;
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.restore();
      }

      const pt = proj(pos.fwd, pos.right, pos.up);
      if (!pt) return;
      const radius = Math.max(8, Math.min(20, 0.24 * pt.scale));
      ctx.save();
      ctx.fillStyle = isAvoid ? 'rgba(239,68,68,0.28)' : st.glow;
      ctx.beginPath();
      ctx.arc(pt.x, pt.y, radius * 1.75, 0, Math.PI * 2);
      ctx.fill();

      ctx.strokeStyle = '#ffffff';
      ctx.fillStyle = color;
      ctx.lineWidth = 2;
      if (isAvoid) {
        ctx.beginPath();
        ctx.moveTo(pt.x, pt.y - radius);
        ctx.lineTo(pt.x + radius, pt.y);
        ctx.lineTo(pt.x, pt.y + radius);
        ctx.lineTo(pt.x - radius, pt.y);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      } else if (st.shape === 'hoop') {
        ctx.lineWidth = 4;
        ctx.strokeStyle = color;
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, radius, 0, Math.PI * 2);
        ctx.stroke();
        ctx.lineWidth = 1.5;
        ctx.strokeStyle = '#fff';
        ctx.stroke();
      } else if (st.shape === 'square') {
        ctx.lineWidth = 4;
        ctx.strokeStyle = color;
        ctx.strokeRect(pt.x - radius, pt.y - radius, radius * 2, radius * 2);
        ctx.lineWidth = 1.5;
        ctx.strokeStyle = '#fff';
        ctx.strokeRect(pt.x - radius, pt.y - radius, radius * 2, radius * 2);
      } else {
        ctx.beginPath();
        ctx.arc(pt.x, pt.y, radius, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }

      // Floating callout chip
      const upStr = `${pos.up >= 0 ? '+' : ''}${pos.up.toFixed(2)}m`;
      const tag = `${isAvoid ? 'AVOID ' : ''}${st.name} · ${pos.fwd.toFixed(2)}m${pos.rayOnly ? ' (bearing)' : ''} · z ${upStr}`;
      ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
      const tw = ctx.measureText(tag).width + 12;
      const lx = Math.max(8, Math.min(w - tw - 8, pt.x - tw / 2));
      const ly = Math.max(26, pt.y - radius - 26);
      ctx.fillStyle = 'rgba(11,21,38,0.88)';
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.roundRect(lx, ly, tw, 20, 5);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#f8fafc';
      ctx.fillText(tag, lx + 6, ly + 14);
      ctx.restore();
    };

    if (snap?.avoidPos) drawTarget3D(snap.avoidPos, snap.avoid, true);
    if (snap?.pos) drawTarget3D(snap.pos, snap.target, false);

    // 7. Mini 2D Camera Frame Box Inset (top-right corner: 120x90 px representing 320x240)
    const iw = 120, ih = 90, ix = w - iw - 12, iy = 12;
    ctx.save();
    ctx.fillStyle = 'rgba(11,21,38,0.82)';
    ctx.strokeStyle = 'rgba(148,163,184,0.4)';
    ctx.lineWidth = 1;
    ctx.fillRect(ix, iy, iw, ih);
    ctx.strokeRect(ix, iy, iw, ih);
    // Center crosshair
    ctx.strokeStyle = 'rgba(148,163,184,0.28)';
    ctx.beginPath();
    ctx.moveTo(ix + iw / 2, iy);
    ctx.lineTo(ix + iw / 2, iy + ih);
    ctx.moveTo(ix, iy + ih / 2);
    ctx.lineTo(ix + iw, iy + ih / 2);
    ctx.stroke();

    const drawBox = (tgt, isAvoid) => {
      if (!tgt || !Array.isArray(tgt.box) || tgt.box.length !== 4) return;
      const [x1, y1, x2, y2] = tgt.box;
      const bx = ix + (x1 / CAM_W) * iw;
      const by = iy + (y1 / CAM_H) * ih;
      const bw = Math.max(2, ((x2 - x1) / CAM_W) * iw);
      const bh = Math.max(2, ((y2 - y1) / CAM_H) * ih);
      ctx.strokeStyle = isAvoid ? '#ef4444' : targetStyle(tgt.label).color;
      ctx.lineWidth = 2;
      ctx.strokeRect(bx, by, bw, bh);
    };
    drawBox(snap?.avoid, true);
    drawBox(snap?.target, false);
    ctx.fillStyle = '#cbd5e1';
    ctx.font = '600 10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillText('CAM 320×240', ix + 5, iy + ih - 5);
    ctx.restore();

    // 8. Top-left HUD status badge
    ctx.save();
    ctx.fillStyle = 'rgba(226,232,240,0.85)';
    ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
    const hud = !snap?.visionFresh
      ? 'WAITING FOR LIVE CAMERA TELEMETRY'
      : snap?.pos
        ? `LOCKED · ${snap.stage?.intent || 'TRACK'} · Drag to orbit 3D`
        : `${snap.stage?.intent || 'SEARCH'} · No target in view · Drag to orbit 3D`;
    ctx.fillText(hud, 12, 22);
    ctx.restore();
  }
}
