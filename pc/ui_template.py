"""Self-contained zero-CDN HTML5 3D + multi-curve telemetry workbench template."""

from __future__ import annotations

import json
from typing import Any, Dict


def build_workbench_html(session: Dict[str, Any], title: str = "DengFOC V4 遥测与数字孪生调试台",
                         live_http: bool = False) -> str:
    payload_json = json.dumps(session, ensure_ascii=False, separators=(",", ":"))
    # Escape "</" so embedded JSON can never prematurely close <script>.
    payload_json = payload_json.replace("</", "<\\/")
    live_flag = "true" if live_http else "false"
    safe_title = (
        title.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace('"', "&quot;")
    )
    return (
        _HTML_TEMPLATE.replace("__WORKBENCH_TITLE__", safe_title)
        .replace("__LIVE_HTTP_MODE__", live_flag)
        .replace("__INITIAL_SESSION_JSON__", payload_json)
    )


_HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__WORKBENCH_TITLE__</title>
<style>
*, *::before, *::after { box-sizing: border-box; }
html, body {
  margin: 0;
  padding: 0;
  background: var(--background, #ffffff);
  color: var(--foreground, #0f172a);
  font-family: var(--font-sans, system-ui, -apple-system, "Segoe UI", Roboto, sans-serif);
  font-size: 13px;
  line-height: 1.45;
}
.wb-root {
  display: flex;
  flex-direction: column;
  gap: 12px;
}
.wb-panel {
  background: var(--card, #f8fafc);
  color: var(--card-foreground, #0f172a);
  border: 1px solid var(--border, #e2e8f0);
  border-radius: var(--radius, 10px);
  padding: 16px;
}
.wb-header {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
}
.wb-title {
  font-size: 15px;
  font-weight: 700;
  margin: 0;
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.wb-badges {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  align-items: center;
}
.wb-badge {
  display: inline-flex;
  align-items: center;
  padding: 2px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, monospace);
  background: var(--secondary, #e2e8f0);
  color: var(--secondary-foreground, #1e293b);
  border: 1px solid var(--border, #cbd5e1);
}
.wb-badge.mode-live {
  background: #dcfce7;
  color: #166534;
  border-color: #86efac;
}
.wb-badge.mode-replay {
  background: #dbeafe;
  color: #1e40af;
  border-color: #93c5fd;
}
.wb-badge.warn {
  background: #fef3c7;
  color: #92400e;
  border-color: #fcd34d;
}
.wb-badge.ok {
  background: #dcfce7;
  color: #166534;
  border-color: #86efac;
}
.wb-badge.err {
  background: #fee2e2;
  color: #991b1b;
  border-color: #fca5a5;
}
.wb-grid {
  display: grid;
  grid-template-columns: minmax(280px, 1.05fr) minmax(300px, 1.25fr);
  gap: 12px;
}
@media (max-width: 760px) {
  .wb-grid { grid-template-columns: 1fr; }
}
.wb-canvas-wrap {
  position: relative;
  width: 100%;
}
canvas.wb-3d {
  width: 100%;
  height: 300px;
  display: block;
  border-radius: calc(var(--radius, 10px) - 2px);
  border: 1px solid var(--border, #e2e8f0);
  background: var(--background, #ffffff);
  cursor: grab;
}
canvas.wb-3d:active { cursor: grabbing; }
.wb-overlay-hint {
  position: absolute;
  left: 10px;
  bottom: 8px;
  font-size: 11px;
  color: var(--muted-foreground, #64748b);
  pointer-events: none;
  font-family: var(--font-mono, monospace);
}
.wb-kv-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(118px, 1fr));
  gap: 8px;
  margin-top: 10px;
}
.wb-kv {
  padding: 7px 9px;
  border-radius: 7px;
  background: var(--background, #ffffff);
  border: 1px solid var(--border, #e2e8f0);
}
.wb-kv-label {
  font-size: 11px;
  color: var(--muted-foreground, #64748b);
}
.wb-kv-val {
  font-size: 13px;
  font-weight: 600;
  font-family: var(--font-mono, ui-monospace, monospace);
  margin-top: 2px;
}
.wb-plots {
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.wb-plot-box {
  background: var(--background, #ffffff);
  border: 1px solid var(--border, #e2e8f0);
  border-radius: 7px;
  padding: 8px 10px;
}
.wb-plot-head {
  display: flex;
  justify-content: space-between;
  align-items: center;
  font-size: 11px;
  color: var(--muted-foreground, #64748b);
  margin-bottom: 4px;
  font-family: var(--font-mono, monospace);
  flex-wrap: wrap;
  gap: 6px;
}
canvas.wb-plot {
  width: 100%;
  height: 92px;
  display: block;
  cursor: crosshair;
}
.wb-controls {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 8px;
}
.wb-btn, .wb-select, .wb-input {
  font: inherit;
  font-size: 12px;
  padding: 5px 10px;
  border-radius: 6px;
  border: 1px solid var(--border, #cbd5e1);
  background: var(--background, #ffffff);
  color: var(--foreground, #0f172a);
}
.wb-btn {
  cursor: pointer;
  font-weight: 600;
}
.wb-btn:hover {
  background: var(--accent, #f1f5f9);
  color: var(--accent-foreground, #0f172a);
}
.wb-btn.primary {
  background: var(--primary, #2563eb);
  color: var(--primary-foreground, #ffffff);
  border-color: transparent;
}
.wb-btn.danger {
  background: var(--destructive, #dc2626);
  color: #ffffff;
  border-color: transparent;
}
.wb-slider {
  flex: 1 1 180px;
  accent-color: var(--primary, #2563eb);
}
.wb-mono {
  font-family: var(--font-mono, ui-monospace, monospace);
  font-size: 12px;
}
.wb-log {
  max-height: 110px;
  overflow-y: auto;
  font-family: var(--font-mono, ui-monospace, monospace);
  font-size: 11px;
  background: var(--background, #ffffff);
  border: 1px solid var(--border, #e2e8f0);
  border-radius: 7px;
  padding: 8px 10px;
  margin-top: 8px;
}
.wb-cmd-bar {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  align-items: center;
  margin-top: 10px;
}
.wb-tuning {
  margin-top: 8px;
  border: 1px solid var(--border, #e2e8f0);
  border-radius: 7px;
  padding: 8px 10px;
  background: var(--background, #ffffff);
}
.wb-tuning summary {
  cursor: pointer;
  font-weight: 600;
  font-size: 12px;
}
.wb-tune-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(126px, 1fr));
  gap: 6px;
  margin-top: 8px;
}
.wb-tune-field {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 11px;
  color: var(--muted-foreground, #64748b);
}
.wb-tune-field input {
  width: 100%;
  padding: 4px 6px;
  border: 1px solid var(--border, #cbd5e1);
  border-radius: 5px;
  font-family: var(--font-mono, monospace);
  font-size: 12px;
}
.wb-tune-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  align-items: center;
  margin-top: 8px;
}
</style>
</head>
<body>
<div class="wb-root">
  <div class="wb-panel">
    <div class="wb-header">
      <h1 class="wb-title">
        <span>__WORKBENCH_TITLE__</span>
        <span id="badgeSource" class="wb-badge mode-replay">REPLAY</span>
      </h1>
      <div class="wb-badges">
        <span id="badgeVbus" class="wb-badge">Vbus 未测量</span>
        <span id="badgeCoord" class="wb-badge">坐标检查中</span>
        <span id="badgeCurrent" class="wb-badge">电流检查中</span>
        <span id="badgeLink" class="wb-badge ok">CRC 0 · 丢包 0</span>
        <span id="badgeWire" class="wb-badge">88B@50Hz + 48B@5Hz</span>
      </div>
    </div>

    <div class="wb-controls" style="margin-top:12px;">
      <button id="btnPlay" class="wb-btn primary" type="button">播放</button>
      <button id="btnPrev" class="wb-btn" type="button" title="后退一帧 (-20ms)">◀ 帧</button>
      <button id="btnNext" class="wb-btn" type="button" title="前进一帧 (+20ms)">帧 ▶</button>
      <select id="selSpeed" class="wb-select" aria-label="回放倍速">
        <option value="0.1">0.1× 慢放</option>
        <option value="0.25">0.25× 慢放</option>
        <option value="0.5">0.5× 慢放</option>
        <option value="1" selected>1.0× 实速</option>
        <option value="2">2.0× 倍速</option>
      </select>
      <input id="timeSlider" class="wb-slider" type="range" min="0" max="0" value="0" step="1">
      <span id="lblTime" class="wb-mono">t = 0.000 s (0 / 0)</span>
    </div>
  </div>

  <div class="wb-grid">
    <div class="wb-panel">
      <div class="wb-canvas-wrap">
        <canvas id="canvas3d" class="wb-3d"></canvas>
        <div class="wb-overlay-hint">拖拽旋转视角 · 车轮按 M0/M1 真实编码器角同步转动</div>
      </div>
      <div class="wb-kv-grid">
        <div class="wb-kv"><div class="wb-kv-label">运行模式 / 故障</div><div id="kvMode" class="wb-kv-val">-</div></div>
        <div class="wb-kv"><div class="wb-kv-label">俯仰 Pitch / 横滚</div><div id="kvPitch" class="wb-kv-val">-</div></div>
        <div class="wb-kv"><div class="wb-kv-label">位移 x / 车速 v</div><div id="kvPosVel" class="wb-kv-val">-</div></div>
        <div class="wb-kv"><div class="wb-kv-label">轮速 M0 / M1</div><div id="kvWheelSpd" class="wb-kv-val">-</div></div>
        <div class="wb-kv"><div class="wb-kv-label">指令转矩 L / R</div><div id="kvTorque" class="wb-kv-val">-</div></div>
        <div class="wb-kv"><div class="wb-kv-label">电流 Iq / 采样龄期</div><div id="kvCurrentAge" class="wb-kv-val">-</div></div>
      </div>
    </div>

    <div class="wb-panel">
      <div class="wb-plots">
        <div class="wb-plot-box">
          <div class="wb-plot-head">
            <span>姿态曲线: Pitch (°) · Roll (°) · GyroY (rad/s)</span>
            <span id="valPlot1">-</span>
          </div>
          <canvas id="plotAttitude" class="wb-plot"></canvas>
        </div>
        <div class="wb-plot-box">
          <div class="wb-plot-head">
            <span id="titlePlot2">运动曲线: 车速 (m/s) · 位移 (m)</span>
            <span id="valPlot2">-</span>
          </div>
          <canvas id="plotMotion" class="wb-plot"></canvas>
        </div>
        <div class="wb-plot-box">
          <div class="wb-plot-head">
            <span>执行器曲线: 左/右轮转矩 (mN·m) · Iq (A)</span>
            <span id="valPlot3">-</span>
          </div>
          <canvas id="plotActuator" class="wb-plot"></canvas>
        </div>
      </div>

      <div id="cmdBar" class="wb-cmd-bar" style="display:none;">
        <button class="wb-btn danger" type="button" data-cmd="emergency">EMERGENCY 急停</button>
        <button class="wb-btn" type="button" data-cmd="disarm">Disarm</button>
        <button class="wb-btn" type="button" data-cmd="reset">Reset</button>
        <button class="wb-btn" type="button" data-confirm-cmd="calibrate" data-confirm-msg="确认双轮已悬空且 12V 已开启？即将执行 FOC 校准。">Calibrate</button>
        <button class="wb-btn" type="button" data-confirm-cmd="arm" data-confirm-msg="确认场地安全、参数已核对？即将进入 balancing 输出态。">Arm</button>
        <button class="wb-btn" type="button" data-cmd="stop">Stop</button>
        <button class="wb-btn" type="button" data-cmd="status">Status</button>
        <button class="wb-btn" type="button" data-cmd="telemetry binary">Binary流</button>
        <input id="cmdInput" class="wb-input" style="flex:1 1 150px;" placeholder="输入行命令 (如 set pitch_offset -0.01)">
        <button id="btnSendCmd" class="wb-btn primary" type="button">发送</button>
      </div>

      <details id="tuningPanel" class="wb-tuning" style="display:none;">
        <summary>Standby 调参（逐条间隔 300ms 发送，防队列溢出）</summary>
        <div class="wb-tune-grid">
          <label class="wb-tune-field">pitch_offset (rad)<input data-param="pitch_offset" type="number" step="0.001" placeholder="留空不改"></label>
          <label class="wb-tune-field">max_tilt (rad)<input data-param="max_tilt" type="number" step="0.05" placeholder="如 0.45"></label>
          <label class="wb-tune-field">torque_limit (N·m)<input data-param="torque_limit" type="number" step="0.005" placeholder="如 0.045"></label>
          <label class="wb-tune-field">max_pitch (rad)<input data-param="max_pitch" type="number" step="0.05" placeholder="如 0.20"></label>
          <label class="wb-tune-field">max_i_pitch (rad)<input data-param="max_i_pitch" type="number" step="0.01" placeholder="如 0.08"></label>
          <label class="wb-tune-field">pitch_kp<input data-param="pitch_kp" type="number" step="0.01" placeholder="如 0.42"></label>
          <label class="wb-tune-field">pitch_kd<input data-param="pitch_kd" type="number" step="0.002" placeholder="如 0.038"></label>
          <label class="wb-tune-field">speed_kp<input data-param="speed_kp" type="number" step="0.01" placeholder="如 0.14"></label>
          <label class="wb-tune-field">speed_ki<input data-param="speed_ki" type="number" step="0.01" placeholder="如 0.04"></label>
          <label class="wb-tune-field">yaw_kp<input data-param="yaw_kp" type="number" step="0.005" placeholder="如 0.025"></label>
        </div>
        <div class="wb-tune-actions">
          <button id="btnReadPitchZero" class="wb-btn" type="button">读取当前 Pitch 为零点</button>
          <button id="btnApplyTuning" class="wb-btn primary" type="button">下发调参</button>
          <span id="tuningStatus" class="wb-mono"></span>
        </div>
      </details>

      <div id="eventLog" class="wb-log"></div>
    </div>
  </div>
</div>

<script>
(function() {
  const LIVE_HTTP = __LIVE_HTTP_MODE__;
  const session = __INITIAL_SESSION_JSON__;

  let fastFrames = session.fast_frames || [];
  let sysFrames = session.system_frames || [];
  let replies = session.replies || [];
  let notices = session.notices || [];
  let stats = session.stats || {};

  let cursor = 0;
  let playing = false;
  let speedRate = 1.0;
  let lastRafMs = 0;
  let accumUs = 0;
  let followLive = LIVE_HTTP && !session.readonly;

  // 3D camera orbit angles
  let camYaw = -0.62;
  let camElev = 0.34;
  let dragging3d = false;
  let dragStartX = 0;
  let dragStartY = 0;

  // Unwrapped wheel angles for smooth visual spoke rotation across [0, 2pi)
  let unwrappedM0 = [];
  let unwrappedM1 = [];

  function rebuildUnwrappedWheels() {
    unwrappedM0 = new Array(fastFrames.length).fill(0);
    unwrappedM1 = new Array(fastFrames.length).fill(0);
    const TWO_PI = Math.PI * 2;
    for (let i = 1; i < fastFrames.length; i++) {
      const p0 = fastFrames[i - 1].m0_angle_rad;
      const c0 = fastFrames[i].m0_angle_rad;
      let d0 = (c0 != null && p0 != null) ? (c0 - p0) : 0;
      if (d0 > Math.PI) d0 -= TWO_PI;
      if (d0 < -Math.PI) d0 += TWO_PI;
      unwrappedM0[i] = unwrappedM0[i - 1] + d0;

      const p1 = fastFrames[i - 1].m1_angle_rad;
      const c1 = fastFrames[i].m1_angle_rad;
      let d1 = (c1 != null && p1 != null) ? (c1 - p1) : 0;
      if (d1 > Math.PI) d1 -= TWO_PI;
      if (d1 < -Math.PI) d1 += TWO_PI;
      unwrappedM1[i] = unwrappedM1[i - 1] + d1;
    }
  }
  rebuildUnwrappedWheels();

  function cssColor(varName, fallback) {
    const v = getComputedStyle(document.documentElement).getPropertyValue(varName).trim();
    return v || fallback;
  }

  const elSource = document.getElementById("badgeSource");
  const elVbus = document.getElementById("badgeVbus");
  const elCoord = document.getElementById("badgeCoord");
  const elCurrent = document.getElementById("badgeCurrent");
  const elLink = document.getElementById("badgeLink");
  const elWire = document.getElementById("badgeWire");
  const elSlider = document.getElementById("timeSlider");
  const elTime = document.getElementById("lblTime");
  const elPlay = document.getElementById("btnPlay");
  const elLog = document.getElementById("eventLog");
  const elCmdBar = document.getElementById("cmdBar");
  const elTuningPanel = document.getElementById("tuningPanel");

  if (LIVE_HTTP && !session.readonly) {
    elCmdBar.style.display = "flex";
    elTuningPanel.style.display = "block";
  }

  function findSysForTime(tsUs) {
    if (!sysFrames.length) return null;
    let chosen = sysFrames[0];
    for (let i = 0; i < sysFrames.length; i++) {
      if (sysFrames[i].timestamp_us <= tsUs) chosen = sysFrames[i];
      else break;
    }
    return chosen;
  }

  function renderEventLog() {
    const items = [];
    for (const r of replies.slice(-16)) {
      items.push(`[${(r.timestamp_us * 1e-6).toFixed(3)}s] ${r.stage} id=${r.request_id} action=${r.action} ${r.code} (${r.reason}) mode=${r.mode} fault=${r.fault}`);
    }
    for (const n of notices.slice(-8)) {
      items.push(`[${(n.timestamp_us * 1e-6).toFixed(3)}s] notice: ${n.text}`);
    }
    if (!items.length) {
      elLog.textContent = session.readonly
        ? "只读回放模式：命令出口已物理隔离，不会向实车发送任何控制字节。"
        : "实时连接就绪：等待 COBS 二进制应答或事件帧...";
    } else {
      elLog.textContent = items.join("\n");
      elLog.scrollTop = elLog.scrollHeight;
    }
  }

  function updateHeaderAndStats() {
    const srcMode = session.source_mode || "REPLAY";
    elSource.textContent = session.readonly ? `${srcMode} · 只读` : `${srcMode} · 实时串口`;
    elSource.className = "wb-badge " + (session.readonly ? "mode-replay" : "mode-live");

    const crcErr = stats.crc_errors || 0;
    const frmErr = stats.framing_errors || 0;
    const drop = stats.dropped_packets || 0;
    const segs = stats.segments || 1;
    elLink.textContent = `包 ${stats.packets_ok || fastFrames.length} · CRC错 ${crcErr} · 帧错 ${frmErr} · 丢包 ${drop} · 分段 ${segs}`;
    elLink.className = "wb-badge " + ((crcErr + frmErr + drop) === 0 ? "ok" : "warn");

    if (fastFrames.length >= 2) {
      const spanS = Math.max(0.001, (fastFrames[fastFrames.length - 1].timestamp_us - fastFrames[0].timestamp_us) * 1e-6);
      const bps = session.wire_bytes ? Math.round(session.wire_bytes / spanS) : Math.round(fastFrames.length * 88 / spanS);
      const pct = ((bps / 11520) * 100).toFixed(1);
      elWire.textContent = `${bps} B/s (${pct}% @ 115200)`;
    }

    elSlider.max = String(Math.max(0, fastFrames.length - 1));
    elSlider.value = String(cursor);

    const f = fastFrames[cursor];
    const sys = f ? findSysForTime(f.timestamp_us) : (sysFrames[sysFrames.length - 1] || null);
    if (!f) {
      elTime.textContent = "等待数据帧...";
      return;
    }

    const t0 = fastFrames[0].timestamp_us;
    const relS = ((f.timestamp_us - t0) * 1e-6).toFixed(3);
    elTime.textContent = `t = ${relS} s (${cursor + 1} / ${fastFrames.length}) [seg ${f.segment_id}]`;

    if (sys && sys.bus_voltage_valid && sys.bus_voltage_v != null) {
      const v = Number(sys.bus_voltage_v);
      const dtTxt = sys.slow_dt_us != null ? `${sys.slow_dt_us}us` : "-";
      elVbus.textContent = `Vbus ${v.toFixed(2)} V · ${dtTxt}`;
      elVbus.className = "wb-badge " + (v >= 10.5 ? "ok" : (v >= 9.5 ? "warn" : "err"));
    } else {
      elVbus.textContent = "Vbus 未测量";
      elVbus.className = "wb-badge";
    }

    elCoord.textContent = f.body_calibrated ? "车体坐标: 已标定" : "传感器原生轴 (未标定车体)";
    elCoord.className = "wb-badge " + (f.body_calibrated ? "ok" : "warn");

    if (f.motor_current_valid) {
      elCurrent.textContent = "相电流 Iq: 有效";
      elCurrent.className = "wb-badge ok";
    } else if (sys && sys.calibration !== "unavailable") {
      elCurrent.textContent = "电流: 待机/未输出";
      elCurrent.className = "wb-badge warn";
    } else {
      elCurrent.textContent = "电流: 未测量 (NullMotors)";
      elCurrent.className = "wb-badge warn";
    }

    const modeTxt = sys ? `${sys.mode} / ${sys.fault} · ${sys.calibration}` : (f.control_enabled ? "balancing" : "standby");
    document.getElementById("kvMode").textContent = modeTxt;

    const pitchDeg = f.pitch_rad != null ? (f.pitch_rad * 180 / Math.PI).toFixed(2) + "°" : "invalid";
    const rollDeg = f.roll_rad != null ? (f.roll_rad * 180 / Math.PI).toFixed(2) + "°" : "invalid";
    document.getElementById("kvPitch").textContent = `${pitchDeg} / ${rollDeg}`;

    if (f.vehicle_state_valid) {
      document.getElementById("kvPosVel").textContent =
        `${(f.position_m || 0).toFixed(3)} m / ${(f.speed_mps || 0).toFixed(3)} m/s`;
    } else {
      document.getElementById("kvPosVel").textContent = "未配置几何半径";
    }

    const w0 = f.m0_speed_radps != null ? f.m0_speed_radps.toFixed(2) : "-";
    const w1 = f.m1_speed_radps != null ? f.m1_speed_radps.toFixed(2) : "-";
    document.getElementById("kvWheelSpd").textContent = `${w0} / ${w1} rad/s`;

    document.getElementById("kvTorque").textContent =
      `${(f.left_torque_nm * 1000).toFixed(1)} / ${(f.right_torque_nm * 1000).toFixed(1)} mN·m`;

    const iqStr = f.motor_current_valid
      ? `${(f.left_iq_a || 0).toFixed(2)}/${(f.right_iq_a || 0).toFixed(2)} A`
      : "N/A";
    document.getElementById("kvCurrentAge").textContent = `${iqStr} · ${f.imu_age_us}µs`;
  }

  function resizeCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(10, Math.round(rect.width * dpr));
    const h = Math.max(10, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    return { ctx: canvas.getContext("2d"), w, h, dpr };
  }

  function draw3dRobot() {
    const canvas = document.getElementById("canvas3d");
    const { ctx, w, h, dpr } = resizeCanvas(canvas);
    ctx.clearRect(0, 0, w, h);

    const fg = cssColor("--foreground", "#0f172a");
    const muted = cssColor("--muted-foreground", "#64748b");
    const border = cssColor("--border", "#cbd5e1");
    const c1 = cssColor("--chart-1", "#2563eb");
    const c2 = cssColor("--chart-2", "#16a34a");
    const c3 = cssColor("--chart-3", "#ea580c");
    const c4 = cssColor("--chart-4", "#9333ea");

    const f = fastFrames[cursor] || {};
    const pitch = f.pitch_rad || 0;
    const roll = f.roll_rad || 0;
    const posX = f.vehicle_state_valid ? (f.position_m || 0) : 0;
    const wheelL = unwrappedM0[cursor] || (f.m0_angle_rad || 0);
    const wheelR = unwrappedM1[cursor] || (f.m1_angle_rad || 0);

    const scale = Math.min(w, h) * 2.35;
    const cx = w * 0.5;
    const cy = h * 0.68;

    const cosY = Math.cos(camYaw), sinY = Math.sin(camYaw);
    const cosE = Math.cos(camElev), sinE = Math.sin(camElev);

    function project(px, py, pz) {
      // Camera tracks robot x smoothly while grid slides underneath
      const rx = px - posX;
      const x1 = rx * cosY - py * sinY;
      const y1 = rx * sinY + py * cosY;
      const z2 = pz * cosE - y1 * sinE;
      const depth = y1 * cosE + pz * sinE + 0.55;
      const persp = 0.58 / Math.max(0.18, depth);
      return { x: cx + x1 * scale * persp, y: cy - z2 * scale * persp, depth };
    }

    // Rotate body local point (bx, by, bz) around wheel axle at z = r_wheel (0.03275m)
    const rWheel = 0.03275;
    const halfTrack = 0.068;
    const cosP = Math.cos(pitch), sinP = Math.sin(pitch);
    const cosR = Math.cos(roll), sinR = Math.sin(roll);
    function bodyWorld(bx, by, bz) {
      // Roll around X, then Pitch around Y (positive pitch leans forward +X)
      const y1 = by * cosR - bz * sinR;
      const z1 = by * sinR + bz * cosR;
      const wx = bx * cosP + z1 * sinP + posX;
      const wy = y1;
      const wz = -bx * sinP + z1 * cosP + rWheel;
      return [wx, wy, wz];
    }

    // 1. Ground grid (5 cm spacing)
    ctx.lineWidth = 1 * dpr;
    ctx.strokeStyle = border;
    ctx.globalAlpha = 0.55;
    const baseGridX = Math.floor(posX / 0.05) * 0.05;
    for (let gx = baseGridX - 0.30; gx <= baseGridX + 0.301; gx += 0.05) {
      const a = project(gx, -0.22, 0);
      const b = project(gx, 0.22, 0);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }
    for (let gy = -0.20; gy <= 0.201; gy += 0.05) {
      const a = project(posX - 0.30, gy, 0);
      const b = project(posX + 0.30, gy, 0);
      ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    }
    ctx.globalAlpha = 1.0;

    // Origin marker at x = 0
    if (Math.abs(posX) < 0.32) {
      const o1 = project(0, -0.14, 0.001);
      const o2 = project(0, 0.14, 0.001);
      ctx.strokeStyle = c3;
      ctx.lineWidth = 2 * dpr;
      ctx.beginPath(); ctx.moveTo(o1.x, o1.y); ctx.lineTo(o2.x, o2.y); ctx.stroke();
    }

    function drawBox(hx, hy, z0, z1, strokeCol, fillCol, alpha) {
      const pts = [
        bodyWorld(-hx, -hy, z0), bodyWorld(hx, -hy, z0),
        bodyWorld(hx, hy, z0),   bodyWorld(-hx, hy, z0),
        bodyWorld(-hx, -hy, z1), bodyWorld(hx, -hy, z1),
        bodyWorld(hx, hy, z1),   bodyWorld(-hx, hy, z1),
      ].map(p => project(p[0], p[1], p[2]));

      const faces = [
        [0,1,2,3], [4,5,6,7], [0,1,5,4], [1,2,6,5], [2,3,7,6], [3,0,4,7]
      ];
      faces.sort((fa, fb) => {
        const da = (pts[fa[0]].depth + pts[fa[2]].depth) * 0.5;
        const db = (pts[fb[0]].depth + pts[fb[2]].depth) * 0.5;
        return db - da;
      });
      ctx.lineWidth = 1.4 * dpr;
      for (const fc of faces) {
        ctx.beginPath();
        ctx.moveTo(pts[fc[0]].x, pts[fc[0]].y);
        for (let k = 1; k < 4; k++) ctx.lineTo(pts[fc[k]].x, pts[fc[k]].y);
        ctx.closePath();
        ctx.fillStyle = fillCol;
        ctx.globalAlpha = alpha;
        ctx.fill();
        ctx.globalAlpha = 0.9;
        ctx.strokeStyle = strokeCol;
        ctx.stroke();
      }
      ctx.globalAlpha = 1.0;
    }

    function drawWheel(yOffset, angleRad, color) {
      const segs = 24;
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.4 * dpr;
      ctx.beginPath();
      for (let i = 0; i <= segs; i++) {
        const th = (i / segs) * Math.PI * 2;
        const wx = posX + rWheel * Math.cos(th);
        const wy = yOffset;
        const wz = rWheel + rWheel * Math.sin(th);
        const p = project(wx, wy, wz);
        if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();

      // 4 rotating spokes so wheel motion is unmistakable
      const hub = project(posX, yOffset, rWheel);
      ctx.lineWidth = 1.6 * dpr;
      for (let sp = 0; sp < 4; sp++) {
        const th = -angleRad + sp * (Math.PI * 0.5);
        const rim = project(posX + rWheel * Math.cos(th), yOffset, rWheel + rWheel * Math.sin(th));
        ctx.beginPath();
        ctx.moveTo(hub.x, hub.y);
        ctx.lineTo(rim.x, rim.y);
        ctx.stroke();
      }
    }

    // Back-to-front draw order based on camera yaw
    const leftFirst = sinY > 0;
    if (leftFirst) drawWheel(halfTrack, wheelL, c1);
    else drawWheel(-halfTrack, wheelR, c4);

    // Axle bar
    const axL = project(posX, halfTrack, rWheel);
    const axR = project(posX, -halfTrack, rWheel);
    ctx.strokeStyle = muted;
    ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.moveTo(axL.x, axL.y); ctx.lineTo(axR.x, axR.y); ctx.stroke();

    // Main acrylic/3D-printed chassis + top green DengFOC V4 PCB
    drawBox(0.026, 0.056, -0.006, 0.058, c1, c1, 0.16);
    drawBox(0.024, 0.036, 0.059, 0.064, c2, c2, 0.36);

    // Body forward (+X) & up (+Z) triad arrow from top PCB
    const imu0 = bodyWorld(0, 0, 0.065);
    const imuX = bodyWorld(0.042, 0, 0.065);
    const imuZ = bodyWorld(0, 0, 0.105);
    const p0 = project(imu0[0], imu0[1], imu0[2]);
    const pX = project(imuX[0], imuX[1], imuX[2]);
    const pZ = project(imuZ[0], imuZ[1], imuZ[2]);
    ctx.lineWidth = 2.2 * dpr;
    ctx.strokeStyle = c3;
    ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(pX.x, pX.y); ctx.stroke();
    ctx.strokeStyle = c2;
    ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(pZ.x, pZ.y); ctx.stroke();

    if (leftFirst) drawWheel(-halfTrack, wheelR, c4);
    else drawWheel(halfTrack, wheelL, c1);

    ctx.fillStyle = fg;
    ctx.font = `${11 * dpr}px monospace`;
    ctx.fillText(`Pitch ${(pitch * 180 / Math.PI).toFixed(2)}°`, 10 * dpr, 18 * dpr);
  }

  function drawPlot(canvasId, seriesList, valueLabelId) {
    const canvas = document.getElementById(canvasId);
    const { ctx, w, h, dpr } = resizeCanvas(canvas);
    ctx.clearRect(0, 0, w, h);
    if (!fastFrames.length) return;

    const border = cssColor("--border", "#cbd5e1");
    const fg = cssColor("--foreground", "#0f172a");
    const padL = 8 * dpr, padR = 8 * dpr, padT = 6 * dpr, padB = 6 * dpr;
    const pw = Math.max(1, w - padL - padR);
    const ph = Math.max(1, h - padT - padB);

    let minV = Infinity, maxV = -Infinity;
    for (const s of seriesList) {
      for (let i = 0; i < fastFrames.length; i++) {
        const v = s.get(fastFrames[i]);
        if (v != null && Number.isFinite(v)) {
          if (v < minV) minV = v;
          if (v > maxV) maxV = v;
        }
      }
    }
    if (!Number.isFinite(minV) || !Number.isFinite(maxV)) {
      minV = -1; maxV = 1;
    }
    if (Math.abs(maxV - minV) < 1e-4) {
      minV -= 0.5; maxV += 0.5;
    } else {
      const margin = (maxV - minV) * 0.1;
      minV -= margin; maxV += margin;
    }

    const yOf = v => padT + ph * (1 - (v - minV) / (maxV - minV));
    const xOf = idx => padL + (fastFrames.length <= 1 ? 0 : (idx / (fastFrames.length - 1)) * pw);

    // Zero baseline
    if (minV <= 0 && maxV >= 0) {
      const y0 = yOf(0);
      ctx.strokeStyle = border;
      ctx.lineWidth = 1 * dpr;
      ctx.beginPath(); ctx.moveTo(padL, y0); ctx.lineTo(padL + pw, y0); ctx.stroke();
    }

    // Reboot segment dividers
    ctx.strokeStyle = "#ef4444";
    ctx.lineWidth = 1 * dpr;
    for (let i = 1; i < fastFrames.length; i++) {
      if (fastFrames[i].segment_id !== fastFrames[i - 1].segment_id) {
        const sx = xOf(i);
        ctx.beginPath(); ctx.moveTo(sx, padT); ctx.lineTo(sx, padT + ph); ctx.stroke();
      }
    }

    // Series curves
    for (const s of seriesList) {
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.6 * dpr;
      ctx.beginPath();
      let penDown = false;
      for (let i = 0; i < fastFrames.length; i++) {
        // Break line across MCU reboot segment boundaries
        if (i > 0 && fastFrames[i].segment_id !== fastFrames[i - 1].segment_id) {
          penDown = false;
        }
        const v = s.get(fastFrames[i]);
        if (v == null || !Number.isFinite(v)) {
          penDown = false;
          continue;
        }
        const x = xOf(i), y = yOf(v);
        if (!penDown) { ctx.moveTo(x, y); penDown = true; }
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    // Current time cursor
    const cx = xOf(cursor);
    ctx.strokeStyle = fg;
    ctx.globalAlpha = 0.55;
    ctx.lineWidth = 1.2 * dpr;
    ctx.beginPath(); ctx.moveTo(cx, 0); ctx.lineTo(cx, h); ctx.stroke();
    ctx.globalAlpha = 1.0;

    const curFrame = fastFrames[cursor];
    if (curFrame) {
      const parts = seriesList.map(s => {
        const v = s.get(curFrame);
        return `${s.label}=${v == null ? "N/A" : v.toFixed(s.digits || 2)}`;
      });
      document.getElementById(valueLabelId).textContent = parts.join("  ");
    }
  }

  function renderAll() {
    if (cursor >= fastFrames.length) cursor = Math.max(0, fastFrames.length - 1);
    updateHeaderAndStats();
    draw3dRobot();

    const c1 = cssColor("--chart-1", "#2563eb");
    const c2 = cssColor("--chart-2", "#16a34a");
    const c3 = cssColor("--chart-3", "#ea580c");
    const c4 = cssColor("--chart-4", "#9333ea");
    const c5 = cssColor("--chart-5", "#db2777");

    drawPlot("plotAttitude", [
      { label: "Pitch°", color: c1, digits: 2, get: f => f.pitch_rad != null ? f.pitch_rad * 180 / Math.PI : null },
      { label: "Roll°",  color: c2, digits: 2, get: f => f.roll_rad != null ? f.roll_rad * 180 / Math.PI : null },
      { label: "GyroY",  color: c3, digits: 2, get: f => f.gyro_y_radps }
    ], "valPlot1");

    const hasVehicle = fastFrames.some(f => f.vehicle_state_valid);
    document.getElementById("titlePlot2").textContent = hasVehicle
      ? "运动曲线: 车速 v (m/s) · 位移 x (m)"
      : "轮速曲线 (未配置车轮几何): M0 / M1 (rad/s)";
    if (hasVehicle) {
      drawPlot("plotMotion", [
        { label: "v(m/s)", color: c1, digits: 3, get: f => f.speed_mps },
        { label: "x(m)",   color: c4, digits: 3, get: f => f.position_m }
      ], "valPlot2");
    } else {
      drawPlot("plotMotion", [
        { label: "M0(rad/s)", color: c1, digits: 2, get: f => f.m0_speed_radps },
        { label: "M1(rad/s)", color: c4, digits: 2, get: f => f.m1_speed_radps }
      ], "valPlot2");
    }

    drawPlot("plotActuator", [
      { label: "τL(mNm)", color: c3, digits: 1, get: f => f.left_torque_nm * 1000 },
      { label: "τR(mNm)", color: c5, digits: 1, get: f => f.right_torque_nm * 1000 },
      { label: "IqL(A)",  color: c2, digits: 2, get: f => f.motor_current_valid ? f.left_iq_a : null }
    ], "valPlot3");
  }

  // Interactive 3D drag orbit
  const c3d = document.getElementById("canvas3d");
  c3d.addEventListener("pointerdown", e => {
    dragging3d = true; dragStartX = e.clientX; dragStartY = e.clientY;
    c3d.setPointerCapture(e.pointerId);
  });
  c3d.addEventListener("pointermove", e => {
    if (!dragging3d) return;
    camYaw += (e.clientX - dragStartX) * 0.01;
    camElev = Math.max(-0.1, Math.min(1.25, camElev + (e.clientY - dragStartY) * 0.008));
    dragStartX = e.clientX; dragStartY = e.clientY;
    renderAll();
  });
  c3d.addEventListener("pointerup", () => { dragging3d = false; });

  // Click/drag any plot to scrub directly
  for (const pid of ["plotAttitude", "plotMotion", "plotActuator"]) {
    const pc = document.getElementById(pid);
    let scrubbing = false;
    const scrubTo = e => {
      if (!fastFrames.length) return;
      const rect = pc.getBoundingClientRect();
      const ratio = Math.max(0, Math.min(1, (e.clientX - rect.left) / Math.max(1, rect.width)));
      cursor = Math.round(ratio * (fastFrames.length - 1));
      followLive = false;
      renderAll();
    };
    pc.addEventListener("pointerdown", e => { scrubbing = true; playing = false; elPlay.textContent = "播放"; pc.setPointerCapture(e.pointerId); scrubTo(e); });
    pc.addEventListener("pointermove", e => { if (scrubbing) scrubTo(e); });
    pc.addEventListener("pointerup", () => { scrubbing = false; });
  }

  elSlider.addEventListener("input", () => {
    cursor = Number(elSlider.value) || 0;
    playing = false;
    followLive = false;
    elPlay.textContent = "播放";
    renderAll();
  });

  elPlay.addEventListener("click", () => {
    if (!fastFrames.length) return;
    if (!playing && cursor >= fastFrames.length - 1) cursor = 0;
    playing = !playing;
    elPlay.textContent = playing ? "暂停" : "播放";
    lastRafMs = performance.now();
    accumUs = 0;
  });

  document.getElementById("btnPrev").addEventListener("click", () => {
    playing = false; followLive = false; elPlay.textContent = "播放";
    cursor = Math.max(0, cursor - 1);
    renderAll();
  });
  document.getElementById("btnNext").addEventListener("click", () => {
    playing = false; followLive = false; elPlay.textContent = "播放";
    cursor = Math.min(Math.max(0, fastFrames.length - 1), cursor + 1);
    renderAll();
  });
  document.getElementById("selSpeed").addEventListener("change", e => {
    speedRate = Number(e.target.value) || 1.0;
  });

  function tickPlayback(nowMs) {
    if (playing && fastFrames.length > 1) {
      const dtMs = Math.min(100, Math.max(0, nowMs - lastRafMs));
      lastRafMs = nowMs;
      accumUs += dtMs * 1000 * speedRate;
      while (cursor + 1 < fastFrames.length) {
        const gap = Math.max(5000, fastFrames[cursor + 1].timestamp_us - fastFrames[cursor].timestamp_us);
        // Do not interpolate time across MCU reboot segment resets
        const stepUs = fastFrames[cursor + 1].segment_id !== fastFrames[cursor].segment_id ? 20000 : Math.min(gap, 200000);
        if (accumUs >= stepUs) {
          accumUs -= stepUs;
          cursor++;
        } else {
          break;
        }
      }
      if (cursor >= fastFrames.length - 1) {
        playing = false;
        elPlay.textContent = "播放";
      }
      renderAll();
    } else {
      lastRafMs = nowMs;
    }
    requestAnimationFrame(tickPlayback);
  }

  // Live SSE streaming & command submission (enabled ONLY when served by Live WorkbenchHttpServer)
  if (LIVE_HTTP && !session.readonly) {
    const es = new EventSource("/api/events");
    es.onmessage = ev => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg.stats) stats = msg.stats;
        if (msg.fast) {
          fastFrames.push(msg.fast);
          if (fastFrames.length > 1500) fastFrames.shift();
          rebuildUnwrappedWheels();
          if (followLive) cursor = fastFrames.length - 1;
        }
        if (msg.system) {
          sysFrames.push(msg.system);
          if (sysFrames.length > 300) sysFrames.shift();
        }
        if (msg.reply) {
          replies.push(msg.reply);
          renderEventLog();
        }
        if (msg.notice) {
          notices.push(msg.notice);
          renderEventLog();
        }
        renderAll();
      } catch (_) {}
    };

    async function sendCmd(cmd) {
      if (!cmd || !cmd.trim()) return;
      await fetch("/api/cmd", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ cmd: cmd.trim() })
      });
    }
    for (const btn of elCmdBar.querySelectorAll("button[data-cmd]")) {
      btn.addEventListener("click", () => sendCmd(btn.getAttribute("data-cmd")));
    }
    for (const btn of elCmdBar.querySelectorAll("button[data-confirm-cmd]")) {
      btn.addEventListener("click", () => {
        const msg = btn.getAttribute("data-confirm-msg") || "确认发送该命令？";
        if (window.confirm(msg)) sendCmd(btn.getAttribute("data-confirm-cmd"));
      });
    }
    const elTuneStatus = document.getElementById("tuningStatus");
    document.getElementById("btnReadPitchZero").addEventListener("click", () => {
      const latest = fastFrames.length ? fastFrames[fastFrames.length - 1] : null;
      if (!latest || latest.pitch_rad == null || !Number.isFinite(latest.pitch_rad)) {
        elTuneStatus.textContent = "无有效 Pitch 样本";
        return;
      }
      const pInp = elTuningPanel.querySelector('input[data-param="pitch_offset"]');
      pInp.value = Number(latest.pitch_rad).toFixed(4);
      elTuneStatus.textContent = `已填入 pitch_offset=${pInp.value} rad`;
    });
    document.getElementById("btnApplyTuning").addEventListener("click", async () => {
      const cmds = [];
      for (const field of elTuningPanel.querySelectorAll("input[data-param]")) {
        const raw = field.value.trim();
        if (!raw) continue;
        const val = Number(raw);
        if (!Number.isFinite(val)) {
          elTuneStatus.textContent = `无效数值: ${field.getAttribute("data-param")}`;
          return;
        }
        cmds.push(`set ${field.getAttribute("data-param")} ${raw}`);
      }
      if (!cmds.length) {
        elTuneStatus.textContent = "请至少填写一项参数";
        return;
      }
      for (let i = 0; i < cmds.length; i++) {
        elTuneStatus.textContent = `下发 (${i + 1}/${cmds.length}): ${cmds[i]}`;
        await sendCmd(cmds[i]);
        if (i + 1 < cmds.length) await new Promise(r => setTimeout(r, 300));
      }
      elTuneStatus.textContent = `已发送 ${cmds.length} 条调参命令`;
    });
    const inp = document.getElementById("cmdInput");
    document.getElementById("btnSendCmd").addEventListener("click", () => {
      sendCmd(inp.value); inp.value = "";
    });
    inp.addEventListener("keydown", e => {
      if (e.key === "Enter") { sendCmd(inp.value); inp.value = ""; }
    });
  }

  window.addEventListener("resize", renderAll);
  renderEventLog();
  renderAll();
  requestAnimationFrame(tickPlayback);
})();
</script>
</body>
</html>
"""
