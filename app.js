/**
 * TELEARM STUDIO — 5-DOF Robotic Arm Controller
 * Wi-Fi HTTP REST (arm_controller.ino) + MediaPipe Hand Tracking + Refined Mouse Tracking
 * ESP32 joint order: 0=Base, 1=Shoulder, 2=Elbow, 3=Claw, 4=Gripper
 * Display order (top→bottom bars): Gripper, Claw, Elbow, Shoulder, Base
 */

// ─── Joint Config ─────────────────────────────────────────────────────────
const JOINTS = [
  { key: 'base', label: 'BASE', esp32Index: 0, min: 0, max: 180, home: 90 },
  { key: 'shoulder', label: 'SHOULDER', esp32Index: 1, min: 0, max: 180, home: 90 },
  { key: 'elbow', label: 'ELBOW', esp32Index: 2, min: 0, max: 180, home: 90 },
  { key: 'claw', label: 'CLAW', esp32Index: 3, min: 60, max: 160, home: 90 },
  { key: 'gripper', label: 'GRIPPER', esp32Index: 4, min: 20, max: 135, home: 90 },
];

const BAR_DISPLAY_ORDER = ['gripper', 'claw', 'elbow', 'shoulder', 'base'];

// ─── Application State ────────────────────────────────────────────────────
const state = {
  espIp: '192.168.4.1',
  isConnected: false,
  frozen: false,

  // Control mode: 'manual' | 'hand' | 'mouse' | 'gamepad'
  mode: 'manual',

  // Per-joint live values
  angles: { base: 90, shoulder: 90, elbow: 90, claw: 90, gripper: 90 },

  // Per-joint settings (sensitivity, invert, min, max)
  settings: {
    base: { sensitivity: 1.0, invert: false, min: 0, max: 180 },
    shoulder: { sensitivity: 1.0, invert: false, min: 0, max: 180 },
    elbow: { sensitivity: 1.0, invert: false, min: 0, max: 180 },
    claw: { sensitivity: 1.0, invert: false, min: 60, max: 160 },
    gripper: { sensitivity: 1.0, invert: false, min: 20, max: 135 },
  },

  // Saved positions & playback
  savedPositions: [],
  isPlaying: false,
  playbackIndex: 0,
  playbackTimer: null,
  stepDurationMs: 900,

  // Max speed (deg/s) & Acceleration sent to ESP32
  maxSpeed: 120,
  accelAmount: 450,
  useAccel: true,

  // Gamepad sensitivity multiplier (adjustable via D-Pad ▲ / ▼)
  padSensitivity: 0.60,

  txCount: 0,
  sendDebounceTimeout: null,
  inFlight: false,
  lastSentAngles: null,
};

// ─── DOM Cache ─────────────────────────────────────────────────────────────
const $ = id => document.getElementById(id);
const el = {
  wifiIpInput: $('wifiIpInput'),
  btnConnectWifi: $('btnConnectWifi'),
  espStatusText: $('espStatusText'),
  txCountText: $('txCountText'),

  btnEstop: $('btnEstop'),
  btnSettings: $('btnSettings'),

  btnSavePose: $('btnSavePose'),
  savedCountBadge: $('savedCountBadge'),
  btnPlayPoses: $('btnPlayPoses'),
  playPosesText: $('playPosesText'),
  btnStopPoses: $('btnStopPoses'),

  activeModeBadge: $('activeModeBadge'),
  btnHandControl: $('btnHandControl'),
  btnMouseControl: $('btnMouseControl'),
  btnGamepadControl: $('btnGamepadControl'),

  btnExportPoses: $('btnExportPoses'),
  btnImportPoses: $('btnImportPoses'),
  importFileInput: $('importFileInput'),
  btnResetAll: $('btnResetAll'),
  btnHome: $('btnHome'),
  btnEnableServos: $('btnEnableServos'),

  stepDurTrack: $('stepDurTrack'),
  stepDurFill: $('stepDurFill'),
  stepDurVal: $('stepDurVal'),

  maxSpeedTrack: $('maxSpeedTrack'),
  maxSpeedFill: $('maxSpeedFill'),
  maxSpeedVal: $('maxSpeedVal'),

  accelTrack: $('accelTrack'),
  accelFill: $('accelFill'),
  accelVal: $('accelVal'),
  btnToggleAccel: $('btnToggleAccel'),

  livePacketPreview: $('livePacketPreview'),
  txPacketPreview: $('txPacketPreview'),
  fkCoordsText: $('fkCoordsText'),
  latencyVal: $('latencyVal'),

  // SVG arm elements
  svgBaseTick: $('svgBaseTick'),
  svgShoulderGroup: $('svgShoulderGroup'),
  svgElbowGroup: $('svgElbowGroup'),
  svgClawGroup: $('svgClawGroup'),
  svgLeftJaw: $('svgLeftJaw'),
  svgRightJaw: $('svgRightJaw'),

  leaderLinesSvg: $('leaderLinesSvg'),
  centerStage: $('centerStage'),
  barsWrap: $('barsWrap'),

  // Hand Tracking elements
  handTrackPanel: $('handTrackPanel'),
  htStateBadge: $('htStateBadge'),
  htCalFill: $('htCalFill'),
  htVideo: $('htVideo'),
  htCanvas: $('htCanvas'),
  btnHtCalibrate: $('btnHtCalibrate'),
  btnHtClose: $('btnHtClose'),

  // Gamepad / Controller elements
  gamepadPanel: $('gamepadPanel'),
  padStatusDot: $('padStatusDot'),
  padStatusText: $('padStatusText'),
  padRawInputs: $('padRawInputs'),
  padModeInfo: $('padModeInfo'),
  btnPadClose: $('btnPadClose'),
  padSensVal: $('padSensVal'),

  // Mouse Tracking elements
  mouseTrackHud: $('mouseTrackHud'),
  mouseReticle: $('mouseReticle'),

  toastContainer: $('toastContainer'),

  settingsModal: $('settingsModal'),
  btnCloseSettings: $('btnCloseSettings'),
  settingsRows: $('settingsRows'),
};

// ─── Helpers ───────────────────────────────────────────────────────────────
function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

function showToast(msg, duration = 3200) {
  const t = document.createElement('div');
  t.className = 'toast';
  t.textContent = msg;
  el.toastContainer.appendChild(t);
  requestAnimationFrame(() => t.classList.add('show'));
  setTimeout(() => {
    t.classList.remove('show');
    setTimeout(() => t.remove(), 220);
  }, duration);
}

// ─── Set Joint Angle (Core Mutation) ───────────────────────────────────────
function setAngle(key, angleDeg) {
  if (state.frozen) return;
  const cfg = state.settings[key];
  const jDef = JOINTS.find(j => j.key === key);
  const minDeg = cfg.min ?? jDef.min;
  const maxDeg = cfg.max ?? jDef.max;

  let val = clamp(angleDeg, minDeg, maxDeg);
  if (cfg.invert) val = minDeg + maxDeg - val; // axis inversion

  state.angles[key] = val;
  updateBarUI(key, val);
  updateArmSvg();
  scheduleTransmit();
}

function setAngleDirect(key, angleDeg, deadbandDeg = 0) {
  if (state.frozen) return false;
  const cfg = state.settings[key];
  const jDef = JOINTS.find(j => j.key === key);
  const minDeg = cfg.min ?? jDef.min;
  const maxDeg = cfg.max ?? jDef.max;

  let val = clamp(angleDeg, minDeg, maxDeg);
  if (cfg.invert) val = minDeg + maxDeg - val;

  const prev = state.angles[key];
  if (deadbandDeg > 0 && (val === prev || (Math.abs(val - prev) < deadbandDeg && val !== minDeg && val !== maxDeg))) {
    return false;
  }

  state.angles[key] = val;
  updateBarUI(key, val);
  return true;
}

// ─── Bar UI Update (Instant, Smooth, 60fps) ────────────────────────────────
function updateBarUI(key, angleDeg) {
  const jDef = JOINTS.find(j => j.key === key);
  const cfg = state.settings[key];
  const minD = cfg.min ?? jDef.min;
  const maxD = cfg.max ?? jDef.max;
  const pct = clamp(((angleDeg - minD) / (maxD - minD)) * 100, 0, 100);

  const fill = $(`barFill_${key}`);
  const val = $(`barVal_${key}`);
  if (fill) fill.style.width = pct.toFixed(2) + '%';
  if (val) val.textContent = angleDeg.toFixed(2);
}

function updateAllBars() {
  for (const j of JOINTS) updateBarUI(j.key, state.angles[j.key]);
}

// ─── SVG Arm Articulation ──────────────────────────────────────────────────
function updateArmSvg() {
  const { base, shoulder, elbow, claw, gripper } = state.angles;

  // Base: lateral tick shift
  const baseShift = ((base - 90) / 90) * 30;
  if (el.svgBaseTick) {
    el.svgBaseTick.setAttribute('x1', 130 + baseShift);
    el.svgBaseTick.setAttribute('x2', 130 + baseShift);
  }

  // Shoulder rotation
  const shoulderRot = ((shoulder - 90) / 90) * 26;
  if (el.svgShoulderGroup) {
    el.svgShoulderGroup.setAttribute('transform', `rotate(${shoulderRot}, 130, 328)`);
  }

  // Elbow rotation
  const elbowRot = ((elbow - 90) / 90) * 36;
  if (el.svgElbowGroup) {
    el.svgElbowGroup.setAttribute('transform', `rotate(${elbowRot}, 130, 214)`);
  }

  // Claw pitch (up/down) — min 60, max 160
  const clawRot = ((claw - 110) / 50) * 24; // 110 = midpoint of 60–160
  if (el.svgClawGroup) {
    el.svgClawGroup.setAttribute('transform', `rotate(${clawRot}, 130, 112)`);
  }

  // Gripper jaw spread (pinch) — min 20, max 135
  const jawSpread = (((gripper - 20) / 115) * 26) + 2; // 2 to 28 degrees
  if (el.svgLeftJaw) el.svgLeftJaw.setAttribute('transform', `rotate(${-jawSpread}, 120, 86)`);
  if (el.svgRightJaw) el.svgRightJaw.setAttribute('transform', `rotate(${jawSpread}, 140, 86)`);

  // Forward Kinematics readout
  const t1 = -Math.PI / 2 + ((shoulder - 90) * Math.PI) / 180;
  const t2 = t1 + ((elbow - 90) * Math.PI) / 180;
  const fkX = (10 * Math.cos(t1) + 10 * Math.cos(t2)).toFixed(1);
  const fkY = (-(10 * Math.sin(t1) + 10 * Math.sin(t2))).toFixed(1);
  if (el.fkCoordsText) el.fkCoordsText.textContent = `FK: (${fkX}, ${fkY} cm)`;

  updatePacketPreview();
}

// ─── Packet Preview ────────────────────────────────────────────────────────
function updatePacketPreview() {
  const csv = JOINTS.map(j => Math.round(state.angles[j.key])).join(',');
  if (el.livePacketPreview) el.livePacketPreview.textContent = `TX: ${csv}`;
  if (el.txPacketPreview) el.txPacketPreview.textContent = csv;
}

// ─── Continuous Real-Time Transmit to ESP32 (Zero Lag while Dragging) ──────
let transmitPending = false;
let lastTransmitTime = 0;
const MIN_TRANSMIT_INTERVAL_MS = 25; // Stream at up to 40 Hz to ESP32

function scheduleTransmit(force = false) {
  if (force) {
    clearTimeout(state.sendDebounceTimeout);
    transmitPending = false;
    transmitNow();
    return;
  }

  const now = performance.now();
  const elapsed = now - lastTransmitTime;

  if (elapsed >= MIN_TRANSMIT_INTERVAL_MS && !state.inFlight) {
    clearTimeout(state.sendDebounceTimeout);
    transmitPending = false;
    transmitNow();
  } else if (!transmitPending) {
    transmitPending = true;
    const delay = Math.max(5, MIN_TRANSMIT_INTERVAL_MS - elapsed);
    state.sendDebounceTimeout = setTimeout(() => {
      transmitPending = false;
      transmitNow();
    }, delay);
  }
}

async function transmitNow() {
  if (!state.isConnected || state.frozen || state.inFlight) return;

  const currentAngles = JOINTS.map(j => state.angles[j.key]);
  if (state.lastSentAngles &&
    currentAngles.every((v, i) => Math.abs(v - state.lastSentAngles[i]) < 0.2)) {
    return;
  }

  state.inFlight = true;
  lastTransmitTime = performance.now();
  const t0 = lastTransmitTime;

  let query = `speed=${state.maxSpeed}&accel=${state.accelAmount}&useAccel=${state.useAccel ? '1' : '0'}`;
  for (const j of JOINTS) {
    query += `&a${j.esp32Index}=${state.angles[j.key].toFixed(1)}`;
  }

  try {
    const ctrl = new AbortController();
    const timeout = setTimeout(() => ctrl.abort(), 350);
    const res = await fetch(`http://${state.espIp}/set?${query}`, { mode: 'cors', signal: ctrl.signal });
    clearTimeout(timeout);
    const latency = Math.round(performance.now() - t0);
    if (el.latencyVal) el.latencyVal.textContent = `LATENCY: ${latency}ms`;
    state.txCount++;
    if (el.txCountText) el.txCountText.textContent = `TX: ${state.txCount}`;
    state.lastSentAngles = currentAngles.slice();
  } catch {
    // network retry on next frame
  } finally {
    state.inFlight = false;
    // If mouse moved while fetch was in flight, transmit newest angle immediately!
    if (transmitPending) {
      transmitPending = false;
      scheduleTransmit();
    }
  }
}

// ─── Wi-Fi Connection ──────────────────────────────────────────────────────
el.btnConnectWifi.addEventListener('click', async () => {
  if (state.isConnected) {
    state.isConnected = false;
    el.btnConnectWifi.textContent = 'CONNECT';
    el.btnConnectWifi.style.cssText = '';
    el.espStatusText.textContent = 'ESP32: DISCONNECTED';
    showToast('DISCONNECTED FROM ESP32.');
    return;
  }

  const ip = el.wifiIpInput.value.trim();
  if (!ip) { showToast('ENTER A VALID ESP32 IP ADDRESS.'); return; }

  el.btnConnectWifi.textContent = 'CONNECTING...';
  el.btnConnectWifi.disabled = true;

  try {
    const t0 = performance.now();
    const res = await fetch(`http://${ip}/info`, { mode: 'cors' });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const data = await res.json();

    state.espIp = ip;
    state.isConnected = true;

    if (data?.names && data.min && data.max) {
      data.names.forEach((name, i) => {
        const j = JOINTS[i];
        if (j) {
          state.settings[j.key].min = data.min[i];
          state.settings[j.key].max = data.max[i];
        }
      });
      buildSettingsModal();
    }

    const latency = Math.round(performance.now() - t0);
    el.latencyVal.textContent = `LATENCY: ${latency}ms`;
    el.btnConnectWifi.textContent = 'DISCONNECT';
    el.btnConnectWifi.style.background = '#166534';
    el.btnConnectWifi.style.color = '#fff';
    el.btnConnectWifi.disabled = false;
    el.espStatusText.textContent = `ESP32: CONNECTED (${ip})`;
    showToast(`CONNECTED TO ESP32 AT ${ip}.`);
  } catch {
    el.btnConnectWifi.textContent = 'CONNECT';
    el.btnConnectWifi.disabled = false;
    el.espStatusText.textContent = 'ESP32: CONNECTION FAILED';
    showToast(`ESP32 UNREACHABLE AT ${ip}. CHECK WI-FI.`);
  }
});

// ─── Freeze / E-Stop ───────────────────────────────────────────────────────
el.btnEstop.addEventListener('click', async () => {
  state.frozen = !state.frozen;
  if (state.frozen) {
    el.btnEstop.classList.add('active-danger');
    el.btnEstop.textContent = 'FROZEN (RESUME)';
    stopPlayback();
    showToast('ARM MOTION FROZEN.');
    if (state.isConnected) {
      try { await fetch(`http://${state.espIp}/kill`, { mode: 'cors' }); } catch { }
    }
  } else {
    el.btnEstop.classList.remove('active-danger');
    el.btnEstop.textContent = 'FREEZE';
    showToast('ARM MOTION RESUMED.');
    if (state.isConnected) {
      try { await fetch(`http://${state.espIp}/enable`, { mode: 'cors' }); } catch { }
    }
  }
});

// ─── Home / Enable ─────────────────────────────────────────────────────────
function homeAllServos() {
  for (const j of JOINTS) {
    state.angles[j.key] = j.home;
    updateBarUI(j.key, j.home);
  }
  updateArmSvg();
  scheduleTransmit(true);
  showToast('ALL JOINTS RESET TO 90° (HOME).');
}

el.btnHome.addEventListener('click', () => {
  homeAllServos();
});

el.btnEnableServos.addEventListener('click', async () => {
  state.frozen = false;
  el.btnEstop.classList.remove('active-danger');
  el.btnEstop.textContent = 'FREEZE';
  if (state.isConnected) {
    try { await fetch(`http://${state.espIp}/enable`, { mode: 'cors' }); } catch { }
  }
  showToast('SERVOS ENABLED — POWER RESTORED.');
});

// ─── Interactive Block Bars (Instant, Smooth Tracking) ─────────────────────
function setupBlockBars() {
  for (const j of JOINTS) {
    const track = $(`barTrack_${j.key}`);
    if (!track) continue;

    let dragging = false;

    const applyX = (clientX) => {
      if (state.frozen) return;
      const rect = track.getBoundingClientRect();
      const ratio = clamp((clientX - rect.left) / rect.width, 0, 1);
      const cfg = state.settings[j.key];
      const minD = cfg.min;
      const maxD = cfg.max;
      const midD = (minD + maxD) / 2;
      const rawAngle = minD + ratio * (maxD - minD);
      const scaled = midD + (rawAngle - midD) * cfg.sensitivity;
      setAngle(j.key, clamp(scaled, minD, maxD));
    };

    track.addEventListener('mousedown', e => {
      dragging = true;
      applyX(e.clientX);
    });
    window.addEventListener('mousemove', e => {
      if (dragging) applyX(e.clientX);
    });
    window.addEventListener('mouseup', () => {
      if (dragging) {
        dragging = false;
        scheduleTransmit(true);
      }
    });

    track.addEventListener('touchstart', e => {
      dragging = true;
      applyX(e.touches[0].clientX);
    }, { passive: true });
    track.addEventListener('touchmove', e => {
      if (dragging) applyX(e.touches[0].clientX);
    }, { passive: true });
    track.addEventListener('touchend', () => {
      if (dragging) {
        dragging = false;
        scheduleTransmit(true);
      }
    });
  }
}

// ─── Axis Invert Checkboxes ────────────────────────────────────────────────
function setupInvertCheckboxes() {
  for (const j of JOINTS) {
    const cb = $(`invert_${j.key}`);
    if (!cb) continue;
    cb.addEventListener('change', e => {
      state.settings[j.key].invert = e.target.checked;
      const modalCb = $(`setting_invert_${j.key}`);
      if (modalCb) modalCb.checked = e.target.checked;
    });
  }
}

// ─── Mini Draggable Bars ───────────────────────────────────────────────────
function setupMiniBar(trackEl, fillEl, valEl, min, max, initial, unit, onChange) {
  if (!trackEl) return;
  let dragging = false;

  const setValue = (v) => {
    const pct = ((v - min) / (max - min)) * 100;
    if (fillEl) fillEl.style.width = pct.toFixed(1) + '%';
    const textEl = trackEl.querySelector('.mini-text');
    if (textEl) textEl.textContent = `${v} ${unit}`;
    if (valEl) valEl.textContent = `${v} ${unit}`;
    onChange(v);
  };

  const applyX = (clientX) => {
    const rect = trackEl.getBoundingClientRect();
    const ratio = clamp((clientX - rect.left) / rect.width, 0, 1);
    const v = Math.round(min + ratio * (max - min));
    setValue(v);
  };

  trackEl.addEventListener('mousedown', e => { dragging = true; applyX(e.clientX); });
  window.addEventListener('mousemove', e => { if (dragging) applyX(e.clientX); });
  window.addEventListener('mouseup', () => { dragging = false; });

  setValue(initial);
}

// ─── Save / Play / Stop / Export / Import / Reset ──────────────────────────
el.btnSavePose.addEventListener('click', () => {
  const pose = {};
  for (const j of JOINTS) pose[j.key] = parseFloat(state.angles[j.key].toFixed(2));
  state.savedPositions.push(pose);
  el.savedCountBadge.textContent = state.savedPositions.length;
  showToast(`POSITION #${state.savedPositions.length} SAVED.`);
});

function stopPlayback() {
  if (state.playbackTimer) { clearInterval(state.playbackTimer); state.playbackTimer = null; }
  state.isPlaying = false;
  el.playPosesText.textContent = 'PLAY MOVEMENTS';
  el.btnPlayPoses.classList.remove('active-live');
}

el.btnPlayPoses.addEventListener('click', () => {
  if (state.isPlaying) { stopPlayback(); showToast('PLAYBACK PAUSED.'); return; }
  if (state.savedPositions.length === 0) { showToast('NO SAVED POSITIONS — SAVE AT LEAST ONE FIRST.'); return; }

  state.isPlaying = true;
  state.playbackIndex = 0;
  el.playPosesText.textContent = 'PLAYING...';
  el.btnPlayPoses.classList.add('active-live');

  const step = () => {
    const pose = state.savedPositions[state.playbackIndex];
    for (const j of JOINTS) {
      state.angles[j.key] = pose[j.key] ?? j.home;
      updateBarUI(j.key, state.angles[j.key]);
    }
    updateArmSvg();
    scheduleTransmit(true);
    state.playbackIndex = (state.playbackIndex + 1) % state.savedPositions.length;
  };

  step();
  state.playbackTimer = setInterval(step, state.stepDurationMs);
  showToast(`PLAYING ${state.savedPositions.length} POSITIONS.`);
});

el.btnStopPoses.addEventListener('click', () => { stopPlayback(); showToast('MOVEMENT STOPPED.'); });

el.btnExportPoses.addEventListener('click', () => {
  if (state.savedPositions.length === 0) { showToast('NOTHING TO EXPORT — SAVE POSITIONS FIRST.'); return; }
  const blob = new Blob([JSON.stringify(state.savedPositions, null, 2)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url; a.download = 'telearm-positions.json'; a.click();
  URL.revokeObjectURL(url);
  showToast(`EXPORTED ${state.savedPositions.length} POSITIONS TO JSON.`);
});

el.btnImportPoses.addEventListener('click', () => el.importFileInput.click());
el.importFileInput.addEventListener('change', (e) => {
  const file = e.target.files?.[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = () => {
    try {
      const parsed = JSON.parse(reader.result);
      if (Array.isArray(parsed) && parsed.length > 0) {
        state.savedPositions = parsed;
        el.savedCountBadge.textContent = parsed.length;
        showToast(`IMPORTED ${parsed.length} POSITIONS FROM JSON.`);
      } else { showToast('INVALID OR EMPTY JSON FILE.'); }
    } catch { showToast('COULD NOT PARSE JSON FILE.'); }
  };
  reader.readAsText(file);
  e.target.value = '';
});

el.btnResetAll.addEventListener('click', () => {
  stopPlayback();
  state.savedPositions = [];
  el.savedCountBadge.textContent = '0';
  for (const j of JOINTS) {
    state.angles[j.key] = j.home;
    updateBarUI(j.key, j.home);
  }
  updateArmSvg();
  scheduleTransmit(true);
  showToast('ALL POSITIONS RESET TO 90° — SEQUENCE CLEARED.');
});

// ─── Settings Modal ────────────────────────────────────────────────────────
function buildSettingsModal() {
  const container = el.settingsRows;
  if (!container) return;
  container.innerHTML = '';

  for (const j of JOINTS) {
    const cfg = state.settings[j.key];
    const minD = cfg.min;
    const maxD = cfg.max;

    const row = document.createElement('div');
    row.className = 'servo-setting-row';
    row.innerHTML = `
      <div class="servo-setting-name">${j.label}</div>
      <div class="servo-controls">
        <div class="servo-ctrl-group">
          <span class="servo-ctrl-label">SENSITIVITY</span>
          <div class="sens-track" id="settingSens_${j.key}" title="Drag: 0.25×–4.0×">
            <div class="sens-fill" id="settingSensFill_${j.key}" style="width:${((cfg.sensitivity - 0.25) / 3.75) * 100}%"></div>
            <span class="sens-text" id="settingSensText_${j.key}">${cfg.sensitivity.toFixed(2)}×</span>
          </div>
        </div>
        <div class="servo-ctrl-group">
          <span class="servo-ctrl-label">MIN DEG</span>
          <input type="number" class="servo-ctrl-input" id="settingMin_${j.key}" value="${minD}" min="0" max="180">
        </div>
        <div class="servo-ctrl-group">
          <span class="servo-ctrl-label">MAX DEG</span>
          <input type="number" class="servo-ctrl-input" id="settingMax_${j.key}" value="${maxD}" min="0" max="180">
        </div>
        <div class="servo-invert-wrap">
          <span class="servo-invert-label">INVERT</span>
          <input type="checkbox" class="inv-cb" id="setting_invert_${j.key}" ${cfg.invert ? 'checked' : ''}>
        </div>
      </div>`;
    container.appendChild(row);

    const sensTrack = row.querySelector(`#settingSens_${j.key}`);
    const sensFillEl = row.querySelector(`#settingSensFill_${j.key}`);
    const sensTextEl = row.querySelector(`#settingSensText_${j.key}`);
    let sensDragging = false;

    const applySens = (clientX) => {
      const rect = sensTrack.getBoundingClientRect();
      const ratio = clamp((clientX - rect.left) / rect.width, 0, 1);
      const val = parseFloat((0.25 + ratio * 3.75).toFixed(2));
      cfg.sensitivity = val;
      sensFillEl.style.width = `${ratio * 100}%`;
      sensTextEl.textContent = `${val.toFixed(2)}×`;
    };

    sensTrack.addEventListener('mousedown', e => { sensDragging = true; applySens(e.clientX); });
    window.addEventListener('mousemove', e => { if (sensDragging) applySens(e.clientX); });
    window.addEventListener('mouseup', () => { sensDragging = false; });

    row.querySelector(`#settingMin_${j.key}`).addEventListener('change', e => {
      const v = clamp(parseInt(e.target.value, 10) || 0, 0, 180);
      cfg.min = v;
      e.target.value = v;
    });
    row.querySelector(`#settingMax_${j.key}`).addEventListener('change', e => {
      const v = clamp(parseInt(e.target.value, 10) || 180, 0, 180);
      cfg.max = v;
      e.target.value = v;
    });

    row.querySelector(`#setting_invert_${j.key}`).addEventListener('change', e => {
      cfg.invert = e.target.checked;
      const quickCb = $(`invert_${j.key}`);
      if (quickCb) quickCb.checked = e.target.checked;
    });
  }
}

el.btnSettings.addEventListener('click', () => { el.settingsModal.style.display = 'flex'; });
el.btnCloseSettings.addEventListener('click', () => { el.settingsModal.style.display = 'none'; });
el.settingsModal.addEventListener('click', e => { if (e.target === el.settingsModal) el.settingsModal.style.display = 'none'; });

// ─── Leader Lines Overlay ──────────────────────────────────────────────────
const JOINT_NODES = {
  base: 'jNode_base',
  shoulder: 'jNode_shoulder',
  elbow: 'jNode_elbow',
  claw: 'jNode_claw',
  gripper: 'jNode_gripper',
};

function drawLeaderLines() {
  const svg = el.leaderLinesSvg;
  if (!svg) return;
  const stageRect = el.centerStage?.getBoundingClientRect();
  if (!stageRect) return;

  let html = '';
  for (const key of BAR_DISPLAY_ORDER) {
    const nodeEl = $(JOINT_NODES[key]);
    const barEl = $(`barRow_${key}`);
    if (!nodeEl || !barEl) continue;

    const nRect = nodeEl.getBoundingClientRect();
    const bRect = barEl.getBoundingClientRect();

    const x1 = nRect.left + nRect.width / 2 - stageRect.left;
    const y1 = nRect.top + nRect.height / 2 - stageRect.top;
    const x2 = bRect.left - stageRect.left;
    const y2 = bRect.top + bRect.height / 2 - stageRect.top;

    const midX = Math.max(x1 + 16, Math.min(x2 - 16, x1 + (x2 - x1) * 0.45));
    html += `<polyline points="${x1.toFixed(1)},${y1.toFixed(1)} ${midX.toFixed(1)},${y1.toFixed(1)} ${(x2 - 6).toFixed(1)},${y2.toFixed(1)} ${x2.toFixed(1)},${y2.toFixed(1)}"
               fill="none" stroke="#121214" stroke-width="1.3"/>
             <circle cx="${x1.toFixed(1)}" cy="${y1.toFixed(1)}" r="3" fill="#121214"/>`;
  }
  svg.innerHTML = html;
}

function leaderLineLoop() {
  drawLeaderLines();
  if (typeof checkGlobalGamepad === 'function') checkGlobalGamepad();
  requestAnimationFrame(leaderLineLoop);
}

// ═══════════════════════════════════════════════════════════════════════════
// ONE EURO FILTER & MATH (Hand Tracking Smoothness)
// ═══════════════════════════════════════════════════════════════════════════
class LowPass {
  constructor() { this.s = null; this.raw = null; }
  filter(v, a) { this.s = (this.s === null) ? v : a * v + (1 - a) * this.s; this.raw = v; return this.s; }
}
class OneEuro {
  constructor(minCutoff, beta, dCutoff = 1.0) {
    this.minCutoff = minCutoff; this.beta = beta; this.dCutoff = dCutoff;
    this.x = new LowPass(); this.dx = new LowPass(); this.tPrev = null;
  }
  alpha(cutoff, dt) { const tau = 1 / (2 * Math.PI * cutoff); return 1 / (1 + tau / dt); }
  filter(v, t) {
    if (this.tPrev === null) { this.tPrev = t; this.x.filter(v, 1); this.dx.filter(0, 1); return v; }
    const dt = Math.max(t - this.tPrev, 1e-3); this.tPrev = t;
    const dv = (v - this.x.raw) / dt;
    const edv = this.dx.filter(dv, this.alpha(this.dCutoff, dt));
    const cutoff = this.minCutoff + this.beta * Math.abs(edv);
    return this.x.filter(v, this.alpha(cutoff, dt));
  }
}

const RAD = 180 / Math.PI;
const sub = (p, q) => ({ x: p.x - q.x, y: p.y - q.y, z: p.z - q.z });
const dot = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
const cross = (a, b) => ({ x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x });
const unit = a => { const n = Math.hypot(a.x, a.y, a.z) + 1e-9; return { x: a.x / n, y: a.y / n, z: a.z / n }; };
const dist3 = (a, b) => Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);

function bend(a, b) {
  const na = Math.hypot(a.x, a.y, a.z), nb = Math.hypot(b.x, b.y, b.z);
  return Math.acos(clamp(dot(a, b) / (na * nb + 1e-9), -1, 1)) * RAD;
}
function palmTwist(W) {
  const u = unit(sub(W[9], W[0]));
  const n = unit(cross(sub(W[5], W[0]), sub(W[17], W[0])));
  const c = { x: 0, y: 0, z: -1 };
  const k = dot(c, u);
  const e1 = unit({ x: c.x - k * u.x, y: c.y - k * u.y, z: c.z - k * u.z });
  const e2 = cross(u, e1);
  return Math.atan2(dot(n, e2), dot(n, e1)) * RAD;
}
let prevTwist = null;
function unwrapTwist(raw) {
  if (prevTwist === null) { prevTwist = raw; return raw; }
  let d = raw - prevTwist; d -= 360 * Math.round(d / 360);
  prevTwist += d; return prevTwist;
}
function tiltOf(lm, aspect) {
  return Math.atan2(-(lm[9].x - lm[0].x) * aspect, -(lm[9].y - lm[0].y)) * RAD;
}
function soft(d, dz) { const a = Math.abs(d) - dz; return a > 0 ? Math.sign(d) * a : 0; }

// ═══════════════════════════════════════════════════════════════════════════
// HAND TRACKING SUBSYSTEM
// ═══════════════════════════════════════════════════════════════════════════
const HT_CONFIG = {
  touchRatio: 0.12,
  startMargin: 0.95,
  minStartRatio: 0.24,
  steadyMs: 2000, // 2.0s steady hold
  handLostMs: 400,
};

const htSignals = [
  { id: 'tilt', hand: 'L', dz: 2.0, mc: 0.45, beta: 0.015, steady: 3 },
];

let htFilters = {};
function initHtFilters() {
  htFilters = {};
  htSignals.forEach(s => { htFilters[s.id] = new OneEuro(s.mc, s.beta); });
  ['pinchL', 'pinchR', 'clawDist', 'shoulderDist'].forEach(k => { htFilters[k] = new OneEuro(0.45, 0.35); });
}

function pinchClosing(filtVal, refVal, sens = 1.0, touchRatio = HT_CONFIG.touchRatio) {
  const span = Math.max(HT_CONFIG.startMargin * refVal - touchRatio, 0.05);
  const open = clamp((filtVal - touchRatio) / span, 0, 1);
  return clamp((1 - open) * sens, 0, 1);
}

function tipDropRatio(lm, aspect) {
  const d = (a, b) => Math.hypot((a.x - b.x) * aspect, a.y - b.y);
  return d(lm[8], lm[6]) / (d(lm[0], lm[9]) + 1e-9);
}

function applyClosePinch(key, filtVal, refVal, defMin, defMax, touchRatio = HT_CONFIG.touchRatio) {
  if (filtVal === undefined || refVal === undefined) return false;
  const cfg = state.settings[key];
  const lo = cfg.min ?? defMin, hi = cfg.max ?? defMax;
  return setAngleDirect(key, hi - pinchClosing(filtVal, refVal, cfg.sensitivity, touchRatio) * (hi - lo), 1.5);
}

let htLandmarker = null;
let htStream = null;
let htActive = false;
let htCalibrated = false;
let htRef = null;
let htFilt = {};
let htLastL = -1e9;
let htLastR = -1e9;
let htPresL = false;
let htPresR = false;
let htSteadyStart = 0;
let htSteadyRef = null;
let htSteadyProg = 0;
let htAnimFrame = null;
let htLastVideoTime = -1;

async function startHandTracking() {
  if (htActive) return;
  setMode('hand');

  initHtFilters();
  htCalibrated = false;
  htRef = null;
  htFilt = {};
  htSteadyProg = 0;
  prevTwist = null;

  if (el.htStateBadge) {
    el.htStateBadge.className = 'ht-hud-badge warn';
    el.htStateBadge.textContent = 'CAMERA: STARTING';
  }

  try {
    htStream = await navigator.mediaDevices.getUserMedia({
      video: { width: 640, height: 480, facingMode: 'user' },
      audio: false
    });
    el.htVideo.srcObject = htStream;
    await el.htVideo.play();
    el.htCanvas.width = el.htVideo.videoWidth || 640;
    el.htCanvas.height = el.htVideo.videoHeight || 480;
  } catch (err) {
    showToast(`CAMERA ERROR: ${err.message}`);
    stopHandTracking();
    return;
  }

  if (el.htStateBadge) {
    el.htStateBadge.textContent = 'LOADING AI MODEL...';
  }

  try {
    if (!htLandmarker) {
      const visionPkg = await import('https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.3');
      const { HandLandmarker, FilesetResolver } = visionPkg;
      const fs = await FilesetResolver.forVisionTasks('https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.3/wasm');
      htLandmarker = await HandLandmarker.createFromOptions(fs, {
        baseOptions: {
          modelAssetPath: 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task',
          delegate: 'GPU'
        },
        runningMode: 'VIDEO',
        numHands: 2,
        minHandDetectionConfidence: 0.6,
        minHandPresenceConfidence: 0.6,
        minTrackingConfidence: 0.6
      }).catch(async () => {
        return await HandLandmarker.createFromOptions(fs, {
          baseOptions: {
            modelAssetPath: 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task',
            delegate: 'CPU'
          },
          runningMode: 'VIDEO',
          numHands: 2,
          minHandDetectionConfidence: 0.6,
          minHandPresenceConfidence: 0.6,
          minTrackingConfidence: 0.6
        });
      });
    }
  } catch (err) {
    showToast(`AI MODEL ERROR: ${err.message}`);
    stopHandTracking();
    return;
  }

  htActive = true;
  if (el.htStateBadge) {
    el.htStateBadge.className = 'ht-hud-badge warn';
    el.htStateBadge.textContent = 'SHOW HANDS';
  }
  showToast('HAND TRACKING ACTIVE. HOLD HANDS STEADY TO CALIBRATE.');
  htAnimFrame = requestAnimationFrame(htLoop);
}

function stopHandTracking() {
  htActive = false;
  if (htAnimFrame) { cancelAnimationFrame(htAnimFrame); htAnimFrame = null; }
  if (htStream) {
    htStream.getTracks().forEach(t => t.stop());
    htStream = null;
  }
  if (el.htVideo) el.htVideo.srcObject = null;
  const ctx = el.htCanvas?.getContext('2d');
  if (ctx) ctx.clearRect(0, 0, el.htCanvas.width, el.htCanvas.height);
  setMode('manual');
}

function calibrateHandTracking(auto = false) {
  if (!htPresL || !htPresR) { showToast('BOTH HANDS REQUIRED FOR CALIBRATION.'); return; }
  if (htFilt.pinchL === undefined || htFilt.pinchL < HT_CONFIG.minStartRatio ||
    htFilt.pinchR === undefined || htFilt.pinchR < HT_CONFIG.minStartRatio) {
    showToast('SPREAD PINCH ON BOTH HANDS FIRST.');
    return;
  }

  htRef = { ...htFilt };
  htCalibrated = true;
  htSteadyRef = null;
  htSteadyProg = 0;
  if (el.htCalFill) el.htCalFill.style.width = '0%';
  showToast(auto ? 'AUTO-CALIBRATED! ARM TRACKING HANDS.' : 'CALIBRATED. TRACKING RUNNING.');
}

// ─── Direct On-Hand HUD Badge Helper ──────────────────────────────────────
function drawHudBadge(ctx, text, x, y, bg = '#18181b', stroke = 'rgba(255,255,255,0.3)', textColor = '#ffffff') {
  ctx.save();
  ctx.font = 'bold 9px "JetBrains Mono", monospace';
  const textWidth = ctx.measureText(text).width;
  const padX = 5;
  const h = 15;
  const w = textWidth + padX * 2;
  const rx = clamp(x - w / 2, 4, ctx.canvas.width - w - 4);
  const ry = clamp(y - h / 2, 4, ctx.canvas.height - h - 4);

  ctx.fillStyle = bg;
  ctx.strokeStyle = stroke;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.roundRect(rx, ry, w, h, 2.5);
  ctx.fill();
  ctx.stroke();

  ctx.fillStyle = textColor;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, rx + w / 2, ry + h / 2 + 0.5);
  ctx.restore();
}

function htDraw(ctx, L, R) {
  const w = el.htCanvas.width, h = el.htCanvas.height;
  ctx.clearRect(0, 0, w, h);

  // 1. Draw mirrored webcam directly onto canvas (zero coordinate mismatch)
  if (el.htVideo && el.htVideo.readyState >= 2) {
    ctx.save();
    ctx.translate(w, 0);
    ctx.scale(-1, 1);
    ctx.drawImage(el.htVideo, 0, 0, w, h);
    ctx.restore();
  }

  // 2. Subtle center divider guideline
  ctx.save();
  ctx.setLineDash([4, 6]);
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.2)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(w / 2, 0);
  ctx.lineTo(w / 2, h);
  ctx.stroke();
  ctx.restore();

  const mx = p => (1 - p.x) * w;
  const my = p => p.y * h;

  const drawJointDot = (pt, color, radius = 5.5) => {
    ctx.beginPath();
    ctx.arc(mx(pt), my(pt), radius, 0, 6.28);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.stroke();
  };

  const drawPinchOverlay = (lm, tipA, tipB, filtVal, label, strokeColor, touchRatio = HT_CONFIG.touchRatio) => {
    const touching = filtVal !== undefined && filtVal <= touchRatio * 1.3;
    ctx.save();
    ctx.strokeStyle = touching ? '#22c55e' : strokeColor;
    ctx.lineWidth = 2.5;
    if (!touching) ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(mx(lm[tipA]), my(lm[tipA]));
    ctx.lineTo(mx(lm[tipB]), my(lm[tipB]));
    ctx.stroke();
    ctx.restore();

    drawJointDot(lm[tipA], '#38bdf8', 5);
    drawJointDot(lm[tipB], '#38bdf8', 5);
    const midX = (mx(lm[tipA]) + mx(lm[tipB])) / 2;
    const midY = (my(lm[tipA]) + my(lm[tipB])) / 2;
    drawHudBadge(ctx, label, midX, midY - 18, '#18181b', touching ? '#22c55e' : '#38bdf8', '#e0f2fe');
  };

  // 3. Left hand overlay: tilt -> BASE, thumb(4)<->index base(5) -> GRIPPER, index tip(8) -> CLAW
  if (L) {
    const lm = L.lm;
    ctx.strokeStyle = '#facc15';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(mx(lm[0]), my(lm[0]));
    ctx.lineTo(mx(lm[9]), my(lm[9]));
    ctx.stroke();

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.7)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(mx(lm[1]), my(lm[1])); ctx.lineTo(mx(lm[2]), my(lm[2])); ctx.lineTo(mx(lm[3]), my(lm[3])); ctx.lineTo(mx(lm[4]), my(lm[4]));
    ctx.moveTo(mx(lm[5]), my(lm[5])); ctx.lineTo(mx(lm[6]), my(lm[6])); ctx.lineTo(mx(lm[7]), my(lm[7])); ctx.lineTo(mx(lm[8]), my(lm[8]));
    ctx.stroke();

    [0, 9, 17].forEach(i => {
      ctx.beginPath();
      ctx.arc(mx(lm[i]), my(lm[i]), 5, 0, 6.28);
      ctx.fillStyle = '#facc15';
      ctx.fill();
      ctx.strokeStyle = '#121214';
      ctx.lineWidth = 1.5;
      ctx.stroke();
    });

    drawHudBadge(ctx, `BASE: ${Math.round(state.angles.base)}°`, mx(lm[9]), my(lm[9]) - 20, '#18181b', '#facc15', '#fef08a');
    const gripPct = Math.round(((state.angles.gripper - 20) / 115) * 100);
    drawPinchOverlay(lm, 4, 5, htFilt.pinchL, `GRIPPER: ${gripPct}%`, '#38bdf8', 0.18);
    drawJointDot(lm[8], '#f472b6', 5.5); // TIP (Claw — top of left index finger)
    drawHudBadge(ctx, `CLAW: ${Math.round(state.angles.claw)}°`, mx(lm[8]) + 38, my(lm[8]) - 8, '#18181b', '#f472b6', '#fbcfe8');
  }

  // 4. Right hand overlay: thumb(4)<->PIP(6) -> ELBOW, top index TIP(8) -> SHOULDER
  if (R) {
    const lm = R.lm;
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.7)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(mx(lm[5]), my(lm[5])); ctx.lineTo(mx(lm[6]), my(lm[6])); ctx.lineTo(mx(lm[7]), my(lm[7])); ctx.lineTo(mx(lm[8]), my(lm[8]));
    ctx.moveTo(mx(lm[1]), my(lm[1])); ctx.lineTo(mx(lm[2]), my(lm[2])); ctx.lineTo(mx(lm[3]), my(lm[3])); ctx.lineTo(mx(lm[4]), my(lm[4]));
    ctx.stroke();

    drawPinchOverlay(lm, 4, 6, htFilt.pinchR, `ELBOW: ${Math.round(state.angles.elbow)}°`, '#fb923c', 0.18);
    drawJointDot(lm[8], '#4ade80', 6); // TIP (Shoulder — top of right index finger)
    drawHudBadge(ctx, `SHOULDER: ${Math.round(state.angles.shoulder)}°`, mx(lm[8]) + 46, my(lm[8]) - 8, '#18181b', '#4ade80', '#bbf7d0');
  }
}

function htLoop() {
  if (!htActive) return;
  htAnimFrame = requestAnimationFrame(htLoop);

  if (!htLandmarker || el.htVideo.readyState < 2) return;
  if (el.htVideo.currentTime === htLastVideoTime) return;
  htLastVideoTime = el.htVideo.currentTime;

  const nowMs = performance.now();
  const res = htLandmarker.detectForVideo(el.htVideo, nowMs);
  const aspect = el.htVideo.videoWidth / (el.htVideo.videoHeight || 1);
  const t = nowMs / 1000;

  const hands = (res.landmarks || []).map((lm, k) => {
    const cx = (lm[0].x + lm[5].x + lm[9].x + lm[13].x + lm[17].x) / 5;
    const W = (res.worldLandmarks && res.worldLandmarks[k])
      || lm.map(p => ({ x: p.x * el.htVideo.videoWidth, y: p.y * el.htVideo.videoHeight, z: p.z * el.htVideo.videoWidth }));
    return { lm, W, xm: 1 - cx };
  });

  let L = null, R = null;
  if (hands.length >= 2) {
    hands.sort((a, b) => a.xm - b.xm);
    L = hands[0]; R = hands[hands.length - 1];
  } else if (hands.length === 1) {
    if (hands[0].xm < 0.5) L = hands[0]; else R = hands[0];
  }

  if (L) {
    const W = L.W, lm = L.lm;
    htFilt.tilt = htFilters.tilt.filter(tiltOf(lm, aspect), t);
    htFilt.pinchL = htFilters.pinchL.filter(dist3(W[5], W[4]) / (dist3(W[0], W[9]) + 1e-9), t);
    htFilt.clawDist = htFilters.clawDist.filter(tipDropRatio(lm, aspect), t);
    htLastL = nowMs;
  }
  if (R) {
    const W = R.W, lm = R.lm;
    htFilt.shoulderDist = htFilters.shoulderDist.filter(tipDropRatio(lm, aspect), t);
    htFilt.pinchR = htFilters.pinchR.filter(dist3(W[6], W[4]) / (dist3(W[0], W[9]) + 1e-9), t);
    htLastR = nowMs;
  }

  htPresL = (nowMs - htLastL) <= HT_CONFIG.handLostMs;
  htPresR = (nowMs - htLastR) <= HT_CONFIG.handLostMs;

  const ctx = el.htCanvas.getContext('2d');
  htDraw(ctx, L, R);

  // Calibration check
  if (!htCalibrated) {
    if (!htPresL || !htPresR) {
      if (el.htStateBadge) {
        el.htStateBadge.className = 'ht-hud-badge warn';
        el.htStateBadge.textContent = (!htPresL && !htPresR) ? 'SHOW HANDS' : (!htPresL ? 'SHOW LEFT HAND' : 'SHOW RIGHT HAND');
      }
      htSteadyRef = null; htSteadyProg = 0;
    } else if (htFilt.pinchL === undefined || htFilt.pinchL < HT_CONFIG.minStartRatio ||
      htFilt.pinchR === undefined || htFilt.pinchR < HT_CONFIG.minStartRatio) {
      if (el.htStateBadge) {
        el.htStateBadge.className = 'ht-hud-badge warn';
        el.htStateBadge.textContent = 'SPREAD PINCH';
      }
      htSteadyRef = null; htSteadyProg = 0;
    } else {
      const keys = ['tilt', 'pinchL', 'clawDist', 'shoulderDist', 'pinchR'];
      const tol = k => (k === 'tilt' ? 4.0 : 0.06);
      if (!htSteadyRef || keys.some(k => htFilt[k] !== undefined && Math.abs(htFilt[k] - htSteadyRef[k]) > tol(k))) {
        htSteadyRef = { ...htFilt };
        htSteadyStart = nowMs;
      }
      htSteadyProg = clamp((nowMs - htSteadyStart) / HT_CONFIG.steadyMs, 0, 1);
      const remainingSec = Math.max(1, Math.ceil((1 - htSteadyProg) * (HT_CONFIG.steadyMs / 1000)));
      if (el.htStateBadge) {
        el.htStateBadge.className = 'ht-hud-badge warn';
        el.htStateBadge.textContent = `HOLD STEADY (${remainingSec}s)`;
      }
      if (htSteadyProg >= 1) {
        calibrateHandTracking(true);
      }
    }
    if (el.htCalFill) el.htCalFill.style.width = `${(htSteadyProg * 100).toFixed(1)}%`;
  } else {
    // ACTIVE TRACKING
    if (!htPresR && !htPresL) {
      if (el.htStateBadge) {
        el.htStateBadge.className = 'ht-hud-badge warn';
        el.htStateBadge.textContent = 'NO HANDS';
      }
    } else {
      if (el.htStateBadge) {
        el.htStateBadge.className = 'ht-hud-badge ok';
        el.htStateBadge.textContent = 'TRACKING LIVE';
      }
    }

    let moved = false;

    // Left hand: Base (±45° tilt -> 0°..180°), Gripper (thumb 4 <-> index base 5), Claw (tip 8 -> PIP 6)
    if (htPresL && htRef) {
      if (htFilt.tilt !== undefined && htRef.tilt !== undefined) {
        const dTilt = soft(htFilt.tilt - htRef.tilt, 2.0);
        if (setAngleDirect('base', 90 + dTilt * 2.0 * state.settings.base.sensitivity, 1.5)) moved = true;
      }
      if (applyClosePinch('gripper', htFilt.pinchL, htRef.pinchL, 20, 135, 0.18)) moved = true;
      if (applyClosePinch('claw', htFilt.clawDist, htRef.clawDist, 60, 160)) moved = true;
    }

    // Right hand: Shoulder (tip 8 -> PIP 6), Elbow (thumb 4 <-> PIP 6)
    if (htPresR && htRef) {
      if (applyClosePinch('shoulder', htFilt.shoulderDist, htRef.shoulderDist, 0, 180)) moved = true;
      if (applyClosePinch('elbow', htFilt.pinchR, htRef.pinchR, 0, 180, 0.18)) moved = true;
    }

    if (moved) {
      updateArmSvg();
      scheduleTransmit();
    }
  }
}

el.btnHtCalibrate.addEventListener('click', () => calibrateHandTracking(false));
el.btnHtClose.addEventListener('click', () => stopHandTracking());

// ═══════════════════════════════════════════════════════════════════════════
// REFINED MOUSE TRACKING SUBSYSTEM (Butter-smooth, zero sluggishness)
// ═══════════════════════════════════════════════════════════════════════════
const mouseState = {
  active: false,
  rawTarget: { base: 90, shoulder: 90, elbow: 90, claw: 110, gripper: 77.5 },
  smoothed: { base: 90, shoulder: 90, elbow: 90, claw: 110, gripper: 77.5 },
  animFrame: null,
};

function startMouseTracking() {
  if (mouseState.active) return;
  setMode('mouse');
  mouseState.active = true;

  // Initialize targets with current values
  for (const j of JOINTS) {
    mouseState.rawTarget[j.key] = state.angles[j.key];
    mouseState.smoothed[j.key] = state.angles[j.key];
  }

  showToast('MOUSE TRACKING ACTIVE. MOVE IN STAGE, SCROLL FOR ELBOW, CLICK FOR PINCH.');
  mouseLoop();
}

function stopMouseTracking() {
  mouseState.active = false;
  if (mouseState.animFrame) { cancelAnimationFrame(mouseState.animFrame); mouseState.animFrame = null; }
  setMode('manual');
}

function mouseLoop() {
  if (!mouseState.active) return;
  mouseState.animFrame = requestAnimationFrame(mouseLoop);

  // Responsive lerp smoothing factor (0.28 = fast, fluid, zero jitter)
  const alpha = 0.28;
  let changed = false;

  for (const key of ['base', 'shoulder', 'elbow', 'claw', 'gripper']) {
    const cur = mouseState.smoothed[key];
    const tgt = mouseState.rawTarget[key];
    const nxt = cur + (tgt - cur) * alpha;
    if (Math.abs(nxt - cur) > 0.05) changed = true;
    mouseState.smoothed[key] = nxt;
    setAngleDirect(key, nxt);
  }

  if (changed) {
    updateArmSvg();
    scheduleTransmit();
  }
}

// Mouse events inside the stage
el.centerStage.addEventListener('mousemove', e => {
  if (!mouseState.active) return;
  const rect = el.centerStage.getBoundingClientRect();
  const relX = clamp((e.clientX - rect.left) / rect.width, 0, 1);
  const relY = clamp((e.clientY - rect.top) / rect.height, 0, 1);

  // Update reticle position
  if (el.mouseReticle) {
    el.mouseReticle.style.left = `${e.clientX - rect.left}px`;
    el.mouseReticle.style.top = `${e.clientY - rect.top}px`;
  }

  // X maps to Base (0 to 180 deg)
  mouseState.rawTarget.base = relX * 180;

  // Y maps to Shoulder (180 deg top -> 0 deg bottom)
  mouseState.rawTarget.shoulder = (1 - relY) * 180;
});

el.centerStage.addEventListener('wheel', e => {
  if (!mouseState.active) return;
  e.preventDefault();
  const delta = Math.sign(e.deltaY) * 6;

  if (e.shiftKey) {
    // Shift+Wheel maps to Claw pitch (60–160)
    mouseState.rawTarget.claw = clamp(mouseState.rawTarget.claw - delta, 60, 160);
  } else {
    // Wheel maps to Elbow (0–180)
    mouseState.rawTarget.elbow = clamp(mouseState.rawTarget.elbow - delta, 0, 180);
  }
}, { passive: false });

el.centerStage.addEventListener('mousedown', e => {
  if (!mouseState.active) return;
  // Left click pinches gripper shut (135 max)
  if (e.button === 0) {
    mouseState.rawTarget.gripper = 135;
  }
});

el.centerStage.addEventListener('mouseup', e => {
  if (!mouseState.active) return;
  // Release opens gripper (20 min)
  if (e.button === 0) {
    mouseState.rawTarget.gripper = 20;
  }
});

// ═══════════════════════════════════════════════════════════════════════════
// GAMEPAD / CONTROLLER SUBSYSTEM (Ant Esports & Standard Gamepads)
// ═══════════════════════════════════════════════════════════════════════════
const padState = {
  active: false,
  connected: false,
  gamepadIndex: null,
  animFrame: null,
  detectedName: '',
  prevHomePressed: false,
};

function checkGlobalGamepad() {
  const gamepads = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter(Boolean) : [];
  for (const gp of gamepads) {
    if (gp && gp.connected) {
      const anyBtn = gp.buttons && gp.buttons.some(b => b.pressed || b.value > 0.15);
      const anyAxis = gp.axes && gp.axes.some(a => Math.abs(a) > 0.25);
      if ((anyBtn || anyAxis) && state.mode !== 'gamepad') {
        startGamepadMode();
        return;
      }
    }
  }
}

function getActiveGamepad() {
  const gamepads = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter(Boolean) : [];
  if (!gamepads.length) return null;

  // 1. Any controller currently has an active button pressed or stick moved?
  for (const gp of gamepads) {
    if (gp && gp.connected) {
      const anyBtn = gp.buttons && gp.buttons.some(b => b.pressed || b.value > 0.15);
      const anyAxis = gp.axes && gp.axes.some(a => Math.abs(a) > 0.15);
      if (anyBtn || anyAxis) {
        padState.gamepadIndex = gp.index;
        return gp;
      }
    }
  }

  // 2. Previously selected gamepad if still connected
  if (padState.gamepadIndex !== null) {
    const cached = gamepads.find(gp => gp.index === padState.gamepadIndex && gp.connected);
    if (cached) return cached;
  }

  // 3. Fallback to first connected gamepad
  const first = gamepads.find(gp => gp.connected);
  if (first) {
    padState.gamepadIndex = first.index;
    return first;
  }

  return null;
}

window.addEventListener('gamepadconnected', (e) => {
  padState.connected = true;
  padState.gamepadIndex = e.gamepad.index;
  padState.detectedName = e.gamepad.id || 'ANT ESPORTS GAMEPAD';
  if (el.padStatusDot) el.padStatusDot.classList.add('connected');
  if (el.padStatusText) el.padStatusText.textContent = `CONNECTED: ${padState.detectedName.slice(0, 24).toUpperCase()}`;
  showToast(`CONTROLLER CONNECTED: ${padState.detectedName.slice(0, 22)}`);
  if (state.mode !== 'gamepad') {
    startGamepadMode();
  }
});

window.addEventListener('gamepaddisconnected', (e) => {
  if (padState.gamepadIndex === e.gamepad.index) {
    padState.connected = false;
    padState.gamepadIndex = null;
    padState.detectedName = '';
    if (el.padStatusDot) el.padStatusDot.classList.remove('connected');
    if (el.padStatusText) el.padStatusText.textContent = 'PRESS ANY BUTTON ON CONTROLLER';
    if (el.padRawInputs) el.padRawInputs.textContent = 'INPUT: DISCONNECTED';
    if (el.padModeInfo) el.padModeInfo.textContent = 'USB / BLUETOOTH UNPLUGGED';
    showToast('CONTROLLER DISCONNECTED.');
  }
});

function startGamepadMode() {
  if (state.mode !== 'gamepad') setMode('gamepad');
  padState.active = true;

  if (el.padSensVal) el.padSensVal.textContent = `${state.padSensitivity.toFixed(2)}×`;

  const gp = getActiveGamepad();
  if (gp) {
    padState.connected = true;
    padState.detectedName = gp.id || 'ANT ESPORTS GAMEPAD';
    if (el.padStatusDot) el.padStatusDot.classList.add('connected');
    if (el.padStatusText) el.padStatusText.textContent = `CONNECTED: ${padState.detectedName.slice(0, 24).toUpperCase()}`;
    showToast(`CONTROLLER READY: ${padState.detectedName.slice(0, 22)}`);
  } else {
    if (el.padStatusDot) el.padStatusDot.classList.remove('connected');
    if (el.padStatusText) el.padStatusText.textContent = 'PRESS ANY BUTTON ON CONTROLLER';
    showToast('CONTROLLER MODE ACTIVE. CLICK WEBPAGE & PRESS ANY CONTROLLER BUTTON.');
  }

  if (!padState.animFrame) padLoop();
}

function stopGamepadMode() {
  padState.active = false;
  if (padState.animFrame) {
    cancelAnimationFrame(padState.animFrame);
    padState.animFrame = null;
  }
  // Reset all SVG active classes
  document.querySelectorAll('.pad-elem.pad-active').forEach(e => e.classList.remove('pad-active'));
  document.querySelectorAll('.pad-text.pad-text-active').forEach(e => e.classList.remove('pad-text-active'));
  document.querySelectorAll('.pad-text-mini.pad-text-active').forEach(e => e.classList.remove('pad-text-active'));
  document.querySelectorAll('.pad-guide-item.guide-active').forEach(e => e.classList.remove('guide-active'));
  if (el.padRawInputs) el.padRawInputs.textContent = 'INPUT: IDLE (WAITING)';
  if (el.padModeInfo) el.padModeInfo.textContent = 'MODE: DISCONNECTED';
  setMode('manual');
}

// Global window exposure for robust click/hotkey binding
window.startGamepadMode = startGamepadMode;
window.stopGamepadMode = stopGamepadMode;
window.toggleGamepadMode = () => {
  if (state.mode === 'gamepad') stopGamepadMode();
  else startGamepadMode();
};

// Cached SVG Pad Element References
const padSvgMap = {
  btnA: $('pad_btn_a'),
  txtA: $('pad_txt_a'),
  btnB: $('pad_btn_b'),
  txtB: $('pad_txt_b'),
  btnX: $('pad_btn_x'),
  txtX: $('pad_txt_x'),
  btnY: $('pad_btn_y'),
  txtY: $('pad_txt_y'),
  btnL1: $('pad_btn_l1'),
  txtL1: $('pad_txt_l1'),
  btnR1: $('pad_btn_r1'),
  txtR1: $('pad_txt_r1'),
  btnL2: $('pad_btn_l2'),
  btnR2: $('pad_btn_r2'),
  stickL: $('pad_stick_l'),
  stickR: $('pad_stick_r'),
  dpadUp: $('pad_dpad_up'),
  dpadDown: $('pad_dpad_down'),
  dpadLeft: $('pad_dpad_left'),
  dpadRight: $('pad_dpad_right'),
  btnSelect: $('pad_btn_select'),
  btnStart: $('pad_btn_start'),

  guideShoulder: $('guide_shoulder'),
  guideElbow: $('guide_elbow'),
  guideClaw: $('guide_claw'),
  guideGripClose: $('guide_grip_close'),
  guideGripOpen: $('guide_grip_open'),
  guideBase: $('guide_base'),
  guideHome: $('guide_home'),
  guideSens: $('guide_sens'),
};

function padLoop() {
  if (!padState.active) return;
  padState.animFrame = requestAnimationFrame(padLoop);

  const gp = getActiveGamepad();
  if (!gp) {
    if (el.padStatusDot) el.padStatusDot.classList.remove('connected');
    if (el.padStatusText) el.padStatusText.textContent = 'CLICK TAB & PRESS ANY BUTTON TO WAKE UP';
    if (el.padRawInputs) el.padRawInputs.textContent = 'INPUT: WAITING FOR BUTTON PRESS...';
    if (el.padModeInfo) el.padModeInfo.textContent = 'NO ACTIVE GAMEPAD DETECTED';
    return;
  }

  // Active gamepad detected
  if (!padState.connected || padState.detectedName !== gp.id) {
    padState.connected = true;
    padState.detectedName = gp.id || 'ANT ESPORTS GAMEPAD';
    if (el.padStatusDot) el.padStatusDot.classList.add('connected');
    if (el.padStatusText) el.padStatusText.textContent = `CONNECTED: ${padState.detectedName.slice(0, 24).toUpperCase()}`;
  }

  const isStandard = gp.mapping === 'standard';
  const buttons = gp.buttons || [];
  const axes = gp.axes || [];

  const isPressed = (idx) => buttons[idx] ? (buttons[idx].pressed || buttons[idx].value > 0.15) : false;
  const getVal = (idx) => buttons[idx] ? buttons[idx].value : 0;

  // Support both Standard XInput and DirectInput mappings (Ant Esports PC mode)
  // Standard XInput: 0=A, 1=B, 2=X, 3=Y, 4=L1, 5=R1, 6=L2, 7=R2
  // DirectInput:     0=X, 1=A, 2=B, 3=Y, 4=L1, 5=R1, 6=L2, 7=R2
  const btnA = isStandard ? isPressed(0) : isPressed(1);
  const btnB = isStandard ? isPressed(1) : isPressed(2);
  const btnX = isStandard ? isPressed(2) : isPressed(0);
  const btnY = isPressed(3);

  const btnL1 = isPressed(4);
  const btnR1 = isPressed(5);
  const valL2 = getVal(6);
  const isL2 = isPressed(6) || valL2 > 0.15;
  const valR2 = getVal(7);
  const isR2 = isPressed(7) || valR2 > 0.15;

  const btnSelect = isPressed(8);
  const btnStart = isPressed(9);
  const btnL3 = isPressed(10);
  const btnR3 = isPressed(11);
  const dpadUp = isPressed(12);
  const dpadDown = isPressed(13);
  const dpadLeft = isPressed(14);
  const dpadRight = isPressed(15);

  const deadzone = (v, th = 0.15) => Math.abs(v) > th ? v : 0;
  const rawLsX = deadzone(axes[0] || 0);
  const rawLsY = deadzone(axes[1] || 0);
  const rawRsX = deadzone(axes[2] || 0);
  const rawRsY = deadzone(axes[3] || 0);

  // SVG Visual Highlights & Press Animations
  const togglePad = (elem, active) => { if (elem) elem.classList.toggle('pad-active', !!active); };
  const toggleTxt = (elem, active) => { if (elem) elem.classList.toggle('pad-text-active', !!active); };

  togglePad(padSvgMap.btnA, btnA);
  toggleTxt(padSvgMap.txtA, btnA);
  togglePad(padSvgMap.btnB, btnB);
  toggleTxt(padSvgMap.txtB, btnB);
  togglePad(padSvgMap.btnX, btnX);
  toggleTxt(padSvgMap.txtX, btnX);
  togglePad(padSvgMap.btnY, btnY);
  toggleTxt(padSvgMap.txtY, btnY);

  togglePad(padSvgMap.btnL1, btnL1);
  toggleTxt(padSvgMap.txtL1, btnL1);
  togglePad(padSvgMap.btnR1, btnR1);
  toggleTxt(padSvgMap.txtR1, btnR1);
  togglePad(padSvgMap.btnL2, isL2);
  togglePad(padSvgMap.btnR2, isR2);

  // Smooth proportional trigger depress animation
  if (padSvgMap.btnL2) {
    padSvgMap.btnL2.setAttribute('transform', `translate(0, ${(valL2 * 4).toFixed(1)})`);
  }
  if (padSvgMap.btnR2) {
    padSvgMap.btnR2.setAttribute('transform', `translate(0, ${(valR2 * 4).toFixed(1)})`);
  }

  togglePad(padSvgMap.dpadUp, dpadUp);
  togglePad(padSvgMap.dpadDown, dpadDown);
  togglePad(padSvgMap.dpadLeft, dpadLeft);
  togglePad(padSvgMap.dpadRight, dpadRight);

  togglePad(padSvgMap.btnSelect, btnSelect);
  togglePad(padSvgMap.btnStart, btnStart);

  togglePad(padSvgMap.stickL, btnL3 || Math.hypot(rawLsX, rawLsY) > 0.2);
  togglePad(padSvgMap.stickR, btnR3 || Math.hypot(rawRsX, rawRsY) > 0.2);

  // Smooth stick SVG displacement (animated 2D analog motion)
  if (padSvgMap.stickL) {
    padSvgMap.stickL.setAttribute('transform', `translate(${(rawLsX * 10).toFixed(1)}, ${(rawLsY * 10).toFixed(1)})`);
  }
  if (padSvgMap.stickR) {
    padSvgMap.stickR.setAttribute('transform', `translate(${(rawRsX * 10).toFixed(1)}, ${(rawRsY * 10).toFixed(1)})`);
  }

  if (el.padModeInfo) {
    el.padModeInfo.textContent = `${isStandard ? 'XINPUT (STANDARD)' : 'DIRECTINPUT'} // ${gp.id.slice(0, 20)}`;
  }

  // ─── D-Pad Sensitivity Tuning (▲ Increase, ▼ Decrease) ──────────────────
  const nowMs = performance.now();
  if (dpadUp && (nowMs - (padState.lastDpadSensTime || 0) > 180)) {
    state.padSensitivity = clamp(parseFloat((state.padSensitivity + 0.10).toFixed(2)), 0.20, 4.00);
    padState.lastDpadSensTime = nowMs;
    if (el.padSensVal) el.padSensVal.textContent = `${state.padSensitivity.toFixed(2)}×`;
    showToast(`CONTROLLER SENSITIVITY: ${state.padSensitivity.toFixed(2)}×`, 900);
  }
  if (dpadDown && (nowMs - (padState.lastDpadSensTime || 0) > 180)) {
    state.padSensitivity = clamp(parseFloat((state.padSensitivity - 0.10).toFixed(2)), 0.20, 4.00);
    padState.lastDpadSensTime = nowMs;
    if (el.padSensVal) el.padSensVal.textContent = `${state.padSensitivity.toFixed(2)}×`;
    showToast(`CONTROLLER SENSITIVITY: ${state.padSensitivity.toFixed(2)}×`, 900);
  }
  if (padSvgMap.guideSens) {
    padSvgMap.guideSens.classList.toggle('guide-active', dpadUp || dpadDown);
  }

  // ─── START / SELECT: Reset All Servos to 90° (Home) ────────────────────
  const isHomePressed = btnSelect || btnStart;
  if (isHomePressed && !padState.prevHomePressed) {
    homeAllServos();
  }
  padState.prevHomePressed = isHomePressed;
  if (padSvgMap.guideHome) {
    padSvgMap.guideHome.classList.toggle('guide-active', isHomePressed);
  }

  // ─── Joint Kinematic Controls (Scaled by state.padSensitivity) ───────────
  let changed = false;
  let activeComboName = '';

  if (isHomePressed) {
    activeComboName = 'START/SELECT: HOME (90° ALL)';
  }

  // 1. Shoulder (0°–180°): Hold X + Left Stick Y (LY)
  const activeShoulder = btnX;
  if (padSvgMap.guideShoulder) padSvgMap.guideShoulder.classList.toggle('guide-active', activeShoulder);
  if (activeShoulder && Math.abs(rawLsY) > 0.12) {
    const spd = 2.0 * state.padSensitivity * state.settings.shoulder.sensitivity;
    const target = clamp(state.angles.shoulder - rawLsY * spd, 0, 180);
    if (Math.abs(target - state.angles.shoulder) > 0.05) {
      setAngleDirect('shoulder', target);
      changed = true;
    }
    activeComboName = `SHOULDER: ${state.angles.shoulder.toFixed(1)}°`;
  }

  // 2. Elbow (0°–180°): Hold A + Left Stick Y (LY)
  const activeElbow = btnA;
  if (padSvgMap.guideElbow) padSvgMap.guideElbow.classList.toggle('guide-active', activeElbow);
  if (activeElbow && Math.abs(rawLsY) > 0.12) {
    const spd = 2.0 * state.padSensitivity * state.settings.elbow.sensitivity;
    const target = clamp(state.angles.elbow - rawLsY * spd, 0, 180);
    if (Math.abs(target - state.angles.elbow) > 0.05) {
      setAngleDirect('elbow', target);
      changed = true;
    }
    activeComboName = `ELBOW: ${state.angles.elbow.toFixed(1)}°`;
  }

  // 3. Claw Pitch (60°–160°): Hold B + Left Stick Y (LY)
  const activeClaw = btnB;
  if (padSvgMap.guideClaw) padSvgMap.guideClaw.classList.toggle('guide-active', activeClaw);
  if (activeClaw && Math.abs(rawLsY) > 0.12) {
    const spd = 1.8 * state.padSensitivity * state.settings.claw.sensitivity;
    const target = clamp(state.angles.claw - rawLsY * spd, 60, 160);
    if (Math.abs(target - state.angles.claw) > 0.05) {
      setAngleDirect('claw', target);
      changed = true;
    }
    activeComboName = `CLAW PITCH: ${state.angles.claw.toFixed(1)}°`;
  }

  // 4. Gripper / Claw Pinch (20°–135°):
  // 20° = Pinched fully closed, 135° = Spread wide open
  // LB (btnL1) or Y closes claw towards 20°
  // RB (btnR1) opens claw towards 135°
  const activeGripClose = btnL1 || btnY;
  const activeGripOpen = btnR1;

  if (padSvgMap.guideGripClose) padSvgMap.guideGripClose.classList.toggle('guide-active', activeGripClose);
  if (padSvgMap.guideGripOpen) padSvgMap.guideGripOpen.classList.toggle('guide-active', activeGripOpen);

  if (activeGripClose) {
    const spd = 2.4 * state.padSensitivity * state.settings.gripper.sensitivity;
    const target = clamp(state.angles.gripper - spd, 20, 135);
    if (Math.abs(target - state.angles.gripper) > 0.05) {
      setAngleDirect('gripper', target);
      changed = true;
    }
    activeComboName = `LB: CLOSE CLAW (${state.angles.gripper.toFixed(1)}°)`;
  } else if (activeGripOpen) {
    const spd = 2.4 * state.padSensitivity * state.settings.gripper.sensitivity;
    const target = clamp(state.angles.gripper + spd, 20, 135);
    if (Math.abs(target - state.angles.gripper) > 0.05) {
      setAngleDirect('gripper', target);
      changed = true;
    }
    activeComboName = `RB: OPEN CLAW (${state.angles.gripper.toFixed(1)}°)`;
  }

  // 5. Base (0°–180°):
  // Left Stick X (when no face or bumper button held) OR Right Stick X OR Triggers (RT/LT) OR D-Pad Left/Right
  const noFaceButtons = !btnX && !btnA && !btnB && !btnY && !btnL1 && !btnR1;
  const activeBase = (noFaceButtons && Math.abs(rawLsX) > 0.15) || Math.abs(rawRsX) > 0.15 || isR2 || isL2 || dpadLeft || dpadRight;
  if (padSvgMap.guideBase) padSvgMap.guideBase.classList.toggle('guide-active', activeBase);
  if (activeBase) {
    const spd = 2.0 * state.padSensitivity * state.settings.base.sensitivity;
    let baseDelta = 0;
    if (noFaceButtons && Math.abs(rawLsX) > 0.15) baseDelta += rawLsX * spd;
    if (Math.abs(rawRsX) > 0.15) baseDelta += rawRsX * spd;
    if (valR2 > 0.1) baseDelta += valR2 * spd;
    if (valL2 > 0.1) baseDelta -= valL2 * spd;
    if (dpadRight) baseDelta += spd;
    if (dpadLeft) baseDelta -= spd;

    if (Math.abs(baseDelta) > 0.01) {
      const target = clamp(state.angles.base + baseDelta, 0, 180);
      if (Math.abs(target - state.angles.base) > 0.05) {
        setAngleDirect('base', target);
        changed = true;
      }
      activeComboName = `STEER BASE: ${state.angles.base.toFixed(1)}°`;
    }
  }

  // Real-time human-readable telemetry readout
  if (el.padRawInputs) {
    if (activeComboName) {
      el.padRawInputs.textContent = `ACTION: ${activeComboName}`;
      el.padRawInputs.style.color = '#121214';
    } else {
      const activeBtns = [];
      if (btnX) activeBtns.push('[X]');
      if (btnA) activeBtns.push('[A]');
      if (btnB) activeBtns.push('[B]');
      if (btnY) activeBtns.push('[Y]');
      if (btnL1) activeBtns.push('[LB]');
      if (btnR1) activeBtns.push('[RB]');
      if (isL2) activeBtns.push('[LT]');
      if (isR2) activeBtns.push('[RT]');
      if (btnStart) activeBtns.push('[START]');
      if (btnSelect) activeBtns.push('[SEL]');
      if (dpadUp) activeBtns.push('[▲]');
      if (dpadDown) activeBtns.push('[▼]');
      if (Math.abs(rawLsY) > 0.15) activeBtns.push(rawLsY < 0 ? 'LS-UP' : 'LS-DOWN');
      if (Math.abs(rawLsX) > 0.15) activeBtns.push(rawLsX < 0 ? 'LS-LEFT' : 'LS-RIGHT');

      el.padRawInputs.textContent = activeBtns.length > 0 ? `HELD: ${activeBtns.join(' ')}` : 'ACTIVE: READY';
      el.padRawInputs.style.color = activeBtns.length > 0 ? '#121214' : '#71717a';
    }
  }

  if (changed) {
    updateArmSvg();
    scheduleTransmit();
  }
}

// ═══════════════════════════════════════════════════════════════════════════
// MODE SWITCHER (Manual, Hand, Mouse, Gamepad)
// ═══════════════════════════════════════════════════════════════════════════
function setMode(newMode) {
  state.mode = newMode;
  el.activeModeBadge.textContent = newMode.toUpperCase();

  // Reset button visual states
  el.btnHandControl.classList.remove('mode-active');
  el.btnMouseControl.classList.remove('mode-active');
  el.btnGamepadControl?.classList.remove('mode-active');

  if (newMode === 'hand') {
    el.centerStage.classList.add('hand-mode-active');
    el.centerStage.classList.remove('gamepad-mode-active');
    el.handTrackPanel.style.display = 'flex';
    el.gamepadPanel.style.display = 'none';
    el.mouseTrackHud.style.display = 'none';
    el.btnHandControl.classList.add('mode-active');
    el.btnHandControl.textContent = 'EXIT HAND MODE';
    el.btnMouseControl.textContent = 'MOUSE TRACKING';
    if (el.btnGamepadControl) el.btnGamepadControl.textContent = 'CONTROLLER';
  } else if (newMode === 'mouse') {
    el.centerStage.classList.remove('hand-mode-active');
    el.centerStage.classList.remove('gamepad-mode-active');
    el.handTrackPanel.style.display = 'none';
    el.gamepadPanel.style.display = 'none';
    el.mouseTrackHud.style.display = 'block';
    el.btnMouseControl.classList.add('mode-active');
    el.btnMouseControl.textContent = 'EXIT MOUSE MODE';
    el.btnHandControl.textContent = 'HAND TRACKING';
    if (el.btnGamepadControl) el.btnGamepadControl.textContent = 'CONTROLLER';
  } else if (newMode === 'gamepad') {
    el.centerStage.classList.remove('hand-mode-active');
    el.centerStage.classList.add('gamepad-mode-active');
    el.handTrackPanel.style.display = 'none';
    el.gamepadPanel.style.display = 'flex';
    el.mouseTrackHud.style.display = 'none';
    el.btnGamepadControl?.classList.add('mode-active');
    if (el.btnGamepadControl) el.btnGamepadControl.textContent = 'EXIT CONTROLLER';
    el.btnHandControl.textContent = 'HAND TRACKING';
    el.btnMouseControl.textContent = 'MOUSE TRACKING';
  } else {
    // Manual
    el.centerStage.classList.remove('hand-mode-active');
    el.centerStage.classList.remove('gamepad-mode-active');
    el.handTrackPanel.style.display = 'none';
    el.gamepadPanel.style.display = 'none';
    el.mouseTrackHud.style.display = 'none';
    el.btnHandControl.textContent = 'HAND TRACKING';
    el.btnMouseControl.textContent = 'MOUSE TRACKING';
    if (el.btnGamepadControl) el.btnGamepadControl.textContent = 'CONTROLLER';
  }

  requestAnimationFrame(() => {
    drawLeaderLines();
    setTimeout(drawLeaderLines, 60);
  });
}

el.btnHandControl.addEventListener('click', () => {
  if (state.mode === 'hand') {
    stopHandTracking();
  } else {
    if (mouseState.active) stopMouseTracking();
    if (padState.active) stopGamepadMode();
    startHandTracking();
  }
});

el.btnMouseControl.addEventListener('click', () => {
  if (state.mode === 'mouse') {
    stopMouseTracking();
  } else {
    if (htActive) stopHandTracking();
    if (padState.active) stopGamepadMode();
    startMouseTracking();
  }
});

if (el.btnGamepadControl) {
  el.btnGamepadControl.addEventListener('click', () => {
    window.toggleGamepadMode();
  });
}

if (el.btnPadClose) {
  el.btnPadClose.addEventListener('click', () => stopGamepadMode());
}

// ─── Keyboard Shortcuts ───────────────────────────────────────────────────
window.addEventListener('keydown', e => {
  if (e.repeat) return;
  const k = e.key.toLowerCase();
  if (k === 'k' || e.key === 'Escape') {
    el.btnEstop.click();
  } else if (k === 'c' && htActive) {
    calibrateHandTracking(false);
  } else if (k === 'e') {
    el.btnEnableServos.click();
  } else if (k === 'm' && !['input', 'textarea'].includes(e.target.tagName.toLowerCase())) {
    el.btnMouseControl.click();
  } else if (k === 'h' && !['input', 'textarea'].includes(e.target.tagName.toLowerCase())) {
    el.btnHandControl.click();
  } else if (k === 'g' && !['input', 'textarea'].includes(e.target.tagName.toLowerCase())) {
    el.btnGamepadControl?.click();
  }
});

// ─── Initialization ────────────────────────────────────────────────────────
function init() {
  setupBlockBars();
  setupInvertCheckboxes();
  buildSettingsModal();

  // Step Duration bar: 300ms – 3000ms
  setupMiniBar(
    el.stepDurTrack, el.stepDurFill, el.stepDurVal,
    300, 3000, 900, 'ms',
    v => { state.stepDurationMs = v; }
  );

  // Max Speed bar: 10 – 600 °/s
  setupMiniBar(
    el.maxSpeedTrack, el.maxSpeedFill, el.maxSpeedVal,
    10, 600, 120, '°/s',
    v => { state.maxSpeed = v; }
  );

  // Acceleration bar: 50 – 1000 °/s²
  setupMiniBar(
    el.accelTrack, el.accelFill, el.accelVal,
    50, 1000, 450, '°/s²',
    v => {
      state.accelAmount = v;
      scheduleTransmit();
    }
  );

  // Acceleration Toggle
  if (el.btnToggleAccel) {
    el.btnToggleAccel.addEventListener('click', () => {
      state.useAccel = !state.useAccel;
      if (state.useAccel) {
        el.btnToggleAccel.textContent = 'ON';
        el.btnToggleAccel.classList.add('active');
        showToast('SERVO ACCELERATION ENABLED.');
      } else {
        el.btnToggleAccel.textContent = 'OFF';
        el.btnToggleAccel.classList.remove('active');
        showToast('SERVO ACCELERATION DISABLED (DIRECT STEP).');
      }
      scheduleTransmit(true);
    });
  }

  updateAllBars();
  updateArmSvg();

  requestAnimationFrame(leaderLineLoop);

  showToast('TELEARM STUDIO READY. SELECT HAND TRACKING, CONTROLLER, OR CONNECT ESP32.');
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', init);
} else {
  init();
}
