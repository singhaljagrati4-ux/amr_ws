/**
 * AMR Control Station - Frontend Controller
 */

// Global State
const state = {
  activeTab: 'tab-dashboard',
  linearSpeed: parseFloat(localStorage.getItem('amr_teleop_linear_speed') || '0.22'),
  angularSpeed: parseFloat(localStorage.getItem('amr_teleop_angular_speed') || '0.35'),
  // Acceleration/deceleration rates (units per second)
  linearAccel: parseFloat(localStorage.getItem('amr_teleop_linear_accel') || '0.6'),    // m/s²  – acceleration rate
  linearDecel: parseFloat(localStorage.getItem('amr_teleop_linear_decel') || '1.2'),    // m/s²  – deceleration rate
  angularAccel: parseFloat(localStorage.getItem('amr_teleop_angular_accel') || '1.0'),   // rad/s² – angular acceleration
  angularDecel: parseFloat(localStorage.getItem('amr_teleop_angular_decel') || '2.0'),   // rad/s² – angular deceleration
  isTeleopActive: false,
  teleopTimer: null,
  // Target commanded by the user (joystick / dpad / keyboard)
  targetCmd: { linear: 0.0, angular: 0.0 },
  // Smooth ramped velocity actually sent to the robot
  currentCmd: { linear: 0.0, angular: 0.0 },
  activeLogCategory: 'system',
  mapMode: 'pan', // 'pan', 'goal', 'initial_pose', 'waypoint'
  pan: { x: 0, y: 0 },
  zoom: 1.0,
  isPanning: false,
  startPan: { x: 0, y: 0 },
  dragStartGoal: null,
  dragCurrentPos: null,
  mapImage: null,
  mapMetadata: null,
  plannedPath: [],
  robotPose: { x: 0, y: 0, yaw: 0 },
  mapsList: [],
  goalMarker: null,
  // View Dimension: 3D exclusive
  viewDimension: '3d',
  viewport3d: null,
  isMapping: false,
  urdfYawOffset: parseFloat(localStorage.getItem('amr_urdf_yaw_offset') || '0'),
  // Costmaps & Sensor Overlay Layers
  showGlobalCostmap: true,
  showLocalCostmap: true,
  showLidarScan: false,
  showDenseWalls: true,
  globalCostmapImg: null,
  localCostmapImg: null,
  globalCostmapMeta: null,
  localCostmapMeta: null,
  latestScanPoints: [],
  initialPoseCandidate: { x: 0, y: 0, yaw: 0 },
  // Home position (docking station)
  homePose: null,
  // Waypoint queue
  waypointQueue: [],           // [{x, y, yaw, label}, ...]
  wpMissionStatus: 'idle',     // matches backend: idle|running|succeeded|failed|cancelled
  wpCurrentIndex: 0,
  wpTotal: 0,
  wpLoopMode: 'none',
  wpLoopCount: 1,
  wpCurrentLoop: 1,
  wpDwellTime: 0.0,
  wpIsHolding: false,
  wpDwellRemaining: 0.0,
  // OTA state
  otaChecking: false,
  otaUpdating: false,
  otaHasUpdates: false,
  // Emergency stop state
  guiEstopActive: false,
  _prevHwEstopPressed: false,
  _estopWarningDismissed: false,
  // GPS Outdoor Map state
  gpsMap: null,
  gpsMarker: null,
  gpsTrail: null,
  gpsTrailCoords: [],
  gpsMapInitialized: false
};

// UI Elements
const els = {
  urlPill: document.getElementById('urlPill'),
  activeUrlDisplay: document.getElementById('activeUrlDisplay'),
  estopBtn: document.getElementById('estopBtn'),
  tabBtns: document.querySelectorAll('.tab-btn'),
  tabContents: document.querySelectorAll('.tab-content'),
  toast: document.getElementById('toast'),

  // Speed & Accel Sliders
  linearSlider: document.getElementById('linearSlider'),
  angularSlider: document.getElementById('angularSlider'),
  linearValDisplay: document.getElementById('linearValDisplay'),
  angularValDisplay: document.getElementById('angularValDisplay'),
  linearAccelSlider: document.getElementById('linearAccelSlider'),
  linearDecelSlider: document.getElementById('linearDecelSlider'),
  angularAccelSlider: document.getElementById('angularAccelSlider'),
  angularDecelSlider: document.getElementById('angularDecelSlider'),
  linearAccelDisplay: document.getElementById('linearAccelDisplay'),
  linearDecelDisplay: document.getElementById('linearDecelDisplay'),
  angularAccelDisplay: document.getElementById('angularAccelDisplay'),
  angularDecelDisplay: document.getElementById('angularDecelDisplay'),
  // Live ramped velocity readout
  liveLinVel: document.getElementById('liveLinVel'),
  liveAngVel: document.getElementById('liveAngVel'),

  // Video
  cameraStream: document.getElementById('cameraStream'),
  cameraBadge: document.getElementById('cameraBadge'),
  fullscreenVideoBtn: document.getElementById('fullscreenVideoBtn'),
  videoContainer: document.getElementById('videoContainer'),

  // Telemetry
  telemX: document.getElementById('telemX'),
  telemY: document.getElementById('telemY'),
  telemYaw: document.getElementById('telemYaw'),
  telemLinVel: document.getElementById('telemLinVel'),
  telemAngVel: document.getElementById('telemAngVel'),
  telemLat: document.getElementById('telemLat'),
  telemLon: document.getElementById('telemLon'),
  telemGpsFix: document.getElementById('telemGpsFix'),
  telemHwSafety: document.getElementById('telemHwSafety'),
  telemEstopStatus: document.getElementById('telemEstopStatus'),
  odomBadge: document.getElementById('odomBadge'),

  // ALM LED indicators & Teensy connection badge
  almLed1: document.getElementById('almLed1'),
  almLed2: document.getElementById('almLed2'),
  almLed3: document.getElementById('almLed3'),
  almLed4: document.getElementById('almLed4'),
  almLedEM: document.getElementById('almLedEM'),
  teensyConnBadge: document.getElementById('teensyConnBadge'),

  // Joystick & DPad
  joystickBase: document.getElementById('joystickBase'),
  joystickStick: document.getElementById('joystickStick'),

  // Map Canvas
  mapCanvas: document.getElementById('mapCanvas'),
  canvasViewport: document.getElementById('canvasViewport'),
  toolPan: document.getElementById('toolPan'),
  toolGoal: document.getElementById('toolGoal'),
  toolInitialPose: document.getElementById('toolInitialPose'),
  toolWaypoint: document.getElementById('toolWaypoint'),
  toolHome: document.getElementById('toolHome'),
  btnGoHome: document.getElementById('btnGoHome'),
  btnResetView: document.getElementById('btnResetView'),
  btnSaveQuickMap: document.getElementById('btnSaveQuickMap'),
  mapInstruction: document.getElementById('mapInstruction'),
  mapModeDisplay: document.getElementById('mapModeDisplay'),
  mapSizeDisplay: document.getElementById('mapSizeDisplay'),
  mapResolutionDisplay: document.getElementById('mapResolutionDisplay'),
  frameAlignmentStatus: document.getElementById('frameAlignmentStatus'),
  frameAlignmentPill: document.getElementById('frameAlignmentPill'),
  alignmentDot: document.getElementById('alignmentDot'),
  alignmentText: document.getElementById('alignmentText'),

  // 3D Viewport Controls
  map3dContainer: document.getElementById('map3dContainer'),
  btn3dResetCam: document.getElementById('btn3dResetCam'),
  btn3dFollowRobot: document.getElementById('btn3dFollowRobot'),
  btn3dToggleDenseCloud: document.getElementById('btn3dToggleDenseCloud'),
  btn3dToggleFloor: document.getElementById('btn3dToggleFloor'),
  btn3dToggleStyle: document.getElementById('btn3dToggleStyle'),

  // Costmap & Sensor Layer Toggles
  btnToggleGlobalCostmap: document.getElementById('btnToggleGlobalCostmap'),
  btnToggleLocalCostmap: document.getElementById('btnToggleLocalCostmap'),
  btnToggleDenseWalls: document.getElementById('btnToggleDenseWalls'),



  // Waypoint Queue Panel
  wpList: document.getElementById('wpList'),
  wpEmptyMsg: document.getElementById('wpEmptyMsg'),
  wpMissionBadge: document.getElementById('wpMissionBadge'),
  wpProgressRow: document.getElementById('wpProgressRow'),
  wpProgressLabel: document.getElementById('wpProgressLabel'),
  wpProgressFill: document.getElementById('wpProgressFill'),
  wpLoopProgressBadge: document.getElementById('wpLoopProgressBadge'),
  wpDwellStatus: document.getElementById('wpDwellStatus'),
  wpDwellCount: document.getElementById('wpDwellCount'),
  wpLoopSelect: document.getElementById('wpLoopSelect'),
  wpLoopCountGroup: document.getElementById('wpLoopCountGroup'),
  wpLoopCountInput: document.getElementById('wpLoopCountInput'),
  wpDwellInput: document.getElementById('wpDwellInput'),
  homePoseCoords: document.getElementById('homePoseCoords'),
  btnSetCurrentAsHome: document.getElementById('btnSetCurrentAsHome'),
  btnSetMapAsHome: document.getElementById('btnSetMapAsHome'),
  btnGoHomeQueue: document.getElementById('btnGoHomeQueue'),
  btnAddHomeToQueue: document.getElementById('btnAddHomeToQueue'),
  btnAddCurrentPoseWp: document.getElementById('btnAddCurrentPoseWp'),
  btnStartMission: document.getElementById('btnStartMission'),
  btnCancelMission: document.getElementById('btnCancelMission'),
  btnClearWaypoints: document.getElementById('btnClearWaypoints'),

  // Process Manager
  navMapSelect: document.getElementById('navMapSelect'),
  btnStartBase: document.getElementById('btn-start-robot_base'),
  btnStopBase: document.getElementById('btn-stop-robot_base'),
  statusBase: document.getElementById('status-robot_base'),
  optCamera: document.getElementById('opt-camera'),
  optLivox: document.getElementById('opt-livox'),
  optImu: document.getElementById('opt-imu'),
  optGps: document.getElementById('opt-gps'),

  btnStartMapping: document.getElementById('btn-start-mapping'),
  btnStopMapping: document.getElementById('btn-stop-mapping'),
  statusMapping: document.getElementById('status-mapping'),

  btnStartNavigation: document.getElementById('btn-start-navigation'),
  btnStopNavigation: document.getElementById('btn-stop-navigation'),
  statusNavigation: document.getElementById('status-navigation'),

  // Maps Manager
  mapsTableBody: document.getElementById('mapsTableBody'),
  newMapNameInput: document.getElementById('newMapNameInput'),
  btnSaveMapSubmit: document.getElementById('btnSaveMapSubmit'),
  saveMapFeedback: document.getElementById('saveMapFeedback'),
  btnRefreshMaps: document.getElementById('btnRefreshMaps'),

  // Logs
  logTabs: document.getElementById('logTabs'),
  terminalOutput: document.getElementById('terminalOutput'),
  terminalWindow: document.getElementById('terminalWindow'),
  autoScrollLogs: document.getElementById('autoScrollLogs'),
  btnClearLogs: document.getElementById('btnClearLogs'),

  // OTA
  otaStatusBadge: document.getElementById('otaStatusBadge'),
  otaCurrentVersion: document.getElementById('otaCurrentVersion'),
  otaCommitsBehind: document.getElementById('otaCommitsBehind'),
  otaLastChecked: document.getElementById('otaLastChecked'),
  otaUpdateStatus: document.getElementById('otaUpdateStatus'),
  btnOtaCheck: document.getElementById('btnOtaCheck'),
  btnOtaApply: document.getElementById('btnOtaApply'),
  otaChangelog: document.getElementById('otaChangelog'),
  otaLogBadge: document.getElementById('otaLogBadge'),
  otaTerminalOutput: document.getElementById('otaTerminalOutput')
};

// -----------------------------------------------------------------------------
// Toast & Utility (Zero-Delay Instant Alerts)
// -----------------------------------------------------------------------------
let toastTimer = null;
function showToast(msg, duration = 2500, type = 'info') {
  if (!els.toast) return;
  if (toastTimer) {
    clearTimeout(toastTimer);
    toastTimer = null;
  }
  els.toast.textContent = msg;
  els.toast.className = 'toast show';
  if (type === 'error' || msg.includes('🛑') || msg.includes('❌') || msg.includes('⚠️') || msg.includes('Failed') || msg.includes('Error')) {
    els.toast.classList.add('toast-error');
    duration = Math.max(duration, 3500);
  } else if (type === 'success' || msg.includes('✅') || msg.includes('✓')) {
    els.toast.classList.add('toast-success');
  }
  toastTimer = setTimeout(() => {
    els.toast.className = 'toast';
    toastTimer = null;
  }, duration);
}

// Resilient Fetch with Configurable Timeout to Prevent UI Freezes
function fetchWithTimeout(url, options = {}, timeoutMs = 6000) {
  const controller = typeof AbortController !== 'undefined' ? new AbortController() : null;
  const timeoutId = controller ? setTimeout(() => controller.abort(), timeoutMs) : null;
  const mergedOptions = controller ? { ...options, signal: controller.signal } : options;

  return fetch(url, mergedOptions)
    .then(res => {
      if (timeoutId) clearTimeout(timeoutId);
      return res;
    })
    .catch(err => {
      if (timeoutId) clearTimeout(timeoutId);
      throw err;
    });
}

// -----------------------------------------------------------------------------
// Tab Switching
// -----------------------------------------------------------------------------
function initTabs() {
  els.tabBtns.forEach(btn => {
    btn.addEventListener('click', () => {
      const target = btn.dataset.tab;
      state.activeTab = target;

      els.tabBtns.forEach(b => b.classList.remove('active'));
      els.tabContents.forEach(c => c.classList.remove('active'));

      btn.classList.add('active');
      const content = document.getElementById(target);
      if (content) content.classList.add('active');

      if (target === 'tab-dashboard') {
        _updateSpeedDisplays();
        _updateAccelDisplays();
        // Resume video stream when viewing Dashboard
        if (els.cameraStream && !els.cameraStream.src.includes('/video_feed')) {
          els.cameraStream.src = '/video_feed';
        }
      } else {
        // Free network connection socket when not viewing video feed
        if (els.cameraStream && els.cameraStream.src.includes('/video_feed')) {
          els.cameraStream.src = '';
        }
        if (target === 'tab-map') {
          if (state.viewport3d) {
            state.viewport3d.show();
            state.viewport3d.onResize();
          }
          fetchMapData();
        } else if (target === 'tab-gps-map') {
          setTimeout(() => { initGpsMap(); if (state.gpsMap) state.gpsMap.invalidateSize(); }, 100);
        } else if (target === 'tab-maps-manager') {
          fetchMapsList();
          setTimeout(initRvizFrame, 50);
        } else if (target === 'tab-ota') {
          checkOtaStatus();
        } else if (target === 'tab-wifi') {
          fetchWifiStatus();
          scanWifiNetworks(false);
          fetchSavedWifiNetworks(false);
        } else if (target === 'tab-logs') {
          fetchLogs();
        }
      }
    });
  });

  // Hash route support
  if (window.location.hash) {
    const rawHash = window.location.hash.substring(1);
    const targetTab = rawHash.startsWith('tab-') ? rawHash : `tab-${rawHash}`;
    const targetBtn = Array.from(els.tabBtns).find(b => b.dataset.tab === targetTab);
    if (targetBtn) {
      setTimeout(() => targetBtn.click(), 50);
    }
  }

  // URL Copy
  if (els.urlPill) {
    els.urlPill.addEventListener('click', () => {
      const url = els.activeUrlDisplay ? els.activeUrlDisplay.textContent.trim() : '';
      if (url) {
        navigator.clipboard.writeText(url).then(() => {
          showToast(`Copied ${url} to clipboard!`, 2000, 'success');
        }).catch(() => {
          showToast(`URL: ${url}`, 2500);
        });
      }
    });
  }

  // Emergency Stop – High-Priority Immediate Trigger (Click & Touch)
  if (els.estopBtn) {
    const handleEstop = (e) => {
      e.preventDefault();
      triggerEstop();
    };
    els.estopBtn.addEventListener('click', handleEstop);
    els.estopBtn.addEventListener('touchstart', handleEstop, { passive: false });
  }
}

function triggerEstop() {
  state.guiEstopActive = true;
  state._estopWarningDismissed = false;
  showEstopWarning(state._prevHwEstopPressed, true);
  fetch('/api/estop', { method: 'POST' })
    .then(res => res.json())
    .then(() => {
      showToast('🛑 EMERGENCY STOP ACTIVATED: Zero velocity sent & motors halted!', 4500, 'error');
      resetTeleop();
      if (els.estopBtn) {
        els.estopBtn.classList.add('pulse-estop');
        setTimeout(() => els.estopBtn.classList.remove('pulse-estop'), 1500);
      }
    })
    .catch((err) => {
      showToast('⚠️ E-Stop network error: ' + err, 4500, 'error');
      resetTeleop();
    });
}

// -----------------------------------------------------------------------------
// Teleoperation – Speed & Acceleration Configuration
// -----------------------------------------------------------------------------
function _updateSpeedDisplays() {
  if (els.linearSlider) els.linearSlider.value = state.linearSpeed;
  if (els.linearValDisplay) els.linearValDisplay.textContent = state.linearSpeed.toFixed(2) + ' m/s';
  const dashLin = document.getElementById('dashLinLimit');
  if (dashLin) dashLin.textContent = state.linearSpeed.toFixed(2) + ' m/s';

  if (els.angularSlider) els.angularSlider.value = state.angularSpeed;
  if (els.angularValDisplay) els.angularValDisplay.textContent = state.angularSpeed.toFixed(2) + ' rad/s';
  const dashAng = document.getElementById('dashAngLimit');
  if (dashAng) dashAng.textContent = state.angularSpeed.toFixed(2) + ' rad/s';
}

function _updateAccelDisplays() {
  if (els.linearAccelSlider) els.linearAccelSlider.value = state.linearAccel;
  if (els.linearDecelSlider) els.linearDecelSlider.value = state.linearDecel;
  if (els.angularAccelSlider) els.angularAccelSlider.value = state.angularAccel;
  if (els.angularDecelSlider) els.angularDecelSlider.value = state.angularDecel;

  if (els.linearAccelDisplay) els.linearAccelDisplay.textContent = state.linearAccel.toFixed(1) + ' m/s²';
  if (els.linearDecelDisplay) els.linearDecelDisplay.textContent = state.linearDecel.toFixed(1) + ' m/s²';
  if (els.angularAccelDisplay) els.angularAccelDisplay.textContent = state.angularAccel.toFixed(1) + ' rad/s²';
  if (els.angularDecelDisplay) els.angularDecelDisplay.textContent = state.angularDecel.toFixed(1) + ' rad/s²';

  const dashAccel = document.getElementById('dashLinAccel');
  if (dashAccel) dashAccel.textContent = state.linearAccel.toFixed(1) + ' m/s²';
}

window.setSpeedLimits = function(linear, angular) {
  if (linear !== null && linear !== undefined) {
    state.linearSpeed = parseFloat(linear);
    localStorage.setItem('amr_teleop_linear_speed', state.linearSpeed);
  }
  if (angular !== null && angular !== undefined) {
    state.angularSpeed = parseFloat(angular);
    localStorage.setItem('amr_teleop_angular_speed', state.angularSpeed);
  }
  _updateSpeedDisplays();
  showToast(`⚡ Speed limits set: ${state.linearSpeed.toFixed(2)} m/s, ${state.angularSpeed.toFixed(2)} rad/s`, 2000, 'success');
};

window.setAccelProfile = function(profile) {
  if (profile === 'responsive' || profile === 'agile') {
    state.linearAccel = 1.2;
    state.linearDecel = 2.4;
    state.angularAccel = 1.8;
    state.angularDecel = 3.0;
  } else if (profile === 'slam') {
    state.linearAccel = 0.6;
    state.linearDecel = 1.2;
    state.angularAccel = 1.0;
    state.angularDecel = 2.0;
  } else if (profile === 'smooth') {
    state.linearAccel = 0.3;
    state.linearDecel = 0.8;
    state.angularAccel = 0.5;
    state.angularDecel = 1.0;
  }
  localStorage.setItem('amr_teleop_linear_accel', state.linearAccel);
  localStorage.setItem('amr_teleop_linear_decel', state.linearDecel);
  localStorage.setItem('amr_teleop_angular_accel', state.angularAccel);
  localStorage.setItem('amr_teleop_angular_decel', state.angularDecel);
  _updateAccelDisplays();
  showToast(`Profile applied: ${profile.toUpperCase()}`, 2000, 'success');
};

window.setSlamDefaultSpeeds = function() {
  state.linearSpeed = 0.22;
  state.angularSpeed = 0.35;
  state.linearAccel = 0.6;
  state.linearDecel = 1.2;
  state.angularAccel = 1.0;
  state.angularDecel = 2.0;
  localStorage.setItem('amr_teleop_linear_speed', state.linearSpeed);
  localStorage.setItem('amr_teleop_angular_speed', state.angularSpeed);
  localStorage.setItem('amr_teleop_linear_accel', state.linearAccel);
  localStorage.setItem('amr_teleop_linear_decel', state.linearDecel);
  localStorage.setItem('amr_teleop_angular_accel', state.angularAccel);
  localStorage.setItem('amr_teleop_angular_decel', state.angularDecel);
  _updateSpeedDisplays();
  _updateAccelDisplays();
  showToast('🎯 Set to 3D SLAM Defaults: 0.22 m/s, 0.35 rad/s, Accel 0.6 m/s²', 2500, 'success');
};

function initSpeedSliders() {
  if (els.linearSlider) {
    els.linearSlider.addEventListener('input', (e) => {
      state.linearSpeed = parseFloat(e.target.value);
      localStorage.setItem('amr_teleop_linear_speed', state.linearSpeed);
      _updateSpeedDisplays();
    });
  }
  if (els.angularSlider) {
    els.angularSlider.addEventListener('input', (e) => {
      state.angularSpeed = parseFloat(e.target.value);
      localStorage.setItem('amr_teleop_angular_speed', state.angularSpeed);
      _updateSpeedDisplays();
    });
  }

  // Acceleration sliders
  if (els.linearAccelSlider) {
    els.linearAccelSlider.addEventListener('input', (e) => {
      state.linearAccel = parseFloat(e.target.value);
      localStorage.setItem('amr_teleop_linear_accel', state.linearAccel);
      _updateAccelDisplays();
    });
  }
  if (els.linearDecelSlider) {
    els.linearDecelSlider.addEventListener('input', (e) => {
      state.linearDecel = parseFloat(e.target.value);
      localStorage.setItem('amr_teleop_linear_decel', state.linearDecel);
      _updateAccelDisplays();
    });
  }
  if (els.angularAccelSlider) {
    els.angularAccelSlider.addEventListener('input', (e) => {
      state.angularAccel = parseFloat(e.target.value);
      localStorage.setItem('amr_teleop_angular_accel', state.angularAccel);
      _updateAccelDisplays();
    });
  }
  if (els.angularDecelSlider) {
    els.angularDecelSlider.addEventListener('input', (e) => {
      state.angularDecel = parseFloat(e.target.value);
      localStorage.setItem('amr_teleop_angular_decel', state.angularDecel);
      _updateAccelDisplays();
    });
  }

  // Initialize display labels
  _updateSpeedDisplays();
  _updateAccelDisplays();
}

// -----------------------------------------------------------------------------
// Smooth Acceleration Ramp Engine
// Runs at 20 Hz (every 50 ms). Each tick it steps currentCmd toward targetCmd
// using the configured accel/decel rates, then publishes to /api/teleop.
// -----------------------------------------------------------------------------
const RAMP_DT = 0.05; // seconds (20 Hz)

function _rampAxis(current, target, accelRate, decelRate, dt) {
  if (current === target) return target;

  const isDecelerating = (
    (target === 0.0 && current !== 0.0) ||
    (target > 0.0 && current > target) ||
    (target < 0.0 && current < target)
  );
  const rate = isDecelerating ? decelRate : accelRate;
  const maxStep = rate * dt;

  if (target > current) {
    return Math.min(target, current + maxStep);
  } else {
    return Math.max(target, current - maxStep);
  }
}

function _snapToZero(v, threshold) {
  return Math.abs(v) < threshold ? 0.0 : v;
}

let isTeleopSending = false;
let pendingTeleop = null;
let lastSentCmd = { linear: 0.0, angular: 0.0 };
let lastSentTime = 0;

function sendTeleop(linear, angular, force = false) {
  pendingTeleop = { linear, angular, force };
  if (isTeleopSending) return;
  _flushTeleop();
}

function _flushTeleop() {
  if (!pendingTeleop) return;
  const toSend = pendingTeleop;
  pendingTeleop = null;

  const now = (typeof performance !== 'undefined') ? performance.now() : Date.now();
  const isStopping = (toSend.linear === 0.0 && toSend.angular === 0.0);
  const wasStopped = (lastSentCmd.linear === 0.0 && lastSentCmd.angular === 0.0);
  const isStarting = (!isStopping && wasStopped);

  const linDiff = Math.abs(toSend.linear - lastSentCmd.linear);
  const angDiff = Math.abs(toSend.angular - lastSentCmd.angular);
  const isUnchanged = (linDiff < 0.008 && angDiff < 0.010);
  const timeSinceLast = now - lastSentTime;

  // Rate limiting & deduplication to eliminate lag and socket contention:
  // - If already stopped and new target is stopped, avoid redundant zero packets
  // - If velocity is unchanged, only send a keepalive every 400ms
  // - While accelerating/turning, throttle HTTP POST rate to ~13 Hz (min 75ms)
  // - BUT if stopping (0,0) or starting from rest, send immediately with 0ms delay
  if (!toSend.force) {
    if (isStopping && wasStopped) {
      return;
    }
    if (isUnchanged && timeSinceLast < 400) {
      return;
    }
    if (!isStopping && !isStarting && timeSinceLast < 75) {
      pendingTeleop = toSend;
      return;
    }
  }

  isTeleopSending = true;
  lastSentCmd = { linear: toSend.linear, angular: toSend.angular };
  lastSentTime = now;

  fetchWithTimeout('/api/teleop', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ linear: toSend.linear, angular: toSend.angular })
  }, 1000)
    .catch(() => {})
    .finally(() => {
      isTeleopSending = false;
      if (pendingTeleop) {
        _flushTeleop();
      }
    });
}

function _rampTick() {
  // Step current toward target using accel/decel ramp
  state.currentCmd.linear = _rampAxis(
    state.currentCmd.linear,
    state.targetCmd.linear,
    state.linearAccel,
    state.linearDecel,
    RAMP_DT
  );
  state.currentCmd.angular = _rampAxis(
    state.currentCmd.angular,
    state.targetCmd.angular,
    state.angularAccel,
    state.angularDecel,
    RAMP_DT
  );

  // Snap tiny residuals to true zero (avoid oscillation)
  state.currentCmd.linear  = _snapToZero(state.currentCmd.linear,  0.008);
  state.currentCmd.angular = _snapToZero(state.currentCmd.angular, 0.010);

  // Publish to backend
  sendTeleop(state.currentCmd.linear, state.currentCmd.angular);

  // Update live velocity readout in the GUI
  if (els.liveLinVel)  els.liveLinVel.textContent  = state.currentCmd.linear.toFixed(3)  + ' m/s';
  if (els.liveAngVel)  els.liveAngVel.textContent  = state.currentCmd.angular.toFixed(3) + ' rad/s';

  // If both ramped to zero and target is also zero, we can stop the timer
  if (state.currentCmd.linear  === 0.0 &&
      state.currentCmd.angular === 0.0 &&
      state.targetCmd.linear   === 0.0 &&
      state.targetCmd.angular  === 0.0) {
    _stopRampTimer();
  }
}

function _startRampTimer() {
  if (!state.teleopTimer) {
    state.isTeleopActive = true;
    state.teleopTimer = setInterval(_rampTick, RAMP_DT * 1000);
  }
}

function _stopRampTimer() {
  if (state.teleopTimer) {
    clearInterval(state.teleopTimer);
    state.teleopTimer = null;
  }
  state.isTeleopActive = false;
}

/**
 * Request a target velocity (called by joystick / dpad / keyboard).
 * The ramp engine will smoothly accelerate currentCmd toward this target.
 */
function startTeleopLoop(linear, angular) {
  state.targetCmd.linear  = linear;
  state.targetCmd.angular = angular;
  _startRampTimer();
}

/**
 * Request a smooth stop – decelerate to 0.
 */
function stopTeleopLoop() {
  state.targetCmd.linear  = 0.0;
  state.targetCmd.angular = 0.0;
  // Don't kill the timer here – let the ramp coast currentCmd to zero
  _startRampTimer();
}

function resetTeleop() {
  state.targetCmd.linear  = 0.0;
  state.targetCmd.angular = 0.0;
  state.currentCmd.linear  = 0.0;
  state.currentCmd.angular = 0.0;
  _stopRampTimer();
  sendTeleop(0.0, 0.0, true);
  if (els.joystickStick) {
    els.joystickStick.style.transform = 'translate(0px, 0px)';
  }
  if (els.liveLinVel)  els.liveLinVel.textContent  = '0.000 m/s';
  if (els.liveAngVel)  els.liveAngVel.textContent  = '0.000 rad/s';
}

// Virtual Joystick Handler
function initJoystick() {
  const base = els.joystickBase;
  const stick = els.joystickStick;
  if (!base || !stick) return;

  const maxRadius = 45; // Max displacement in pixels
  let isDragging = false;

  function onPointerMove(e) {
    if (!isDragging) return;
    const rect = base.getBoundingClientRect();
    const centerX = rect.left + rect.width / 2;
    const centerY = rect.top + rect.height / 2;

    const clientX = e.touches ? e.touches[0].clientX : e.clientX;
    const clientY = e.touches ? e.touches[0].clientY : e.clientY;

    let dx = clientX - centerX;
    let dy = clientY - centerY;

    const distance = Math.sqrt(dx * dx + dy * dy);
    if (distance > maxRadius) {
      dx = (dx / distance) * maxRadius;
      dy = (dy / distance) * maxRadius;
    }

    stick.style.transform = `translate(${dx}px, ${dy}px)`;

    // Map: dy < 0 is forward (+linear), dx > 0 is turn right (-angular)
    const normLinear = -(dy / maxRadius);
    const normAngular = -(dx / maxRadius);

    const lin = normLinear * state.linearSpeed;
    const ang = normAngular * state.angularSpeed;

    startTeleopLoop(lin, ang);
  }

  function onPointerUp() {
    if (!isDragging) return;
    isDragging = false;
    stick.style.transform = 'translate(0px, 0px)';
    stopTeleopLoop();
    window.removeEventListener('mousemove', onPointerMove);
    window.removeEventListener('mouseup', onPointerUp);
    window.removeEventListener('touchmove', onPointerMove);
    window.removeEventListener('touchend', onPointerUp);
  }

  function onPointerDown(e) {
    isDragging = true;
    onPointerMove(e);
    window.addEventListener('mousemove', onPointerMove);
    window.addEventListener('mouseup', onPointerUp);
    window.addEventListener('touchmove', onPointerMove, { passive: false });
    window.addEventListener('touchend', onPointerUp);
  }

  base.addEventListener('mousedown', onPointerDown);
  base.addEventListener('touchstart', onPointerDown, { passive: false });
}

// Directional D-Pad Handler
function initDPad() {
  const buttons = [
    { id: 'btnForward', lin: 1, ang: 0 },
    { id: 'btnBackward', lin: -1, ang: 0 },
    { id: 'btnRotateLeft', lin: 0, ang: 1.0 },
    { id: 'btnRotateRight', lin: 0, ang: -1.0 },
    { id: 'btnTurnLeft', lin: 0, ang: 1.0 },
    { id: 'btnTurnRight', lin: 0, ang: -1.0 },
    { id: 'btnStop', lin: 0, ang: 0 }
  ];

  buttons.forEach(({ id, lin, ang }) => {
    const btn = document.getElementById(id);
    if (!btn) return;

    const press = (e) => {
      e.preventDefault();
      btn.classList.add('active');
      if (id === 'btnStop') {
        stopTeleopLoop();
      } else {
        startTeleopLoop(lin * state.linearSpeed, ang * state.angularSpeed);
      }
    };

    const release = (e) => {
      e.preventDefault();
      btn.classList.remove('active');
      stopTeleopLoop();
    };

    btn.addEventListener('mousedown', press);
    btn.addEventListener('mouseup', release);
    btn.addEventListener('mouseleave', release);
    btn.addEventListener('touchstart', press, { passive: false });
    btn.addEventListener('touchend', release);
  });
}

// Keyboard WASD Controls
function initKeyboard() {
  const activeKeys = new Set();

  window.addEventListener('keydown', (e) => {
    if (['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement.tagName)) return;
    const key = e.key.toLowerCase();

    if (['w', 's', 'a', 'd', 'q', 'e', ' ', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'].includes(key)) {
      e.preventDefault();
      activeKeys.add(key);
      updateKeyboardVelocity();
    }
  });

  window.addEventListener('keyup', (e) => {
    const key = e.key.toLowerCase();
    if (activeKeys.has(key)) {
      activeKeys.delete(key);
      updateKeyboardVelocity();
    }
  });

  function updateKeyboardVelocity() {
    if (activeKeys.size === 0 || activeKeys.has(' ')) {
      stopTeleopLoop();
      return;
    }

    let lin = 0;
    let ang = 0;

    if (activeKeys.has('w') || activeKeys.has('arrowup')) lin += state.linearSpeed;
    if (activeKeys.has('s') || activeKeys.has('arrowdown')) lin -= state.linearSpeed;
    if (activeKeys.has('a') || activeKeys.has('arrowleft')) ang += state.angularSpeed;
    if (activeKeys.has('d') || activeKeys.has('arrowright')) ang -= state.angularSpeed;
    if (activeKeys.has('q')) ang += state.angularSpeed * 1.2;
    if (activeKeys.has('e')) ang -= state.angularSpeed * 1.2;

    startTeleopLoop(lin, ang);
  }
}

// Fullscreen Video
function initVideoControls() {
  if (els.fullscreenVideoBtn && els.videoContainer) {
    els.fullscreenVideoBtn.addEventListener('click', () => {
      if (!document.fullscreenElement) {
        els.videoContainer.requestFullscreen().catch(() => {});
      } else {
        document.exitFullscreen().catch(() => {});
      }
    });
  }
}

// -----------------------------------------------------------------------------
// Process Management (Base, SLAM, Nav2)
// -----------------------------------------------------------------------------
function initProcessControls() {
  // Base
  if (els.btnStartBase) {
    els.btnStartBase.addEventListener('click', () => {
      const args = {
        use_camera: els.optCamera ? els.optCamera.checked.toString() : 'true',
        use_livox: els.optLivox ? els.optLivox.checked.toString() : 'true',
        use_witmotion: els.optImu ? els.optImu.checked.toString() : 'true',
        use_gps: els.optGps ? els.optGps.checked.toString() : 'false'
      };
      startProcess('robot_base', args);
    });
  }
  if (els.btnStopBase) {
    els.btnStopBase.addEventListener('click', () => stopProcess('robot_base'));
  }

  // SLAM
  if (els.btnStartMapping) {
    els.btnStartMapping.addEventListener('click', () => startProcess('mapping', {}));
  }
  if (els.btnStopMapping) {
    els.btnStopMapping.addEventListener('click', () => stopProcess('mapping'));
  }

  // Nav2
  if (els.btnStartNavigation) {
    els.btnStartNavigation.addEventListener('click', () => {
      const selectedMap = els.navMapSelect ? els.navMapSelect.value : '';
      startProcess('navigation', { map: selectedMap });
      showToast(`🚀 Starting Nav2 Autonomous Navigation...`, 2500, 'info');
    });
  }
  if (els.btnStopNavigation) {
    els.btnStopNavigation.addEventListener('click', () => stopProcess('navigation'));
  }
}

function startProcess(name, args = {}) {
  if (name === 'mapping') {
    // Enforce 3D SLAM default settings: 0.22 m/s linear, 0.35 rad/s angular, and acceleration profile
    setSlamDefaultSpeeds();
  }
  fetch(`/api/processes/${name}/start`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(args)
  })
    .then(r => r.json())
    .then(data => {
      showToast(data.message, data.success ? 2500 : 4000, data.success ? 'success' : 'error');
      pollProcesses();
    })
    .catch(err => {
      showToast('❌ Failed to start ' + name + ': ' + err, 4000, 'error');
    });
}

function stopProcess(name) {
  fetch(`/api/processes/${name}/stop`, { method: 'POST' })
    .then(r => r.json())
    .then(data => {
      showToast(data.message, data.success ? 2500 : 4000, data.success ? 'info' : 'error');
      if (name === 'mapping' || name === 'navigation') {
        clearActiveMap();
      }
      pollProcesses();
    })
    .catch(err => {
      showToast('❌ Failed to stop ' + name + ': ' + err, 4000, 'error');
    });
}

function clearActiveMap() {
  state.mapImage = null;
  state.mapMetadata = null;
  state.plannedPath = [];
  if (els.mapCanvas) {
    const ctx = els.mapCanvas.getContext('2d');
    ctx.clearRect(0, 0, els.mapCanvas.width, els.mapCanvas.height);
    renderMap();
  }
  if (state.viewport3d) {
    state.viewport3d.clearMap();
  }
  clearRvizFrame();
  showToast('🗺 Active map and maps manager frame cleared.', 2500, 'info');
}

let isPollingProcesses = false;
function pollProcesses() {
  if (isPollingProcesses) return;
  isPollingProcesses = true;
  fetchWithTimeout('/api/processes', {}, 3000)
    .then(r => r.json())
    .then(status => {
      isPollingProcesses = false;
      updateProcessBadge('robot_base', status.robot_base, els.btnStartBase, els.btnStopBase, els.statusBase);
      updateProcessBadge('mapping', status.mapping, els.btnStartMapping, els.btnStopMapping, els.statusMapping);
      updateProcessBadge('navigation', status.navigation, els.btnStartNavigation, els.btnStopNavigation, els.statusNavigation);

      const isMapping = !!(status.mapping && status.mapping.running);
      updateInitialPoseAvailability(isMapping);
    })
    .catch(() => {
      isPollingProcesses = false;
    });
}

function updateInitialPoseAvailability(isMapping) {
  state.isMapping = isMapping;
  if (!els.toolInitialPose) return;

  if (isMapping) {
    els.toolInitialPose.disabled = true;
    els.toolInitialPose.classList.add('disabled-tool');
    els.toolInitialPose.title = 'Initial Pose is disabled during SLAM Mapping (Robot pose is auto-tracked from origin)';
    if (state.mapMode === 'initial_pose') {
      setMapMode('pan');
      showToast('ℹ️ Initial Pose is disabled during SLAM Mapping. Switched to Pan & Zoom mode.', 3000, 'info');
    }
  } else {
    els.toolInitialPose.disabled = false;
    els.toolInitialPose.classList.remove('disabled-tool');
    els.toolInitialPose.title = '2D Pose Estimate (Click & drag to set initial robot pose for AMCL)';
  }
}

function updateProcessBadge(name, info, btnStart, btnStop, badge) {
  if (!info || !badge) return;
  if (info.running) {
    badge.className = 'badge badge-running';
    badge.textContent = `RUNNING (${info.uptime_sec}s)`;
    if (btnStart) btnStart.classList.add('hidden');
    if (btnStop) btnStop.classList.remove('hidden');
  } else {
    badge.className = 'badge badge-stopped';
    badge.textContent = 'STOPPED';
    if (btnStart) btnStart.classList.remove('hidden');
    if (btnStop) btnStop.classList.add('hidden');
  }
}

// -----------------------------------------------------------------------------
// EMERGENCY STOP WARNING OVERLAY (The only system warning shown)
// -----------------------------------------------------------------------------
function showEstopWarning(hwEstop = false, guiEstop = state.guiEstopActive) {
  const overlay = document.getElementById('estopWarning');
  if (!overlay) return;

  const titleEl = document.getElementById('estopWarningTitle');
  const causeEl = document.getElementById('estopCauseText');
  const actionEl = document.getElementById('estopActionText');
  const releaseBtn = document.getElementById('btnEstopRelease');

  if (hwEstop && guiEstop) {
    if (titleEl) titleEl.textContent = 'HARDWARE & SOFTWARE E-STOP ACTIVE';
    if (causeEl) causeEl.innerHTML = 'Both the <strong>Hardware Emergency Stop</strong> and <strong>Software Emergency Stop</strong> are currently active.';
    if (actionEl) actionEl.innerHTML = '🔓 <strong>Release Action:</strong> Release the physical E-Stop button clockwise AND click Release E-Stop below.';
    if (releaseBtn) releaseBtn.style.display = '';
  } else if (hwEstop) {
    if (titleEl) titleEl.textContent = 'HARDWARE EMERGENCY STOP PRESSED';
    if (causeEl) causeEl.innerHTML = 'The physical <strong>Hardware Emergency Stop</strong> button is currently <strong>pressed / active</strong>.';
    if (actionEl) actionEl.innerHTML = '🔓 <strong>Release Action:</strong> Turn/release the physical E-Stop mushroom button clockwise to resume.';
    if (releaseBtn) releaseBtn.style.display = 'none';
  } else {
    if (titleEl) titleEl.textContent = 'SOFTWARE EMERGENCY STOP PRESSED';
    if (causeEl) causeEl.innerHTML = 'The <strong>Software Emergency Stop</strong> button is currently <strong>active</strong>.';
    if (actionEl) actionEl.innerHTML = '🔓 <strong>Release Action:</strong> Click Release E-Stop below to resume operation.';
    if (releaseBtn) releaseBtn.style.display = '';
  }

  overlay.classList.add('active');
  document.body.classList.add('estop-active');

  const dismissBtn = document.getElementById('btnEstopDismiss');
  if (dismissBtn && !dismissBtn._wired) {
    dismissBtn._wired = true;
    dismissBtn.addEventListener('click', () => {
      state._estopWarningDismissed = true;
      hideEstopWarning();
      showToast('⚠️ E-Stop warning dismissed', 3000);
    });
  }

  if (releaseBtn && !releaseBtn._wired) {
    releaseBtn._wired = true;
    releaseBtn.addEventListener('click', () => {
      fetch('/api/estop/release', { method: 'POST' })
        .then(r => r.json())
        .then(() => {
          state.guiEstopActive = false;
          if (state._prevHwEstopPressed) {
            showEstopWarning(true, false);
            showToast('⚠️ Software E-Stop released, but Hardware E-Stop is still pressed!', 4000, 'error');
          } else {
            state._estopWarningDismissed = false;
            hideEstopWarning();
            showToast('✅ Emergency Stop released', 3000);
          }
        })
        .catch(() => showToast('Failed to release Emergency Stop'));
    });
  }
}

function hideEstopWarning() {
  const overlay = document.getElementById('estopWarning');
  if (overlay) overlay.classList.remove('active');
  document.body.classList.remove('estop-active');
}

// -----------------------------------------------------------------------------
// GPS Outdoor Map (Leaflet / OpenStreetMap)
// -----------------------------------------------------------------------------
function initGpsMap() {
  if (state.gpsMapInitialized) return;
  if (typeof L === 'undefined') return;
  state.gpsMapInitialized = true;

  const map = L.map('gpsLeafletMap', {
    center: [20.5937, 78.9629], // Default: center of India — will move on first GPS fix
    zoom: 18,
    zoomControl: true
  });

  // OpenStreetMap tile layer
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxZoom: 21,
    attribution: '© <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors'
  }).addTo(map);

  // Robot marker (custom)
  const robotIcon = L.divIcon({
    html: '<div style="width:20px;height:20px;border-radius:50%;background:#00b4d8;border:3px solid #fff;box-shadow:0 0 8px rgba(0,180,216,0.8);"></div>',
    iconSize: [20, 20],
    iconAnchor: [10, 10],
    className: ''
  });

  const marker = L.marker([20.5937, 78.9629], { icon: robotIcon })
    .addTo(map)
    .bindPopup('<b>🤖 AMR Robot</b><br>GPS Position');

  // Trail polyline
  const trail = L.polyline([], {
    color: '#00b4d8',
    weight: 2,
    opacity: 0.7
  }).addTo(map);

  state.gpsMap = map;
  state.gpsMarker = marker;
  state.gpsTrail = trail;
  state.gpsTrailCoords = [];

  // Add a "Clear Trail" button control
  const ClearTrailControl = L.Control.extend({
    options: { position: 'topright' },
    onAdd: function() {
      const btn = L.DomUtil.create('button', '');
      btn.innerHTML = '🗑 Clear Trail';
      btn.style.cssText = 'background:#1a2235;color:#fff;border:1px solid #00b4d8;padding:6px 12px;border-radius:5px;cursor:pointer;font-size:12px;';
      L.DomEvent.on(btn, 'click', function() {
        state.gpsTrailCoords = [];
        if (state.gpsTrail) state.gpsTrail.setLatLngs([]);
        showToast('GPS trail cleared.');
      });
      return btn;
    }
  });
  new ClearTrailControl().addTo(map);

  // Add "Center on Robot" button
  const CenterControl = L.Control.extend({
    options: { position: 'topright' },
    onAdd: function() {
      const btn = L.DomUtil.create('button', '');
      btn.innerHTML = '🎯 Center Robot';
      btn.style.cssText = 'background:#1a2235;color:#fff;border:1px solid #00b4d8;padding:6px 12px;border-radius:5px;cursor:pointer;font-size:12px;margin-bottom:4px;display:block;';
      L.DomEvent.on(btn, 'click', function() {
        if (state.gpsMarker) {
          map.setView(state.gpsMarker.getLatLng(), map.getZoom());
        }
      });
      return btn;
    }
  });
  new CenterControl().addTo(map);
}

function updateGpsMap(lat, lon, gpsStatus) {
  // Update the GPS tab badge and coordinates display
  const badge = document.getElementById('gpsMapFixBadge');
  const coords = document.getElementById('gpsMapCoords');
  if (badge) {
    if (gpsStatus >= 0 && lat !== null && lon !== null) {
      badge.className = 'badge badge-running';
      badge.textContent = `Fix OK (${gpsStatus})`;
    } else {
      badge.className = 'badge badge-stopped';
      badge.textContent = 'No Signal';
    }
  }
  if (coords && lat !== null && lon !== null) {
    coords.textContent = `Lat: ${lat.toFixed(6)} | Lon: ${lon.toFixed(6)}`;
  }

  if (!state.gpsMapInitialized || !state.gpsMap || lat === null || lon === null) return;

  const latlng = [lat, lon];

  // Update marker position
  state.gpsMarker.setLatLng(latlng);
  state.gpsMarker.setPopupContent(`<b>🤖 AMR Robot</b><br>Lat: ${lat.toFixed(6)}<br>Lon: ${lon.toFixed(6)}<br>Fix: ${gpsStatus >= 0 ? 'OK (' + gpsStatus + ')' : 'No Signal'}`);

  // Add to trail (limit to last 500 points)
  state.gpsTrailCoords.push(latlng);
  if (state.gpsTrailCoords.length > 500) {
    state.gpsTrailCoords.shift();
  }
  state.gpsTrail.setLatLngs(state.gpsTrailCoords);

  // If this is the first fix, center the map on the robot
  if (state.gpsTrailCoords.length === 1) {
    state.gpsMap.setView(latlng, 19);
  }
}

// -----------------------------------------------------------------------------
// Telemetry Poller
// -----------------------------------------------------------------------------
let isPollingTelemetry = false;
let consecutiveTelemetryErrors = 0;

function _updateConnectionStatus(isOnline) {
  const el = document.getElementById('connectionStatus');
  if (!el) return;
  if (isOnline) {
    consecutiveTelemetryErrors = 0;
    el.innerHTML = '<span class="status-dot online"></span><span class="status-label">ONLINE</span>';
  } else {
    consecutiveTelemetryErrors++;
    // Threshold of 5 consecutive failed telemetry frames (~1.5s - 2s of continuous silence)
    // prevents annoying UI flickering on minor Wi-Fi jitter
    if (consecutiveTelemetryErrors >= 5) {
      el.innerHTML = '<span class="status-dot" style="background:#ef4444;box-shadow:0 0 6px #ef4444;"></span><span class="status-label" style="color:#ef4444;">RECONNECTING...</span>';
    }
  }
}

function pollTelemetry() {
  if (isPollingTelemetry) return;
  isPollingTelemetry = true;

  fetchWithTimeout('/api/telemetry', {}, 4000)
    .then(r => {
      if (!r.ok) throw new Error(`HTTP ${r.status}`);
      return r.json();
    })
    .then(data => {
      isPollingTelemetry = false;
      _updateConnectionStatus(true);
      // Robot Pose
      state.robotPose.x = data.map_x !== undefined ? data.map_x : data.odom_x;
      state.robotPose.y = data.map_y !== undefined ? data.map_y : data.odom_y;
      state.robotPose.yaw = data.map_yaw !== undefined ? data.map_yaw : data.odom_yaw;

      if (els.telemX) els.telemX.innerHTML = `${data.odom_x.toFixed(2)} <small>m</small>`;
      if (els.telemY) els.telemY.innerHTML = `${data.odom_y.toFixed(2)} <small>m</small>`;
      const deg = (state.robotPose.yaw * (180 / Math.PI)).toFixed(1);
      if (els.telemYaw) els.telemYaw.textContent = `${deg}°`;

      if (els.telemLinVel) els.telemLinVel.innerHTML = `${data.linear_vel.toFixed(2)} <small>m/s</small>`;
      if (els.telemAngVel) els.telemAngVel.innerHTML = `${data.angular_vel.toFixed(2)} <small>rad/s</small>`;

      // Velocity Tab Readouts
      const vCmdLin = document.getElementById('velCmdLinReadout');
      const vCmdAng = document.getElementById('velCmdAngReadout');
      const vOdomLin = document.getElementById('velOdomLinReadout');
      const vOdomAng = document.getElementById('velOdomAngReadout');
      if (vCmdLin) vCmdLin.innerHTML = `${state.currentCmd.linear.toFixed(3)} <small>m/s</small>`;
      if (vCmdAng) vCmdAng.innerHTML = `${state.currentCmd.angular.toFixed(3)} <small>rad/s</small>`;
      if (vOdomLin) vOdomLin.innerHTML = `${(data.linear_vel || 0.0).toFixed(3)} <small>m/s</small>`;
      if (vOdomAng) vOdomAng.innerHTML = `${(data.angular_vel || 0.0).toFixed(3)} <small>rad/s</small>`;

      if (els.telemLat) els.telemLat.textContent = data.gps_lat !== null ? data.gps_lat.toFixed(6) : '--';
      if (els.telemLon) els.telemLon.textContent = data.gps_lon !== null ? data.gps_lon.toFixed(6) : '--';
      if (els.telemGpsFix) {
        els.telemGpsFix.textContent = data.gps_status >= 0 ? `Fix OK (${data.gps_status})` : 'No Signal';
      }

      // Camera badge
      if (els.cameraBadge) {
        if (data.camera_active) {
          els.cameraBadge.className = 'badge badge-running';
          els.cameraBadge.textContent = 'LIVE';
        } else {
          els.cameraBadge.className = 'badge badge-stopped';
          els.cameraBadge.textContent = 'OFFLINE';
        }
      }

      // Odom badge
      if (els.odomBadge) {
        if (data.odom_active) {
          els.odomBadge.className = 'badge badge-running';
          els.odomBadge.textContent = 'ODOM ACTIVE';
        } else {
          els.odomBadge.className = 'badge badge-stopped';
          els.odomBadge.textContent = 'NO ODOM';
        }
      }

      // Frame Alignment Status & Badge (map ↔ odom ↔ base_link)
      const isAmclAligned = (data.has_amcl_pose === true);
      const isMappingActive = (data.slam_active === true || (els.statusMapping && els.statusMapping.textContent.includes('RUNNING')));
      const isFrameAligned = isAmclAligned || isMappingActive;

      if (els.frameAlignmentStatus) {
        if (isFrameAligned) {
          els.frameAlignmentStatus.className = 'badge badge-running';
          els.frameAlignmentStatus.textContent = isAmclAligned ? '🟢 Local Frame: Aligned' : '🟢 SLAM Active: Aligned';
        } else {
          els.frameAlignmentStatus.className = 'badge badge-warning';
          els.frameAlignmentStatus.textContent = '🟡 Local Frame: Unaligned';
        }
      }

      if (els.frameAlignmentPill && els.alignmentText) {
        if (isFrameAligned) {
          els.frameAlignmentPill.classList.add('aligned');
          els.alignmentText.textContent = isAmclAligned
            ? '🟢 Local Frame (base_link) Aligned & Tracking | map ↔ odom locked'
            : '🟢 SLAM Local Frame Active & Mapping';
        } else {
          els.frameAlignmentPill.classList.remove('aligned');
          els.alignmentText.textContent = '🟡 Local Frame: Unaligned — Drag 📍 Initial Pose to align robot with map';
        }
      }

      // ----------------------------------------------------------------
      // Hardware Interlock Status & E-STOP Updates: Teensy connection + EM
      // ----------------------------------------------------------------
      const teensyOnline    = data.teensy_active === true;
      const hwEstopPressed  = (data.hw_emergency_stop === true || Number(data.teensy_em) === 1);
      const guiEstopPressed = (data.gui_emergency_stop === true || state.guiEstopActive === true);
      const isEstopPressed  = (data.emergency_stop === true || hwEstopPressed || guiEstopPressed);

      const estopLabel = (hwEstopPressed && guiEstopPressed)
        ? 'HW + GUI E-STOP'
        : (hwEstopPressed ? 'HARDWARE E-STOP' : 'SOFTWARE E-STOP');

      // Update Teensy Hardware Interlock status badge
      if (els.telemHwSafety) {
        if (isEstopPressed) {
          els.telemHwSafety.innerHTML = `<span class="badge badge-danger">🛑 ${estopLabel} PRESSED</span>`;
        } else if (!teensyOnline) {
          els.telemHwSafety.innerHTML = '<span class="badge" style="background:#555;">⚡ Standby (Bridge Offline)</span>';
        } else {
          els.telemHwSafety.innerHTML = '<span class="badge badge-running">✅ NORMAL (Drivers ON)</span>';
        }
      }

      // Update E-STOP status (explicitly showing whether it is OFF or ON)
      if (els.telemEstopStatus) {
        if (isEstopPressed) {
          els.telemEstopStatus.innerHTML = `<span class="badge badge-danger" style="animation: alm-pulse 0.6s infinite;">🛑 ${estopLabel}: PRESSED</span>`;
        } else {
          els.telemEstopStatus.innerHTML = '<span class="badge badge-running">✅ E-STOP: RELEASED (Normal)</span>';
        }
      }

      // Update Teensy connection badge
      if (els.teensyConnBadge) {
        if (teensyOnline) {
          els.teensyConnBadge.className = 'badge badge-running';
          els.teensyConnBadge.textContent = '⚡ Online';
        } else {
          els.teensyConnBadge.className = 'badge badge-stopped';
          els.teensyConnBadge.textContent = '⚡ Offline';
        }
      }

      // E-Stop LED uses orange/red when active
      if (els.almLedEM) {
        els.almLedEM.classList.remove('alm-ok', 'alm-fault', 'alm-em', 'alm-em-active', 'alm-offline');
        if (isEstopPressed) {
          els.almLedEM.classList.add('alm-em-active');
        } else if (!teensyOnline) {
          els.almLedEM.classList.add('alm-offline');
        } else {
          els.almLedEM.classList.add('alm-em');  // grey = not pressed / normal
        }
      }

      // Toast notifications for Hardware E-Stop transitions
      if (hwEstopPressed && !state._prevHwEstopPressed) {
        state._estopWarningDismissed = false;
        resetTeleop();
        showToast('🛑 HARDWARE EMERGENCY STOP PRESSED: Motors halted!', 5000, 'error');
      } else if (!hwEstopPressed && state._prevHwEstopPressed) {
        showToast('✅ Hardware Emergency Stop released', 3000);
      }
      state._prevHwEstopPressed = hwEstopPressed;

      // ----------------------------------------------------------------
      // E-STOP Warning Overlay
      // Shows when physical Hardware E-Stop (EM=1) or Software E-Stop is pressed
      // Auto-hides when both are released.
      // ----------------------------------------------------------------
      if (isEstopPressed) {
        if (!state._estopWarningDismissed) {
          showEstopWarning(hwEstopPressed, guiEstopPressed);
        }
      } else {
        hideEstopWarning();
        state._estopWarningDismissed = false;
        state.guiEstopActive = false;
      }

      // Sync consolidated waypoint status from telemetry
      if (data.waypoint_status && typeof applyWaypointData === 'function') {
        applyWaypointData(data.waypoint_status);
      }

      // Repaint map canvas and 3D viewport with updated robot pose
      if (state.activeTab === 'tab-map') {
        if (state.viewDimension === '2d') {
          requestMapRender();
        }
        if (state.viewport3d) {
          state.viewport3d.updateRobotPose(state.robotPose.x, state.robotPose.y, state.robotPose.yaw);
        }
      }

      // Update GPS outdoor map if on that tab
      updateGpsMap(data.gps_lat, data.gps_lon, data.gps_status);
    })
    .catch(() => {
      isPollingTelemetry = false;
      _updateConnectionStatus(false);
    });
}

// -----------------------------------------------------------------------------
// Interactive Map Viewport & Tools
// -----------------------------------------------------------------------------
function initMapCanvas() {
  // Tools (pan, nav goal, initial pose, waypoint, reset cam, save)
  if (els.toolPan) els.toolPan.addEventListener('click', () => setMapMode('pan'));
  if (els.toolGoal) els.toolGoal.addEventListener('click', () => setMapMode('goal'));
  if (els.toolInitialPose) {
    els.toolInitialPose.addEventListener('click', () => {
      if (state.isMapping) {
        showToast('⚠️ Initial Pose is disabled during SLAM Mapping. Robot pose is automatically tracked from origin.', 3000, 'warning');
        return;
      }
      setMapMode('initial_pose');
    });
  }
  if (els.toolWaypoint) els.toolWaypoint.addEventListener('click', () => setMapMode('waypoint'));
  if (els.toolHome) els.toolHome.addEventListener('click', () => setMapMode('home'));
  if (els.btnGoHome) els.btnGoHome.addEventListener('click', () => goHome());
  if (els.btnResetView) els.btnResetView.addEventListener('click', centerOnRobot);

  if (els.btnSaveQuickMap) {
    els.btnSaveQuickMap.addEventListener('click', () => {
      const name = prompt('Enter map name:', `map_${Date.now()}`);
      if (name) {
        saveMap(name);
      }
    });
  }

  window.addEventListener('resize', () => {
    if (state.viewport3d) state.viewport3d.onResize();
    resizeCanvas();
  });

  const canvas = els.mapCanvas;
  const viewport = els.canvasViewport;
  if (!canvas || !viewport) return;

  // Pan & Zoom events (Mouse Wheel)
  viewport.addEventListener('wheel', (e) => {
    e.preventDefault();
    const zoomFactor = e.deltaY < 0 ? 1.15 : 0.85;
    const newZoom = Math.max(0.2, Math.min(10.0, state.zoom * zoomFactor));

    // Zoom centered on mouse
    const rect = canvas.getBoundingClientRect();
    const mouseX = e.clientX - rect.left;
    const mouseY = e.clientY - rect.top;

    state.pan.x = mouseX - (mouseX - state.pan.x) * (newZoom / state.zoom);
    state.pan.y = mouseY - (mouseY - state.pan.y) * (newZoom / state.zoom);
    state.zoom = newZoom;

    renderMap();
  }, { passive: false });

  // Mouse drag events
  viewport.addEventListener('mousedown', (e) => {
    const rect = canvas.getBoundingClientRect();
    const mouseX = e.clientX - rect.left;
    const mouseY = e.clientY - rect.top;

    if (state.mapMode === 'pan') {
      state.isPanning = true;
      state.startPan = { x: mouseX - state.pan.x, y: mouseY - state.pan.y };
    } else if (state.mapMode === 'goal' || state.mapMode === 'initial_pose' || state.mapMode === 'waypoint') {
      state.dragStartGoal = { x: mouseX, y: mouseY };
    }
  });

  window.addEventListener('mousemove', (e) => {
    const rect = canvas.getBoundingClientRect();
    const mouseX = e.clientX - rect.left;
    const mouseY = e.clientY - rect.top;

    if (state.isPanning && state.mapMode === 'pan') {
      state.pan.x = mouseX - state.startPan.x;
      state.pan.y = mouseY - state.startPan.y;
      requestMapRender();
    } else if (state.dragStartGoal && (state.mapMode === 'goal' || state.mapMode === 'initial_pose' || state.mapMode === 'waypoint')) {
      state.dragCurrentPos = { x: mouseX, y: mouseY };
      const dx = mouseX - state.dragStartGoal.x;
      const dy = mouseY - state.dragStartGoal.y;
      if (Math.hypot(dx, dy) >= 6) {
        const liveYaw = Math.atan2(-dy, dx);
        if (state.mapMode === 'initial_pose') {
          const worldCoords = screenToWorld(state.dragStartGoal.x, state.dragStartGoal.y);
          if (worldCoords) {
            state.initialPoseCandidate.x = worldCoords.x;
            state.initialPoseCandidate.y = worldCoords.y;
          }
          state.initialPoseCandidate.yaw = liveYaw;
        }
      }
      requestMapRender();
    }
  });

  window.addEventListener('mouseup', (e) => {
    if (state.isPanning) {
      state.isPanning = false;
    }

    if (state.dragStartGoal && (state.mapMode === 'goal' || state.mapMode === 'initial_pose' || state.mapMode === 'waypoint')) {
      const rect = canvas.getBoundingClientRect();
      const mouseX = e.clientX - rect.left;
      const mouseY = e.clientY - rect.top;

      const dx = mouseX - state.dragStartGoal.x;
      const dy = mouseY - state.dragStartGoal.y;
      let yaw = Math.atan2(-dy, dx); // Canvas dy is inverted
      if (Math.hypot(dx, dy) < 8) {
        yaw = state.initialPoseCandidate ? state.initialPoseCandidate.yaw : (state.robotPose ? (state.robotPose.yaw || 0) : 0);
      }

      const worldCoords = screenToWorld(state.dragStartGoal.x, state.dragStartGoal.y);
      state.dragStartGoal = null;
      state.dragCurrentPos = null;

      if (worldCoords) {
        if (state.mapMode === 'goal') {
          sendNavGoal(worldCoords.x, worldCoords.y, yaw);
          state.goalMarker = { x: worldCoords.x, y: worldCoords.y, yaw: yaw };
          setMapMode('pan');
        } else if (state.mapMode === 'initial_pose') {
          state.initialPoseCandidate = { x: worldCoords.x, y: worldCoords.y, yaw: yaw };
          sendInitialPose(worldCoords.x, worldCoords.y, yaw, true);
          setMapMode('pan');
          renderMap();
          return;
        } else if (state.mapMode === 'waypoint') {
          addWaypointToQueue(worldCoords.x, worldCoords.y, yaw);
          renderMap();
          return;
        }
      } else {
        if (state.mapMode === 'waypoint') {
          showToast('⚠️ Cannot add waypoint: No active map loaded. Start SLAM or Navigation first, or use 📍 + Robot Pose.', 3500, 'warning');
        } else if (state.mapMode === 'goal') {
          showToast('⚠️ Cannot set goal: No active map loaded.', 3500, 'warning');
        } else if (state.mapMode === 'initial_pose') {
          showToast('⚠️ Cannot set initial pose: No active map loaded.', 3500, 'warning');
        }
      }
      renderMap();
    }
  });

  // Mobile Touch Support
  viewport.addEventListener('touchstart', (e) => {
    if (e.touches.length === 1) {
      const touch = e.touches[0];
      const rect = canvas.getBoundingClientRect();
      const touchX = touch.clientX - rect.left;
      const touchY = touch.clientY - rect.top;

      if (state.mapMode === 'pan') {
        state.isPanning = true;
        state.startPan = { x: touchX - state.pan.x, y: touchY - state.pan.y };
      } else if (state.mapMode === 'goal' || state.mapMode === 'initial_pose' || state.mapMode === 'waypoint') {
        state.dragStartGoal = { x: touchX, y: touchY };
        state.dragCurrentPos = { x: touchX, y: touchY };
      }
    }
  }, { passive: false });

  viewport.addEventListener('touchmove', (e) => {
    if (e.touches.length === 1) {
      e.preventDefault();
      const touch = e.touches[0];
      const rect = canvas.getBoundingClientRect();
      const touchX = touch.clientX - rect.left;
      const touchY = touch.clientY - rect.top;

      if (state.isPanning && state.mapMode === 'pan') {
        state.pan.x = touchX - state.startPan.x;
        state.pan.y = touchY - state.startPan.y;
        requestMapRender();
      } else if (state.dragStartGoal && (state.mapMode === 'goal' || state.mapMode === 'initial_pose' || state.mapMode === 'waypoint')) {
        state.dragCurrentPos = { x: touchX, y: touchY };
        const dx = touchX - state.dragStartGoal.x;
        const dy = touchY - state.dragStartGoal.y;
        if (Math.hypot(dx, dy) >= 6) {
          const liveYaw = Math.atan2(-dy, dx);
          if (state.mapMode === 'initial_pose') {
            const worldCoords = screenToWorld(state.dragStartGoal.x, state.dragStartGoal.y);
            if (worldCoords) {
              state.initialPoseCandidate.x = worldCoords.x;
              state.initialPoseCandidate.y = worldCoords.y;
            }
            state.initialPoseCandidate.yaw = liveYaw;
          }
        }
        requestMapRender();
      }
    }
  }, { passive: false });

  viewport.addEventListener('touchend', (e) => {
    if (state.isPanning) {
      state.isPanning = false;
    }

    if (state.dragStartGoal && (state.mapMode === 'goal' || state.mapMode === 'initial_pose' || state.mapMode === 'waypoint')) {
      const touch = e.changedTouches[0];
      const rect = canvas.getBoundingClientRect();
      const touchX = touch.clientX - rect.left;
      const touchY = touch.clientY - rect.top;

      const dx = touchX - state.dragStartGoal.x;
      const dy = touchY - state.dragStartGoal.y;
      let yaw = Math.atan2(-dy, dx);
      if (Math.hypot(dx, dy) < 8) {
        yaw = state.initialPoseCandidate ? state.initialPoseCandidate.yaw : (state.robotPose ? (state.robotPose.yaw || 0) : 0);
      }

      const worldCoords = screenToWorld(state.dragStartGoal.x, state.dragStartGoal.y);
      state.dragStartGoal = null;
      state.dragCurrentPos = null;

      if (worldCoords) {
        if (state.mapMode === 'goal') {
          sendNavGoal(worldCoords.x, worldCoords.y, yaw);
          state.goalMarker = { x: worldCoords.x, y: worldCoords.y, yaw: yaw };
          setMapMode('pan');
        } else if (state.mapMode === 'initial_pose') {
          state.initialPoseCandidate = { x: worldCoords.x, y: worldCoords.y, yaw: yaw };
          sendInitialPose(worldCoords.x, worldCoords.y, yaw, true);
          setMapMode('pan');
          renderMap();
          return;
        } else if (state.mapMode === 'waypoint') {
          addWaypointToQueue(worldCoords.x, worldCoords.y, yaw);
          renderMap();
          return;
        }
      } else {
        if (state.mapMode === 'waypoint') {
          showToast('⚠️ Cannot add waypoint: No active map loaded. Start SLAM or Navigation first, or tap 📍 + Robot Pose.', 3500, 'warning');
        }
      }
      renderMap();
    }
  });
}

function getCardinalDirection(yawRad) {
  let deg = (yawRad * 180 / Math.PI) % 360;
  if (deg < 0) deg += 360;
  if (deg >= 337.5 || deg < 22.5) return 'East (+X)';
  if (deg >= 22.5 && deg < 67.5) return 'North-East';
  if (deg >= 67.5 && deg < 112.5) return 'North (+Y)';
  if (deg >= 112.5 && deg < 157.5) return 'North-West';
  if (deg >= 157.5 && deg < 202.5) return 'West (-X)';
  if (deg >= 202.5 && deg < 247.5) return 'South-West';
  if (deg >= 247.5 && deg < 292.5) return 'South (-Y)';
  return 'South-East';
}

function resizeCanvas() {
  const canvas = els.mapCanvas;
  const viewport = els.canvasViewport;
  if (!canvas || !viewport) return;
  canvas.width = viewport.clientWidth;
  canvas.height = viewport.clientHeight;
  renderMap();
}

function setMapMode(mode) {
  if (mode === 'initial_pose' && state.isMapping) {
    showToast('⚠️ Initial Pose is disabled during SLAM Mapping. Robot pose is automatically localized by SLAM.', 3000, 'warning');
    mode = 'pan';
  }
  if (mode === 'waypoint' && state.wpMissionStatus === 'running') {
    showToast('⚠️ Waypoint addition is locked while a mission is running. Cancel or wait for completion.', 2500, 'warning');
    mode = 'pan';
  }
  state.mapMode = mode;
  [els.toolPan, els.toolGoal, els.toolInitialPose, els.toolWaypoint, els.toolHome].filter(Boolean).forEach(b => b.classList.remove('active'));

  if (state.viewport3d) {
    state.viewport3d.setInteractionMode(mode);
  }

  if (mode === 'pan') {
    if (els.toolPan) els.toolPan.classList.add('active');
    if (els.mapModeDisplay) els.mapModeDisplay.textContent = 'Mode: Pan & Rotate';
    if (els.mapInstruction) els.mapInstruction.textContent = '3D View: Left-click: Rotate • Right-click: Pan • Scroll: Zoom.';
  } else if (mode === 'goal') {
    if (els.toolGoal) els.toolGoal.classList.add('active');
    if (els.mapModeDisplay) els.mapModeDisplay.textContent = 'Mode: Set Nav Goal';
    if (els.mapInstruction) els.mapInstruction.textContent = '3D Nav Goal: Click on 3D floor & drag arrow towards target direction.';
  } else if (mode === 'initial_pose') {
    if (els.toolInitialPose) els.toolInitialPose.classList.add('active');
    if (els.mapModeDisplay) els.mapModeDisplay.textContent = 'Mode: Initial Pose';
    if (els.mapInstruction) els.mapInstruction.textContent = '3D Initial Pose: Click on 3D floor & drag arrow in robot heading direction.';
    state.initialPoseCandidate = {
      x: state.robotPose.x || 0,
      y: state.robotPose.y || 0,
      yaw: state.robotPose.yaw || 0
    };
  } else if (mode === 'waypoint') {
    if (els.toolWaypoint) els.toolWaypoint.classList.add('active');
    if (els.mapModeDisplay) els.mapModeDisplay.textContent = 'Mode: Add Waypoint';
    if (els.mapInstruction) els.mapInstruction.textContent = '3D Waypoint: Click & drag arrow on 3D floor to queue waypoint. Repeat for each point.';
  } else if (mode === 'home') {
    if (els.toolHome) els.toolHome.classList.add('active');
    if (els.mapModeDisplay) els.mapModeDisplay.textContent = 'Mode: Set Home';
    if (els.mapInstruction) els.mapInstruction.textContent = '3D Set Home: Click on 3D floor & drag arrow towards docking heading.';
  }
}

let isFetchingMap = false;
function fetchMapData() {
  if (isFetchingMap) return;
  isFetchingMap = true;

  const mTs = (state.mapMetadata && state.mapMetadata.timestamp) ? state.mapMetadata.timestamp : 0;
  const gTs = (state.globalCostmapMeta && state.globalCostmapMeta.timestamp) ? state.globalCostmapMeta.timestamp : 0;
  const lTs = (state.localCostmapMeta && state.localCostmapMeta.timestamp) ? state.localCostmapMeta.timestamp : 0;

  fetchWithTimeout(`/api/map?map_ts=${mTs}&global_ts=${gTs}&local_ts=${lTs}`, {}, 4000)
    .then(r => r.json())
    .then(data => {
      // 1. Ingest Global Costmap (only decode if new image sent)
      if (data.global_costmap && data.global_costmap.has_costmap) {
        state.globalCostmapMeta = data.global_costmap;
        if (data.global_costmap.png_base64 && state._lastGlobalCostmapB64 !== data.global_costmap.png_base64) {
          state._lastGlobalCostmapB64 = data.global_costmap.png_base64;
          const gcImg = new Image();
          gcImg.onload = () => {
            state.globalCostmapImg = gcImg;
            requestMapRender();
          };
          gcImg.src = 'data:image/png;base64,' + data.global_costmap.png_base64;
        }
      } else if (!data.global_costmap || !data.global_costmap.has_costmap) {
        state.globalCostmapImg = null;
        state.globalCostmapMeta = null;
        state._lastGlobalCostmapB64 = null;
      }

      // 2. Ingest Local Costmap (rolling window around robot, only decode if new image sent)
      if (data.local_costmap && data.local_costmap.has_costmap) {
        state.localCostmapMeta = data.local_costmap;
        if (data.local_costmap.png_base64 && state._lastLocalCostmapB64 !== data.local_costmap.png_base64) {
          state._lastLocalCostmapB64 = data.local_costmap.png_base64;
          const lcImg = new Image();
          lcImg.onload = () => {
            state.localCostmapImg = lcImg;
            requestMapRender();
          };
          lcImg.src = 'data:image/png;base64,' + data.local_costmap.png_base64;
        }
      } else if (!data.local_costmap || !data.local_costmap.has_costmap) {
        state.localCostmapImg = null;
        state.localCostmapMeta = null;
        state._lastLocalCostmapB64 = null;
      }

      if (!data.has_map) {
        requestMapRender();
        return;
      }
      state.mapMetadata = data;
      state.plannedPath = data.planned_path || [];

      if (els.mapSizeDisplay) {
        els.mapSizeDisplay.textContent = `${data.width} x ${data.height}`;
      }
      if (els.mapResolutionDisplay) {
        els.mapResolutionDisplay.textContent = `Res: ${data.resolution}m`;
      }

      // Sync 3D Viewport with Map and Path
      if (state.viewport3d) {
        state.viewport3d.updateMap(data);
        state.viewport3d.updatePath(state.plannedPath);
      }

      // 3. Ingest Map Image (only decode if new base64 sent)
      if (data.png_base64 && state._lastMapB64 !== data.png_base64) {
        state._lastMapB64 = data.png_base64;
        const img = new Image();
        img.onload = () => {
          state.mapImage = img;
          if (state.pan.x === 0 && state.pan.y === 0) {
            centerOnRobot();
          } else {
            requestMapRender();
          }
        };
        img.src = 'data:image/png;base64,' + data.png_base64;
      } else {
        requestMapRender();
      }
    })
    .catch(() => {})
    .finally(() => {
      isFetchingMap = false;
    });
}

function worldToScreen(worldX, worldY) {
  if (!state.mapMetadata) return null;
  const res = state.mapMetadata.resolution;
  const originX = state.mapMetadata.origin_x;
  const originY = state.mapMetadata.origin_y;
  const h = state.mapMetadata.height;

  // Pixel in raw map image:
  const mapPixelX = (worldX - originX) / res;
  const mapPixelY = h - ((worldY - originY) / res);

  // Pixel on canvas screen:
  const screenX = mapPixelX * state.zoom + state.pan.x;
  const screenY = mapPixelY * state.zoom + state.pan.y;
  return { x: screenX, y: screenY };
}

function screenToWorld(screenX, screenY) {
  if (!state.mapMetadata) return null;
  const res = state.mapMetadata.resolution;
  const originX = state.mapMetadata.origin_x;
  const originY = state.mapMetadata.origin_y;
  const h = state.mapMetadata.height;

  const mapPixelX = (screenX - state.pan.x) / state.zoom;
  const mapPixelY = (screenY - state.pan.y) / state.zoom;

  const worldX = originX + (mapPixelX * res);
  const worldY = originY + ((h - mapPixelY) * res);
  return { x: worldX, y: worldY };
}

function centerOnRobot() {
  if (state.viewport3d) {
    state.viewport3d.resetCamera();
    return;
  }
  const canvas = els.mapCanvas;
  if (!canvas || !state.mapMetadata) return;

  const res = state.mapMetadata.resolution;
  const originX = state.mapMetadata.origin_x;
  const originY = state.mapMetadata.origin_y;
  const h = state.mapMetadata.height;

  const robotMapX = (state.robotPose.x - originX) / res;
  const robotMapY = h - ((state.robotPose.y - originY) / res);

  state.pan.x = canvas.width / 2 - robotMapX * state.zoom;
  state.pan.y = canvas.height / 2 - robotMapY * state.zoom;
  requestMapRender();
}

let _renderMapScheduled = false;
function requestMapRender() {
  if (_renderMapScheduled) return;
  _renderMapScheduled = true;
  requestAnimationFrame(() => {
    _renderMapScheduled = false;
    renderMap();
  });
}

function renderMap() {
  const canvas = els.mapCanvas;
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // Background
  ctx.fillStyle = '#0a0d13';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  // 1. Draw Map Image
  if (state.mapImage) {
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(
      state.mapImage,
      state.pan.x,
      state.pan.y,
      state.mapImage.width * state.zoom,
      state.mapImage.height * state.zoom
    );
  } else {
    ctx.fillStyle = '#64748b';
    ctx.font = '14px sans-serif';
    ctx.fillText('Waiting for /map topic (Start Base & SLAM or Nav2)', 20, 40);
  }

  // 1b. Draw Global Costmap Layer
  if (state.showGlobalCostmap && state.globalCostmapImg && state.globalCostmapMeta && state.mapMetadata) {
    const gc = state.globalCostmapMeta;
    const topLeft = worldToScreen(gc.origin_x, gc.origin_y + gc.height * gc.resolution);
    if (topLeft) {
      const w = (gc.width * gc.resolution / state.mapMetadata.resolution) * state.zoom;
      const h = (gc.height * gc.resolution / state.mapMetadata.resolution) * state.zoom;
      ctx.save();
      ctx.imageSmoothingEnabled = false;
      ctx.globalAlpha = 0.60;
      ctx.drawImage(state.globalCostmapImg, topLeft.x, topLeft.y, w, h);
      ctx.restore();
    }
  }

  // 1c. Draw Local Costmap Layer (Rolling window centered on robot chassis)
  if (state.showLocalCostmap && state.localCostmapImg && state.localCostmapMeta && state.mapMetadata) {
    const lc = state.localCostmapMeta;
    const wM = lc.width * lc.resolution;
    const hM = lc.height * lc.resolution;
    // Local costmap is a rolling window centered on robot in map frame
    const minX = state.robotPose.x - wM / 2.0;
    const maxY = state.robotPose.y + hM / 2.0;
    const topLeft = worldToScreen(minX, maxY);
    if (topLeft) {
      const w = (wM / state.mapMetadata.resolution) * state.zoom;
      const h = (hM / state.mapMetadata.resolution) * state.zoom;
      ctx.save();
      ctx.imageSmoothingEnabled = false;
      ctx.globalAlpha = 0.75;
      ctx.drawImage(state.localCostmapImg, topLeft.x, topLeft.y, w, h);

      // Draw local costmap rolling window bounding box & tag
      ctx.strokeStyle = 'rgba(0, 210, 255, 0.75)';
      ctx.lineWidth = 1.5;
      ctx.setLineDash([4, 4]);
      ctx.strokeRect(topLeft.x, topLeft.y, w, h);
      ctx.setLineDash([]);

      ctx.font = 'bold 9px monospace';
      ctx.fillStyle = '#00d2ff';
      ctx.fillText(`📦 Local Costmap (${wM.toFixed(1)}m × ${hM.toFixed(1)}m)`, topLeft.x + 4, topLeft.y + 12);
      ctx.restore();
    }
  }

  // 1d. Draw Global Frame (map) Coordinate Axes at (0, 0)
  const originScr = worldToScreen(0, 0);
  if (originScr) {
    const axisLen = 32;
    ctx.save();
    // +X Axis (Red)
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(originScr.x, originScr.y);
    ctx.lineTo(originScr.x + axisLen, originScr.y);
    ctx.stroke();

    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.moveTo(originScr.x + axisLen + 5, originScr.y);
    ctx.lineTo(originScr.x + axisLen - 4, -4 + originScr.y);
    ctx.lineTo(originScr.x + axisLen - 4, 4 + originScr.y);
    ctx.closePath();
    ctx.fill();

    // +Y Axis (Green) - Screen -Y is World +Y
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(originScr.x, originScr.y);
    ctx.lineTo(originScr.x, originScr.y - axisLen);
    ctx.stroke();

    ctx.fillStyle = '#22c55e';
    ctx.beginPath();
    ctx.moveTo(originScr.x, originScr.y - axisLen - 5);
    ctx.lineTo(originScr.x - 4, originScr.y - axisLen + 4);
    ctx.lineTo(originScr.x + 4, originScr.y - axisLen + 4);
    ctx.closePath();
    ctx.fill();

    // Origin Dot & Label
    ctx.fillStyle = '#ffffff';
    ctx.beginPath();
    ctx.arc(originScr.x, originScr.y, 3, 0, Math.PI * 2);
    ctx.fill();

    ctx.font = 'bold 9.5px monospace';
    ctx.fillStyle = '#cbd5e1';
    ctx.fillText('🌐 map (0,0)', originScr.x + 6, originScr.y + 14);
    ctx.restore();
  }

  // 2. Draw Planned Path (if any)
  if (state.plannedPath.length > 1) {
    ctx.strokeStyle = '#00ff88';
    ctx.lineWidth = 3;
    ctx.beginPath();
    state.plannedPath.forEach((pt, idx) => {
      const scr = worldToScreen(pt.x, pt.y);
      if (scr) {
        if (idx === 0) ctx.moveTo(scr.x, scr.y);
        else ctx.lineTo(scr.x, scr.y);
      }
    });
    ctx.stroke();
  }

  // 3. Draw Nav Goal Marker (if any)
  if (state.goalMarker) {
    const scrGoal = worldToScreen(state.goalMarker.x, state.goalMarker.y);
    if (scrGoal) {
      ctx.save();
      ctx.translate(scrGoal.x, scrGoal.y);
      ctx.rotate(-state.goalMarker.yaw);

      ctx.fillStyle = '#f59e0b';
      ctx.beginPath();
      ctx.arc(0, 0, 8, 0, Math.PI * 2);
      ctx.fill();

      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(20, 0);
      ctx.stroke();

      ctx.restore();
    }
  }

  // 4. Draw Waypoint Queue markers
  if (state.waypointQueue && state.waypointQueue.length > 0) {
    state.waypointQueue.forEach((wp, idx) => {
      const scrWp = worldToScreen(wp.x, wp.y);
      if (!scrWp) return;

      const isDone = idx < state.wpCurrentIndex && state.wpMissionStatus === 'running';
      const isActive = idx === state.wpCurrentIndex && state.wpMissionStatus === 'running';

      ctx.save();
      ctx.translate(scrWp.x, scrWp.y);
      ctx.rotate(-wp.yaw);

      // Direction arrow
      const color = isDone ? '#22c55e' : isActive ? '#00d2ff' : '#f59e0b';
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(18, 0);
      ctx.stroke();

      // Arrowhead
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.moveTo(18, 0);
      ctx.lineTo(10, -4);
      ctx.lineTo(10, 4);
      ctx.closePath();
      ctx.fill();

      ctx.restore();

      // Circle at waypoint
      ctx.save();
      ctx.translate(scrWp.x, scrWp.y);
      ctx.fillStyle = isDone ? '#22c55e' : isActive ? '#00d2ff' : '#f59e0b';
      ctx.beginPath();
      ctx.arc(0, 0, 7, 0, Math.PI * 2);
      ctx.fill();

      // Index number
      ctx.fillStyle = '#0a0d13';
      ctx.font = 'bold 8px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(idx + 1), 0, 0);
      ctx.restore();
    });

    // Draw connecting dashed lines between waypoints
    if (state.waypointQueue.length > 1) {
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = 'rgba(245, 158, 11, 0.4)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      state.waypointQueue.forEach((wp, idx) => {
        const scr = worldToScreen(wp.x, wp.y);
        if (!scr) return;
        if (idx === 0) ctx.moveTo(scr.x, scr.y);
        else ctx.lineTo(scr.x, scr.y);
      });
      ctx.stroke();
      ctx.restore();
    }
  }

  // 4b. Draw Active Gesture Drag Arrow & Heading Direction Badge (Real-Time Interactive Feedback)
  if (state.dragStartGoal && state.dragCurrentPos) {
    const p1 = state.dragStartGoal;
    const p2 = state.dragCurrentPos;
    const dx = p2.x - p1.x;
    const dy = p2.y - p1.y;
    const dist = Math.hypot(dx, dy);

    if (dist > 5) {
      const liveYaw = Math.atan2(-dy, dx);
      const deg = (liveYaw * 180 / Math.PI).toFixed(0);
      const cardDir = getCardinalDirection(liveYaw);
      const isInitPose = (state.mapMode === 'initial_pose');
      const isWaypoint = (state.mapMode === 'waypoint');
      const arrowColor = isInitPose ? '#ff007f' : (isWaypoint ? '#f59e0b' : '#00d2ff');

      ctx.save();
      // Glowing drag line
      ctx.strokeStyle = arrowColor;
      ctx.lineWidth = 3.5;
      ctx.shadowColor = arrowColor;
      ctx.shadowBlur = 8;
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();

      // Arrowhead at endpoint
      const angle = Math.atan2(dy, dx);
      const headlen = 14;
      ctx.fillStyle = arrowColor;
      ctx.beginPath();
      ctx.moveTo(p2.x, p2.y);
      ctx.lineTo(p2.x - headlen * Math.cos(angle - Math.PI / 6), p2.y - headlen * Math.sin(angle - Math.PI / 6));
      ctx.lineTo(p2.x - headlen * Math.cos(angle + Math.PI / 6), p2.y - headlen * Math.sin(angle + Math.PI / 6));
      ctx.closePath();
      ctx.fill();

      // Start origin halo
      ctx.fillStyle = arrowColor;
      ctx.beginPath();
      ctx.arc(p1.x, p1.y, 6, 0, Math.PI * 2);
      ctx.fill();

      // Badge pill displaying Live Face Angle
      const midX = (p1.x + p2.x) / 2;
      const midY = (p1.y + p2.y) / 2 - 16;
      const badgeText = isInitPose
        ? `▲ ROBOT FACE: ${deg}° (${cardDir})`
        : (isWaypoint ? `📌 WP #${state.waypointQueue.length + 1}: ${deg}° (${cardDir})` : `🎯 GOAL: ${deg}°`);
      ctx.font = 'bold 12px sans-serif';
      const textWidth = ctx.measureText(badgeText).width;
      ctx.fillStyle = 'rgba(10, 13, 19, 0.90)';
      ctx.strokeStyle = arrowColor;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      if (typeof ctx.roundRect === 'function') {
        ctx.roundRect(midX - textWidth / 2 - 8, midY - 12, textWidth + 16, 24, 4);
      } else {
        ctx.rect(midX - textWidth / 2 - 8, midY - 12, textWidth + 16, 24);
      }
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#ffffff';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(badgeText, midX, midY);

      ctx.restore();
    }
  }

  // 5. Draw Live LiDAR Scan Points (Overlay for alignment against static map walls)
  if (state.showLidarScan && state.latestScanPoints && state.latestScanPoints.length > 0) {
    const pose = (state.mapMode === 'initial_pose') ? state.initialPoseCandidate : state.robotPose;
    const rx = pose.x || 0;
    const ry = pose.y || 0;
    const yaw = pose.yaw || 0;
    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);

    ctx.save();
    ctx.fillStyle = (state.mapMode === 'initial_pose') ? '#ff2a6d' : '#05ffa1';
    for (let i = 0; i < state.latestScanPoints.length; i++) {
      const pt = state.latestScanPoints[i];
      const lx = pt[0];
      const ly = pt[1];
      const wx = rx + (lx * cosY - ly * sinY);
      const wy = ry + (lx * sinY + ly * cosY);
      const scr = worldToScreen(wx, wy);
      if (scr) {
        ctx.fillRect(scr.x - 1.5, scr.y - 1.5, 3, 3);
      }
    }
    ctx.restore();
  }

  // 6. Draw Initial Pose Candidate Footprint & Face (When Alignment HUD is active)
  if (state.mapMode === 'initial_pose') {
    const scrInit = worldToScreen(state.initialPoseCandidate.x, state.initialPoseCandidate.y);
    if (scrInit) {
      ctx.save();
      ctx.translate(scrInit.x, scrInit.y);
      ctx.rotate(-state.initialPoseCandidate.yaw);

      const chassisL = 38.5;
      const chassisW = 24.2;

      // Outer dashed target ring
      ctx.strokeStyle = '#ff007f';
      ctx.lineWidth = 2;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.arc(0, 0, 34, 0, Math.PI * 2);
      ctx.stroke();
      ctx.setLineDash([]);

      // Chassis body (0.35m x 0.22m matching amr.urdf.xacro)
      ctx.fillStyle = 'rgba(26, 32, 44, 0.92)';
      ctx.strokeStyle = '#ff007f';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      if (typeof ctx.roundRect === 'function') {
        ctx.roundRect(-chassisL / 2, -chassisW / 2, chassisL, chassisW, 3);
      } else {
        ctx.rect(-chassisL / 2, -chassisW / 2, chassisL, chassisW);
      }
      ctx.fill();
      ctx.stroke();

      // 4 Wheels matching amr.urdf.xacro (track_width=0.30m, wheelbase=0.20m)
      ctx.fillStyle = '#4a5568';
      const wOffsetX = 11;
      const wOffsetY = chassisW / 2 + 1;
      const wLen = 14;
      const wThick = 4;
      ctx.fillRect(wOffsetX - wLen / 2, -wOffsetY - wThick, wLen, wThick);
      ctx.fillRect(wOffsetX - wLen / 2, wOffsetY, wLen, wThick);
      ctx.fillRect(-wOffsetX - wLen / 2, -wOffsetY - wThick, wLen, wThick);
      ctx.fillRect(-wOffsetX - wLen / 2, wOffsetY, wLen, wThick);

      // FRONT BUMPER (Bright Neon Green - Unmistakable Front Face)
      ctx.fillStyle = '#00ff88';
      ctx.beginPath();
      if (typeof ctx.roundRect === 'function') {
        ctx.roundRect(chassisL / 2 - 4, -chassisW / 2, 4, chassisW, [0, 3, 3, 0]);
      } else {
        ctx.rect(chassisL / 2 - 4, -chassisW / 2, 4, chassisW);
      }
      ctx.fill();

      // Intel RealSense D455 Camera on front bumper face (x = +0.175m)
      ctx.fillStyle = '#090d16';
      ctx.fillRect(chassisL / 2 - 1.5, -6, 3, 12);
      ctx.fillStyle = '#38bdf8';
      ctx.fillRect(chassisL / 2 + 0.5, -2, 1.5, 4);

      // REAR BUMPER (Red)
      ctx.fillStyle = '#ef4444';
      ctx.beginPath();
      if (typeof ctx.roundRect === 'function') {
        ctx.roundRect(-chassisL / 2, -chassisW / 2, 4, chassisW, [3, 0, 0, 3]);
      } else {
        ctx.rect(-chassisL / 2, -chassisW / 2, 4, chassisW);
      }
      ctx.fill();

      // GPS Antenna puck on top rear (x = -0.10m)
      const gpsX = -(chassisL / 2) * (0.10 / 0.175);
      ctx.fillStyle = '#e2e8f0';
      ctx.beginPath();
      ctx.arc(gpsX, 0, 3.5, 0, Math.PI * 2);
      ctx.fill();

      // Livox Mid-360 LiDAR puck (Mounted 70 mm from front edge -> x = +0.105 m)
      const lidarX = (chassisL / 2) * (0.105 / 0.175);
      ctx.fillStyle = '#00d2ff';
      ctx.beginPath();
      ctx.arc(lidarX, 0, 4.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1;
      ctx.stroke();

      // Forward Heading Arrow (+X Front) extending beyond front bumper
      ctx.strokeStyle = '#ef4444';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(chassisL / 2 + 22, 0);
      ctx.stroke();

      // Red Arrowhead (+X)
      ctx.fillStyle = '#ef4444';
      ctx.beginPath();
      ctx.moveTo(chassisL / 2 + 30, 0);
      ctx.lineTo(chassisL / 2 + 18, -6);
      ctx.lineTo(chassisL / 2 + 18, 6);
      ctx.closePath();
      ctx.fill();

      // Left Axis Arrow (+Y Left)
      ctx.strokeStyle = '#22c55e';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(0, -chassisW / 2 - 18);
      ctx.stroke();

      // Green Arrowhead (+Y)
      ctx.fillStyle = '#22c55e';
      ctx.beginPath();
      ctx.moveTo(0, -chassisW / 2 - 25);
      ctx.lineTo(-5, -chassisW / 2 - 16);
      ctx.lineTo(5, -chassisW / 2 - 16);
      ctx.closePath();
      ctx.fill();

      // FRONT / FACE & AXIS labels
      ctx.save();
      ctx.font = 'bold 9px monospace';
      ctx.fillStyle = '#ef4444';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText('+X (Front)', chassisL / 2 + 33, 0);

      ctx.fillStyle = '#22c55e';
      ctx.fillText('+Y (Left)', 6, -chassisW / 2 - 20);

      ctx.fillStyle = '#ff007f';
      ctx.textAlign = 'center';
      ctx.fillText('📍 target base_link', 0, chassisW / 2 + 15);
      ctx.restore();

      ctx.restore();
    }
  }

  // 7. Draw Robot Footprint & Heading (Live Odometry / AMCL) matching amr.urdf.xacro
  const scrRobot = worldToScreen(state.robotPose.x, state.robotPose.y);
  if (scrRobot) {
    ctx.save();
    ctx.translate(scrRobot.x, scrRobot.y);
    ctx.rotate(-state.robotPose.yaw);

    // --- Robot URDF Chassis Body (Can be rotated with urdfYawOffset to align with local frame) ---
    ctx.save();
    if (state.urdfYawOffset) {
      ctx.rotate(-state.urdfYawOffset);
    }

    // Physical dimensions from amr.urdf.xacro: 350mm x 220mm (1.59 aspect ratio)
    const chassisL = 38.5;
    const chassisW = 24.2;

    // Glowing halo
    ctx.fillStyle = 'rgba(0, 210, 255, 0.2)';
    ctx.beginPath();
    ctx.arc(0, 0, 26, 0, Math.PI * 2);
    ctx.fill();

    // Chassis body (Industrial Blue matching URDF: rgba 0.15 0.50 0.80)
    ctx.fillStyle = 'rgba(25, 75, 140, 0.92)';
    ctx.strokeStyle = '#00d2ff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    if (typeof ctx.roundRect === 'function') {
      ctx.roundRect(-chassisL / 2, -chassisW / 2, chassisL, chassisW, 3);
    } else {
      ctx.rect(-chassisL / 2, -chassisW / 2, chassisL, chassisW);
    }
    ctx.fill();
    ctx.stroke();

    // 4 Wheels matching amr.urdf.xacro (4-wheel skid-steer: track_width=0.30m, wheelbase=0.20m)
    ctx.fillStyle = '#0f172a';
    const wOffsetX = 11;
    const wOffsetY = chassisW / 2 + 1;
    const wLen = 14;
    const wThick = 4;
    ctx.fillRect(wOffsetX - wLen / 2, -wOffsetY - wThick, wLen, wThick); // front-left
    ctx.fillRect(wOffsetX - wLen / 2, wOffsetY, wLen, wThick);          // front-right
    ctx.fillRect(-wOffsetX - wLen / 2, -wOffsetY - wThick, wLen, wThick); // rear-left
    ctx.fillRect(-wOffsetX - wLen / 2, wOffsetY, wLen, wThick);         // rear-right

    // Front Bumper (Bright Cyan)
    ctx.fillStyle = '#00d2ff';
    ctx.beginPath();
    if (typeof ctx.roundRect === 'function') {
      ctx.roundRect(chassisL / 2 - 4, -chassisW / 2, 4, chassisW, [0, 3, 3, 0]);
    } else {
      ctx.rect(chassisL / 2 - 4, -chassisW / 2, 4, chassisW);
    }
    ctx.fill();

    // Intel RealSense D455 Camera on front bumper face (x = +0.175m)
    ctx.fillStyle = '#090d16';
    ctx.fillRect(chassisL / 2 - 1.5, -6, 3, 12);
    ctx.fillStyle = '#38bdf8';
    ctx.fillRect(chassisL / 2 + 0.5, -2, 1.5, 4);

    // Rear Bumper (Red)
    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    if (typeof ctx.roundRect === 'function') {
      ctx.roundRect(-chassisL / 2, -chassisW / 2, 4, chassisW, [3, 0, 0, 3]);
    } else {
      ctx.rect(-chassisL / 2, -chassisW / 2, 4, chassisW);
    }
    ctx.fill();

    // GPS Antenna puck on top rear (x = -0.10m)
    const gpsX = -(chassisL / 2) * (0.10 / 0.175);
    ctx.fillStyle = '#e2e8f0';
    ctx.beginPath();
    ctx.arc(gpsX, 0, 3.5, 0, Math.PI * 2);
    ctx.fill();

    // Livox Mid-360 LiDAR puck (Mounted 70 mm from front edge -> x = +0.105 m)
    const lidarX = (chassisL / 2) * (0.105 / 0.175);
    ctx.fillStyle = '#00d2ff';
    ctx.beginPath();
    ctx.arc(lidarX, 0, 4.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.restore(); // End URDF chassis body rotation

    // --- RViz-Style Local Frame (base_link) TF Coordinate Axes ---
    const tfLenX = 28;
    const tfLenY = 20;

    // Local +X Axis (Red - Front / Heading)
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(chassisL / 2 + tfLenX, 0);
    ctx.stroke();

    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.moveTo(chassisL / 2 + tfLenX + 7, 0);
    ctx.lineTo(chassisL / 2 + tfLenX - 5, -5);
    ctx.lineTo(chassisL / 2 + tfLenX - 5, 5);
    ctx.closePath();
    ctx.fill();

    // Local +Y Axis (Green - Left)
    // Note: in rotated canvas, negative Y is CCW (+90 deg in Cartesian ROS = Left)
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(0, -chassisW / 2 - tfLenY);
    ctx.stroke();

    ctx.fillStyle = '#22c55e';
    ctx.beginPath();
    ctx.moveTo(0, -chassisW / 2 - tfLenY - 7);
    ctx.lineTo(-5, -chassisW / 2 - tfLenY + 5);
    ctx.lineTo(5, -chassisW / 2 - tfLenY + 5);
    ctx.closePath();
    ctx.fill();

    // Labels for local frame axes
    ctx.save();
    ctx.font = 'bold 8.5px monospace';
    ctx.fillStyle = '#ef4444';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText('+X (Front)', chassisL / 2 + tfLenX + 9, 0);

    ctx.fillStyle = '#22c55e';
    ctx.textAlign = 'left';
    ctx.fillText('+Y (Left)', 6, -chassisW / 2 - tfLenY - 4);

    // Local Frame Identifier Label
    ctx.fillStyle = '#00d2ff';
    ctx.textAlign = 'center';
    ctx.font = 'bold 9px monospace';
    ctx.fillText('📍 base_link', 0, chassisW / 2 + 15);
    ctx.restore();

    ctx.restore();
  }
}

function sendNavGoal(x, y, yaw) {
  fetch('/api/nav/goal', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ x, y, yaw })
  })
    .then(r => r.json())
    .then(data => {
      showToast(`🎯 Nav2 Goal Dispatched: (${x.toFixed(2)}, ${y.toFixed(2)}) — Robot is moving!`, 3000, 'success');
    })
    .catch(err => {
      showToast('❌ Failed to dispatch goal: ' + err, 3500, 'error');
    });
}

function sendInitialPose(x, y, yaw, showNotification = true) {
  // Update state immediately for instant visual snap
  state.robotPose.x = x;
  state.robotPose.y = y;
  state.robotPose.yaw = yaw;
  if (state.viewport3d) {
    state.viewport3d.updateRobotPose(x, y, yaw);
    state.viewport3d.resetCamera();
  }
  renderMap();

  fetch('/api/nav/initial_pose', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ x, y, yaw })
  })
    .then(r => r.json())
    .then(data => {
      if (showNotification) {
        const deg = (yaw * 180 / Math.PI).toFixed(0);
        showToast(`📍 2D Initial Pose set: (${x.toFixed(2)}, ${y.toFixed(2)}, ${deg}°)`, 2000, 'success');
      }
    });
}

// -----------------------------------------------------------------------------
// Waypoint Queue & Multi-Goal Navigation
// -----------------------------------------------------------------------------

function addWaypointToQueue(x, y, yaw) {
  if (state.wpMissionStatus === 'running') {
    showToast('⚠️ Waypoint addition is locked while a mission is active. Cancel mission to edit.', 2500, 'warning');
    return;
  }
  const idx = state.waypointQueue.length + 1;
  const wp = { x, y, yaw, label: `WP${idx}` };
  state.waypointQueue.push(wp);
  renderWaypointList();
  renderMap();
  if (state.viewport3d) {
    state.viewport3d.updateWaypoints(state.waypointQueue, state.wpCurrentIndex, state.wpMissionStatus);
  }
  showToast(`📌 Waypoint ${idx} added at (${x.toFixed(2)}, ${y.toFixed(2)})`);
}

function removeWaypoint(idx) {
  state.waypointQueue.splice(idx, 1);
  // Relabel remaining
  state.waypointQueue.forEach((wp, i) => { wp.label = `WP${i + 1}`; });
  renderWaypointList();
  renderMap();
  if (state.viewport3d) {
    state.viewport3d.updateWaypoints(state.waypointQueue, state.wpCurrentIndex, state.wpMissionStatus);
  }
}

function clearWaypointQueue() {
  state.waypointQueue = [];
  state.wpMissionStatus = 'idle';
  state.wpCurrentIndex = 0;
  state.wpTotal = 0;
  state.wpIsHolding = false;
  state.wpDwellRemaining = 0.0;
  renderWaypointList();
  renderWaypointStatus();
  renderMap();
  if (state.viewport3d) {
    state.viewport3d.updateWaypoints([], 0, 'idle');
  }
}

function renderWaypointList() {
  if (!els.wpList) return;

  if (state.waypointQueue.length === 0) {
    els.wpList.innerHTML = `
      <li class="wp-list-empty" id="wpEmptyMsg">No waypoints added yet.<br>
        Select <strong>📌 Add Waypoint</strong> then click on the map.</li>`;
    if (els.btnStartMission) els.btnStartMission.disabled = true;
    return;
  }

  if (els.btnStartMission) els.btnStartMission.disabled = (state.wpMissionStatus === 'running');

  els.wpList.innerHTML = state.waypointQueue.map((wp, idx) => {
    const isDone = idx < state.wpCurrentIndex && state.wpMissionStatus === 'running';
    const isActive = idx === state.wpCurrentIndex && state.wpMissionStatus === 'running';
    let cls = 'wp-item';
    if (isDone) cls += ' wp-done';
    if (isActive) cls += ' wp-active';
    if (state.wpMissionStatus === 'failed' && idx === state.wpCurrentIndex) cls += ' wp-failed';

    const statusIcon = isDone ? '✓' : isActive ? '▶' : String(idx + 1);
    const canRemove = state.wpMissionStatus !== 'running';
    const removeBtnHtml = canRemove ? `<button class="wp-remove-btn" onclick="removeWaypoint(${idx})" title="Remove">✕</button>` : '';

    return `
      <li class="${cls}">
        <span class="wp-num">${statusIcon}</span>
        <div style="flex:1; overflow:hidden;">
          <div class="wp-label">${wp.label}</div>
          <div class="wp-coords">x:${wp.x.toFixed(2)} y:${wp.y.toFixed(2)}</div>
        </div>
        ${removeBtnHtml}
      </li>`;
  }).join('');
}

function renderWaypointStatus() {
  if (!els.wpMissionBadge) return;

  const statusMap = {
    idle: { text: 'IDLE', cls: '' },
    running: { text: 'RUNNING', cls: 'badge-running' },
    succeeded: { text: 'DONE ✓', cls: 'badge-running' },
    failed: { text: 'FAILED', cls: 'badge-danger' },
    cancelled: { text: 'CANCELLED', cls: 'badge-stopped' }
  };
  const s = statusMap[state.wpMissionStatus] || statusMap.idle;
  els.wpMissionBadge.textContent = s.text;
  els.wpMissionBadge.className = `badge ${s.cls}`;

  // Loop progress badge
  if (els.wpLoopProgressBadge) {
    if (state.wpMissionStatus === 'running') {
      els.wpLoopProgressBadge.style.display = '';
      if (state.wpLoopMode === 'count') {
        els.wpLoopProgressBadge.textContent = `Loop ${state.wpCurrentLoop} / ${state.wpLoopCount}`;
      } else if (state.wpLoopMode === 'infinite') {
        els.wpLoopProgressBadge.textContent = `Loop ${state.wpCurrentLoop} (Patrol ∞)`;
      } else {
        els.wpLoopProgressBadge.style.display = 'none';
      }
    } else {
      els.wpLoopProgressBadge.style.display = 'none';
    }
  }

  // Dwell / Hold status indicator
  if (els.wpDwellStatus && els.wpDwellCount) {
    if (state.wpIsHolding && state.wpDwellRemaining > 0) {
      els.wpDwellStatus.style.display = '';
      els.wpDwellCount.textContent = state.wpDwellRemaining.toFixed(1);
    } else {
      els.wpDwellStatus.style.display = 'none';
    }
  }

  // Show/hide progress bar
  if (els.wpProgressRow) {
    if (state.wpMissionStatus === 'running' && state.wpTotal > 0) {
      els.wpProgressRow.style.display = '';
      const pct = Math.round((state.wpCurrentIndex / state.wpTotal) * 100);
      if (els.wpProgressFill) els.wpProgressFill.style.width = pct + '%';
      if (els.wpProgressLabel) els.wpProgressLabel.textContent = `Goal ${state.wpCurrentIndex} / ${state.wpTotal}`;
    } else if (['succeeded', 'failed', 'cancelled'].includes(state.wpMissionStatus)) {
      els.wpProgressRow.style.display = '';
      const pct = state.wpMissionStatus === 'succeeded' ? 100 : Math.round((state.wpCurrentIndex / Math.max(state.wpTotal, 1)) * 100);
      if (els.wpProgressFill) els.wpProgressFill.style.width = pct + '%';
      if (els.wpProgressLabel) els.wpProgressLabel.textContent = `${state.wpCurrentIndex} / ${state.wpTotal} completed`;
    } else {
      els.wpProgressRow.style.display = 'none';
    }
  }

  // Start / Cancel button visibility
  if (els.btnStartMission) {
    els.btnStartMission.disabled = (state.wpMissionStatus === 'running' || state.waypointQueue.length === 0);
  }
  if (els.btnCancelMission) {
    if (state.wpMissionStatus === 'running') {
      els.btnCancelMission.classList.remove('hidden');
    } else {
      els.btnCancelMission.classList.add('hidden');
    }
  }

  // Tool & Action locking during mission (unpress Add Waypoint button and lock canvas edits)
  const isRunning = (state.wpMissionStatus === 'running');
  if (els.toolWaypoint) {
    if (isRunning) {
      els.toolWaypoint.disabled = true;
      els.toolWaypoint.classList.add('disabled-tool');
      els.toolWaypoint.classList.remove('active');
      els.toolWaypoint.title = 'Waypoint addition locked while mission is running';
      if (state.mapMode === 'waypoint') {
        setMapMode('pan');
      }
    } else {
      els.toolWaypoint.disabled = false;
      els.toolWaypoint.classList.remove('disabled-tool');
      els.toolWaypoint.title = 'Add Waypoint';
    }
  }
  if (els.btnAddCurrentPoseWp) {
    els.btnAddCurrentPoseWp.disabled = isRunning;
  }
  if (els.btnClearWaypoints) {
    els.btnClearWaypoints.disabled = isRunning;
  }
  if (els.btnAddHomeToQueue) {
    els.btnAddHomeToQueue.disabled = isRunning;
  }
}

function initWaypointPanel() {
  // Loop option selector change
  if (els.wpLoopSelect) {
    els.wpLoopSelect.addEventListener('change', () => {
      const mode = els.wpLoopSelect.value;
      if (els.wpLoopCountGroup) {
        els.wpLoopCountGroup.style.display = (mode === 'count') ? '' : 'none';
      }
    });
  }

  // Quick preset buttons for dwell time
  document.querySelectorAll('.btn-dwell-tag').forEach(b => {
    b.addEventListener('click', () => {
      document.querySelectorAll('.btn-dwell-tag').forEach(x => x.classList.remove('active'));
      b.classList.add('active');
      if (els.wpDwellInput) {
        els.wpDwellInput.value = b.getAttribute('data-dwell');
      }
    });
  });

  if (els.btnStartMission) {
    els.btnStartMission.addEventListener('click', () => {
      if (state.waypointQueue.length === 0) {
        showToast('No waypoints in queue!');
        return;
      }

      // Automatically unpress "Add Waypoint" mode and switch map interaction to pan & rotate
      setMapMode('pan');

      const loop_mode = els.wpLoopSelect ? els.wpLoopSelect.value : 'none';
      const loop_count = els.wpLoopCountInput ? (parseInt(els.wpLoopCountInput.value) || 1) : 1;
      const dwell_time = els.wpDwellInput ? (parseFloat(els.wpDwellInput.value) || 0.0) : 0.0;

      fetch('/api/nav/waypoints', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          waypoints: state.waypointQueue,
          loop_mode: loop_mode,
          loop_count: loop_count,
          dwell_time: dwell_time
        })
      })
        .then(r => r.json())
        .then(data => {
          showToast(data.message);
          if (data.success) {
            state.wpMissionStatus = 'running';
            state.wpCurrentIndex = 0;
            state.wpTotal = state.waypointQueue.length;
            state.wpLoopMode = loop_mode;
            state.wpLoopCount = loop_count;
            state.wpCurrentLoop = 1;
            state.wpDwellTime = dwell_time;
            setMapMode('pan');
            renderWaypointList();
            renderWaypointStatus();
          }
        })
        .catch(() => showToast('Failed to contact server.'));
    });
  }

  if (els.btnCancelMission) {
    els.btnCancelMission.addEventListener('click', () => {
      fetch('/api/nav/waypoints/cancel', { method: 'POST' })
        .then(r => r.json())
        .then(data => {
          showToast(data.message);
          state.wpMissionStatus = 'cancelled';
          state.wpIsHolding = false;
          state.wpDwellRemaining = 0.0;
          renderWaypointStatus();
          renderWaypointList();
        })
        .catch(() => showToast('Failed to cancel mission.'));
    });
  }

  if (els.btnAddCurrentPoseWp) {
    els.btnAddCurrentPoseWp.addEventListener('click', () => {
      const x = state.robotPose ? (state.robotPose.x || 0) : 0;
      const y = state.robotPose ? (state.robotPose.y || 0) : 0;
      const yaw = state.robotPose ? (state.robotPose.yaw || 0) : 0;
      addWaypointToQueue(x, y, yaw);
    });
  }

  if (els.btnClearWaypoints) {
    els.btnClearWaypoints.addEventListener('click', () => {
      if (state.wpMissionStatus === 'running') {
        showToast('Cancel the mission before clearing.');
        return;
      }
      clearWaypointQueue();
      showToast('Waypoint queue cleared.');
    });
  }

  // Home Station UI Controls
  if (els.btnSetCurrentAsHome) {
    els.btnSetCurrentAsHome.addEventListener('click', () => {
      const x = state.robotPose ? (state.robotPose.x || 0) : 0;
      const y = state.robotPose ? (state.robotPose.y || 0) : 0;
      const yaw = state.robotPose ? (state.robotPose.yaw || 0) : 0;
      setHomePose(x, y, yaw);
    });
  }

  if (els.btnSetMapAsHome) {
    els.btnSetMapAsHome.addEventListener('click', () => setMapMode('home'));
  }

  if (els.btnGoHomeQueue) {
    els.btnGoHomeQueue.addEventListener('click', () => goHome());
  }

  if (els.btnAddHomeToQueue) {
    els.btnAddHomeToQueue.addEventListener('click', () => addHomeToQueue());
  }
}

function applyWaypointData(data) {
  if (!data) return;
  const prevStatus = state.wpMissionStatus;
  state.wpMissionStatus = data.status;
  state.wpCurrentIndex = data.current_index;
  state.wpTotal = data.total;
  state.wpLoopMode = data.loop_mode || 'none';
  state.wpLoopCount = data.loop_count || 1;
  state.wpCurrentLoop = data.current_loop || 1;
  state.wpDwellTime = data.dwell_time || 0.0;
  state.wpIsHolding = !!data.is_holding;
  state.wpDwellRemaining = data.hold_remaining || 0.0;

  // If a mission is actively running, immediately unpress waypoint adding tool
  if (data.status === 'running' && state.mapMode === 'waypoint') {
    setMapMode('pan');
  }

  renderWaypointStatus();

  // Sync with 3D Viewport
  if (state.viewport3d) {
    state.viewport3d.updateWaypoints(state.waypointQueue, state.wpCurrentIndex, state.wpMissionStatus);
  }

  // If mission just finished, also refresh waypoint list styling
  if (prevStatus !== data.status) {
    renderWaypointList();
    if (data.status === 'succeeded') showToast('🎉 Waypoint mission completed!', 4000);
    else if (data.status === 'failed') showToast('⚠️ Waypoint mission failed.', 4000);
  }
}

let isPollingWaypointStatus = false;
function pollWaypointStatus() {
  if (isPollingWaypointStatus) return;
  isPollingWaypointStatus = true;

  fetchWithTimeout('/api/nav/waypoints/status', {}, 3500)
    .then(r => r.json())
    .then(data => {
      isPollingWaypointStatus = false;
      applyWaypointData(data);
    })
    .catch(() => {
      isPollingWaypointStatus = false;
    });
}

// Make removeWaypoint accessible globally (called from inline onclick in list)
window.removeWaypoint = removeWaypoint;

// -----------------------------------------------------------------------------
// Home Position (Docking Station) Management
// -----------------------------------------------------------------------------

function loadHomePose() {
  // 1. Try local cache first for instant display
  try {
    const cached = localStorage.getItem('amr_home_pose');
    if (cached) {
      const parsed = JSON.parse(cached);
      if (typeof parsed.x === 'number' && typeof parsed.y === 'number') {
        state.homePose = parsed;
        updateHomeUI();
        if (state.viewport3d) state.viewport3d.updateHomeMarker(state.homePose);
      }
    }
  } catch (e) {}

  // 2. Fetch authoritative home pose from backend
  const mapParam = state.activeMap ? `?map=${encodeURIComponent(state.activeMap)}` : '';
  fetch(`/api/nav/home${mapParam}`)
    .then(r => r.json())
    .then(data => {
      if (data.success && data.home) {
        state.homePose = {
          x: parseFloat(data.home.x),
          y: parseFloat(data.home.y),
          yaw: parseFloat(data.home.yaw || 0)
        };
        try {
          localStorage.setItem('amr_home_pose', JSON.stringify(state.homePose));
        } catch (e) {}
        updateHomeUI();
        if (state.viewport3d) state.viewport3d.updateHomeMarker(state.homePose);
      }
    })
    .catch(() => {});
}

function updateHomeUI() {
  if (els.homePoseCoords) {
    if (state.homePose && typeof state.homePose.x === 'number') {
      const deg = ((state.homePose.yaw || 0) * 180 / Math.PI).toFixed(1);
      els.homePoseCoords.textContent = `x:${state.homePose.x.toFixed(2)}, y:${state.homePose.y.toFixed(2)} (${deg}°)`;
      els.homePoseCoords.style.color = '#10b981';
    } else {
      els.homePoseCoords.textContent = 'Not set';
      els.homePoseCoords.style.color = '#94a3b8';
    }
  }
}

function setHomePose(x, y, yaw) {
  state.homePose = {
    x: parseFloat(x),
    y: parseFloat(y),
    yaw: parseFloat(yaw || 0)
  };
  try {
    localStorage.setItem('amr_home_pose', JSON.stringify(state.homePose));
  } catch (e) {}

  updateHomeUI();
  if (state.viewport3d) {
    state.viewport3d.updateHomeMarker(state.homePose);
  }

  fetch('/api/nav/home', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      x: state.homePose.x,
      y: state.homePose.y,
      yaw: state.homePose.yaw,
      map_name: state.activeMap || ''
    })
  })
    .then(r => r.json())
    .then(data => {
      if (data.success) {
        const deg = ((state.homePose.yaw || 0) * 180 / Math.PI).toFixed(1);
        showToast(`🏠 Home position set: (${state.homePose.x.toFixed(2)}, ${state.homePose.y.toFixed(2)}, ${deg}°)`, 3000, 'success');
      }
    })
    .catch(() => {
      showToast('⚠️ Failed to save home pose to server.', 3000, 'warning');
    });
}

function goHome() {
  if (!state.homePose || typeof state.homePose.x !== 'number') {
    showToast('⚠️ Home position is not set yet! Use "Current as Home" or "Pick on Map".', 3000, 'warning');
    return;
  }
  sendNavGoal(state.homePose.x, state.homePose.y, state.homePose.yaw || 0);
  showToast(`🚀 Sending robot to Home: (${state.homePose.x.toFixed(2)}, ${state.homePose.y.toFixed(2)})`, 3500, 'success');
}

function addHomeToQueue() {
  if (!state.homePose || typeof state.homePose.x !== 'number') {
    showToast('⚠️ Home position is not set yet!', 3000, 'warning');
    return;
  }
  if (state.wpMissionStatus === 'running') {
    showToast('⚠️ Cannot add waypoints while a mission is running.', 2500, 'warning');
    return;
  }
  const idx = state.waypointQueue.length + 1;
  const wp = {
    x: state.homePose.x,
    y: state.homePose.y,
    yaw: state.homePose.yaw || 0,
    label: `🏠 Home (${idx})`
  };
  state.waypointQueue.push(wp);
  renderWaypointList();
  renderMap();
  if (state.viewport3d) {
    state.viewport3d.updateWaypoints(state.waypointQueue, state.wpCurrentIndex, state.wpMissionStatus);
  }
  showToast(`🏠 Home Station added to queue as goal #${idx}`, 2500, 'success');
}

// -----------------------------------------------------------------------------
// 2D & 3D Viewport Switcher
// -----------------------------------------------------------------------------

// -----------------------------------------------------------------------------
// 3D Viewport Initialization & Controls (Exclusive 3D View)
// -----------------------------------------------------------------------------

function init3DViewport() {
  ensureViewport3D();

  if (els.btn3dResetCam) {
    els.btn3dResetCam.addEventListener('click', () => {
      if (state.viewport3d) {
        state.viewport3d.resetCamera();
        showToast('3D Camera centered on robot');
      }
    });
  }

  if (els.btn3dFollowRobot) {
    els.btn3dFollowRobot.addEventListener('click', () => {
      if (state.viewport3d) {
        const following = state.viewport3d.toggleFollowRobot();
        els.btn3dFollowRobot.classList.toggle('active', following);
        showToast(following ? '3D Follow Robot: ON' : '3D Follow Robot: OFF');
      }
    });
  }
}

function ensureViewport3D() {
  state.viewDimension = '3d';

  if (!state.viewport3d && window.Viewport3D) {
    state.viewport3d = new Viewport3D('map3dContainer');
    state.viewport3d.onInitialPoseSelected = (x, y, yaw) => {
      if (state.isMapping) {
        showToast('⚠️ Initial Pose is disabled during SLAM Mapping.', 3000, 'warning');
        setMapMode('pan');
        return;
      }
      sendInitialPose(x, y, yaw);
      setMapMode('pan');
      showToast(`📍 Initial Pose set in 3D: (${x.toFixed(2)}, ${y.toFixed(2)}, ${(yaw * 180 / Math.PI).toFixed(1)}°)`, 3000, 'success');
    };
    state.viewport3d.onGoalSelected = (x, y, yaw) => {
      sendNavGoal(x, y, yaw);
      setMapMode('pan');
      showToast(`🎯 Nav Goal set in 3D: (${x.toFixed(2)}, ${y.toFixed(2)}, ${(yaw * 180 / Math.PI).toFixed(1)}°)`, 3000, 'success');
    };
    state.viewport3d.onWaypointSelected = (x, y, yaw) => {
      addWaypointToQueue(x, y, yaw);
    };
    state.viewport3d.onHomeSelected = (x, y, yaw) => {
      setHomePose(x, y, yaw);
      setMapMode('pan');
    };
  }

  if (state.viewport3d) {
    state.viewport3d.show();
    state.viewport3d.setInteractionMode(state.mapMode);
    state.viewport3d.updateRobotPose(state.robotPose.x, state.robotPose.y, state.robotPose.yaw);
    if (state.mapMetadata) state.viewport3d.updateMap(state.mapMetadata);
    state.viewport3d.updatePath(state.plannedPath);
    state.viewport3d.updateWaypoints(state.waypointQueue, state.wpCurrentIndex, state.wpMissionStatus);
    if (state.homePose) state.viewport3d.updateHomeMarker(state.homePose);
  }

  if (els.mapInstruction) {
    els.mapInstruction.textContent = (state.mapMode === 'initial_pose')
      ? '3D Initial Pose: Click on 3D floor & drag arrow in robot heading direction.'
      : (state.mapMode === 'goal')
      ? '3D Nav Goal: Click on 3D floor & drag arrow towards target direction.'
      : (state.mapMode === 'waypoint')
      ? '3D Waypoint: Click & drag arrow on 3D floor to queue waypoint. Repeat for each point.'
      : (state.mapMode === 'home')
      ? '3D Set Home: Click on 3D floor & drag arrow towards docking heading.'
      : '3D View: Left-click to rotate, Right-click to pan, Scroll to zoom.';
  }
}

function setViewDimension(dim) {
  state.viewDimension = '3d';
  ensureViewport3D();
}

function initLayerToggles() {
  if (els.btnToggleGlobalCostmap) {
    els.btnToggleGlobalCostmap.addEventListener('click', () => {
      state.showGlobalCostmap = !state.showGlobalCostmap;
      els.btnToggleGlobalCostmap.classList.toggle('active', state.showGlobalCostmap);
      renderMap();
      showToast(state.showGlobalCostmap ? '🌐 Global Costmap: Visible' : '🌐 Global Costmap: Hidden', 1500);
    });
  }

  if (els.btnToggleLocalCostmap) {
    els.btnToggleLocalCostmap.addEventListener('click', () => {
      state.showLocalCostmap = !state.showLocalCostmap;
      els.btnToggleLocalCostmap.classList.toggle('active', state.showLocalCostmap);
      renderMap();
      showToast(state.showLocalCostmap ? '🎯 Local Costmap: Visible' : '🎯 Local Costmap: Hidden', 1500);
    });
  }

  if (els.btnToggleDenseWalls) {
    els.btnToggleDenseWalls.addEventListener('click', () => {
      state.showDenseWalls = !state.showDenseWalls;
      els.btnToggleDenseWalls.classList.toggle('active', state.showDenseWalls);
      if (state.viewport3d) {
        state.viewport3d.showDenseCloud = state.showDenseWalls;
        if (state.viewport3d.denseCloudPoints) {
          state.viewport3d.denseCloudPoints.visible = state.showDenseWalls;
        }
      }
      if (els.btn3dToggleDenseCloud) {
        els.btn3dToggleDenseCloud.classList.toggle('active', state.showDenseWalls);
      }
      showToast(state.showDenseWalls ? '☁ 3D Dense Walls: Visible' : '☁ 3D Dense Walls: Hidden', 1500);
    });
  }

  if (els.btn3dToggleDenseCloud) {
    els.btn3dToggleDenseCloud.addEventListener('click', () => {
      if (state.viewport3d) {
        const visible = state.viewport3d.toggleDenseCloud();
        state.showDenseWalls = visible;
        els.btn3dToggleDenseCloud.classList.toggle('active', visible);
        if (els.btnToggleDenseWalls) {
          els.btnToggleDenseWalls.classList.toggle('active', visible);
        }
        showToast(visible ? '☁ 3D Dense Walls: ON' : '☁ 3D Dense Walls: OFF', 1500);
      }
    });
  }

  if (els.btn3dToggleFloor) {
    const updateFloorBtn = (hidden) => {
      els.btn3dToggleFloor.innerHTML = hidden ? '🟦 Floor: Hidden' : '🟦 Floor: Visible';
      els.btn3dToggleFloor.title = hidden ? 'Floor points hidden. Click to show blue ground dots' : 'Floor points visible. Click to hide blue ground dots';
      els.btn3dToggleFloor.classList.toggle('active', hidden);
    };

    const initialHidden = (localStorage.getItem('amr_3d_hide_floor') !== 'false');
    updateFloorBtn(initialHidden);

    els.btn3dToggleFloor.addEventListener('click', () => {
      if (state.viewport3d) {
        const isHidden = state.viewport3d.toggleFloorPoints();
        updateFloorBtn(isHidden);
        showToast(isHidden ? '🟦 Floor points hidden (Clean 3D walls & persons)' : '🟦 Floor points visible', 1500);
      }
    });
  }

  if (els.btn3dToggleStyle) {
    const updateStyleBtn = (style) => {
      const isSq = (style === 'flat_squares');
      els.btn3dToggleStyle.innerHTML = isSq ? '⏹️ Style: Flat Squares' : '⏺️ Style: Points';
      els.btn3dToggleStyle.title = isSq ? 'Current: Flat Squares (RViz). Click to switch to Points' : 'Current: Points (RViz). Click to switch to Flat Squares';
    };

    const savedStyle = localStorage.getItem('amr_3d_point_style') || 'flat_squares';
    updateStyleBtn(savedStyle);

    els.btn3dToggleStyle.addEventListener('click', () => {
      if (state.viewport3d) {
        const newStyle = state.viewport3d.togglePointCloudStyle();
        updateStyleBtn(newStyle);
        showToast(newStyle === 'flat_squares' ? '3D Style: Flat Squares (RViz)' : '3D Style: Points (RViz)', 1500);
      }
    });
  }
}

let isPollingLidar = false;
let isPollingPointCloud = false;

function pollLidarScan() {
  if (state.activeTab !== 'tab-map') return;

  // 1. 2D downsampled scan overlay in 3D
  if (!isPollingLidar) {
    isPollingLidar = true;
    fetchWithTimeout('/api/scan', {}, 3000)
      .then(r => r.json())
      .then(data => {
        isPollingLidar = false;
        if (data && data.points) {
          state.latestScanPoints = data.points;
          if (state.viewport3d) {
            state.viewport3d.updateLidar(data);
          }
        }
      })
      .catch(() => {
        isPollingLidar = false;
      });
  }

  // 2. 3D dense point cloud vision of walls (from Livox /cloud_registered and /Laser_map)
  if (state.showDenseWalls && !isPollingPointCloud) {
    isPollingPointCloud = true;
    fetchWithTimeout('/api/pointcloud', {}, 3000)
      .then(r => r.json())
      .then(data => {
        isPollingPointCloud = false;
        if (data && state.viewport3d) {
          const mapPts = data.map_points || (data.has_3d_map ? data.points : []);
          const mapFrame = data.map_frame_id || (data.has_3d_map ? data.frame_id : 'camera_init');
          const scanPts = data.scan_points || (!data.has_3d_map ? data.points : []);
          const scanFrame = data.scan_frame_id || data.frame_id || 'camera_init';
          state.viewport3d.updateDensePointCloud(mapPts, mapFrame, scanPts, scanFrame);
        }
      })
      .catch(() => {
        isPollingPointCloud = false;
      });
  }
}

// -----------------------------------------------------------------------------
// Maps Manager
// -----------------------------------------------------------------------------
function initMapsManager() {
  if (els.btnRefreshMaps) {
    els.btnRefreshMaps.addEventListener('click', fetchMapsList);
  }

  if (els.btnSaveMapSubmit) {
    els.btnSaveMapSubmit.addEventListener('click', () => {
      const name = els.newMapNameInput ? els.newMapNameInput.value.trim() : '';
      if (!name) {
        showToast('Please enter a map name');
        return;
      }
      saveMap(name);
    });
  }
}

function saveMap(name) {
  if (els.saveMapFeedback) els.saveMapFeedback.textContent = '⏳ Saving map to disk...';
  fetch('/api/maps/save', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ name })
  })
    .then(r => r.json())
    .then(data => {
      if (data.success) {
        showToast(`✅ ${data.message}`, 4000, 'success');
        if (els.saveMapFeedback) {
          const badges = [];
          if (data.has_3d) badges.push('3D PCD/PLY');
          if (data.has_2d) badges.push('2D Nav2 Map');
          els.saveMapFeedback.textContent = `✅ Saved: ${data.map_name} (${badges.join(' + ') || 'Complete'})`;
        }
        // Immediately fetch updated maps list without delay
        fetchMapsList();
        // Automatically display in RViz frame
        setTimeout(() => previewSavedMap(data.map_name), 150);
      } else {
        showToast(`❌ ${data.message}`, 4000, 'error');
        if (els.saveMapFeedback) {
          els.saveMapFeedback.textContent = `❌ ${data.message}`;
        }
      }
    })
    .catch(err => {
      showToast(`❌ Save map failed: ${err}`, 4000, 'error');
      if (els.saveMapFeedback) els.saveMapFeedback.textContent = '❌ Network error saving map';
    });
}

function fetchMapsList() {
  fetch('/api/maps')
    .then(r => r.json())
    .then(data => {
      state.mapsList = data.maps || [];
      renderMapsTable();
      populateNavMapDropdown();
    })
    .catch(() => {});
}

function renderMapsTable() {
  if (!els.mapsTableBody) return;
  if (state.mapsList.length === 0) {
    els.mapsTableBody.innerHTML = '<tr><td colspan="4" style="text-align:center; padding:15px; color:var(--text-muted);">No saved maps found in maps/ directory.</td></tr>';
    return;
  }

  els.mapsTableBody.innerHTML = state.mapsList.map(m => `
    <tr>
      <td><strong>${m.name}</strong></td>
      <td>
        <code style="font-size:11px;">${m.yaml_file}</code>
        ${m.has_pcd ? '<span style="font-size:10px; font-weight:600; padding:2px 5px; border-radius:3px; background:rgba(59,130,246,0.2); color:#60a5fa; margin-left:3px;" title="3D Point Cloud Available">3D PCD</span>' : ''}
        ${m.has_pgm ? '<span style="font-size:10px; font-weight:600; padding:2px 5px; border-radius:3px; background:rgba(34,197,94,0.2); color:#4ade80; margin-left:3px;" title="2D Nav2 Occupancy Grid">2D Nav</span>' : ''}
      </td>
      <td style="font-size:11px; color:var(--text-muted);">${m.modified}</td>
      <td>
        <div style="display:flex; gap:6px;">
          <button class="btn btn-primary btn-xs" onclick="previewSavedMap('${m.name}')" title="Preview map in RViz frame">👁 Preview</button>
          <button class="btn btn-secondary btn-xs" onclick="selectMapForNav('${m.path}')" title="Select for Nav2 Navigation">Use Nav</button>
          <button class="btn btn-danger btn-xs" onclick="deleteMap('${m.name}')" title="Delete map and associated files">🗑 Delete</button>
        </div>
      </td>
    </tr>
  `).join('');
}

function populateNavMapDropdown() {
  if (!els.navMapSelect) return;
  els.navMapSelect.innerHTML = state.mapsList.map(m => `
    <option value="${m.path}">${m.name} (${m.yaml_file})</option>
  `).join('');
}

window.selectMapForNav = function(path) {
  if (els.navMapSelect) {
    els.navMapSelect.value = path;
  }
  const mapName = path.split('/').pop().replace(/\.yaml$/, '');
  state.activeMap = mapName;
  loadHomePose();
  fetch(`/api/maps/${encodeURIComponent(mapName)}/preview`).catch(() => {});
  showToast(`Selected map for Nav2: ${mapName}`, 2000, 'success');
};

window.deleteMap = function(mapName) {
  if (!confirm(`Are you sure you want to permanently delete map "${mapName}" (including 2D and 3D files)?`)) {
    return;
  }
  fetch(`/api/maps/${encodeURIComponent(mapName)}`, {
    method: 'DELETE'
  })
    .then(r => r.json())
    .then(data => {
      if (data.success) {
        showToast(`🗑 ${data.message}`, 3000, 'success');
        fetchMapsList();
        if (els.saveMapFeedback) els.saveMapFeedback.textContent = '';
      } else {
        showToast(`❌ ${data.message}`, 4000, 'error');
      }
    })
    .catch(err => {
      showToast(`❌ Delete map failed: ${err}`, 4000, 'error');
    });
};

// -----------------------------------------------------------------------------
// RViz-Style Map Frame Viewport
// -----------------------------------------------------------------------------
const rvizMapState = {
  canvas: null,
  ctx: null,
  mapImage: null,
  mapMeta: null,
  mapName: 'None',
  zoom: 1.0,
  pan: { x: 0, y: 0 },
  isPanning: false,
  startPan: { x: 0, y: 0 },
  initialized: false
};

function initRvizFrame() {
  const canvas = document.getElementById('rvizFrameCanvas');
  const container = document.getElementById('rvizViewportContainer');
  if (!canvas || !container) return;

  rvizMapState.canvas = canvas;
  rvizMapState.ctx = canvas.getContext('2d');

  function resizeRvizCanvas() {
    if (!container || !canvas) return;
    const rect = container.getBoundingClientRect();
    if (rect.width > 0 && rect.height > 0) {
      canvas.width = rect.width;
      canvas.height = rect.height;
      renderRvizFrame();
    }
  }

  window.addEventListener('resize', resizeRvizCanvas);
  resizeRvizCanvas();

  // Mouse pan & zoom
  canvas.addEventListener('mousedown', (e) => {
    if (e.button === 0) {
      rvizMapState.isPanning = true;
      rvizMapState.startPan = { x: e.clientX - rvizMapState.pan.x, y: e.clientY - rvizMapState.pan.y };
    }
  });

  window.addEventListener('mousemove', (e) => {
    if (rvizMapState.isPanning) {
      rvizMapState.pan.x = e.clientX - rvizMapState.startPan.x;
      rvizMapState.pan.y = e.clientY - rvizMapState.startPan.y;
      renderRvizFrame();
    }
  });

  window.addEventListener('mouseup', () => {
    rvizMapState.isPanning = false;
  });

  // Touch pan & pinch zoom for mobile phones
  let initialTouchDist = null;
  canvas.addEventListener('touchstart', (e) => {
    if (e.touches.length === 1) {
      rvizMapState.isPanning = true;
      rvizMapState.startPan = { x: e.touches[0].clientX - rvizMapState.pan.x, y: e.touches[0].clientY - rvizMapState.pan.y };
    } else if (e.touches.length === 2) {
      rvizMapState.isPanning = false;
      initialTouchDist = Math.hypot(
        e.touches[0].clientX - e.touches[1].clientX,
        e.touches[0].clientY - e.touches[1].clientY
      );
    }
  }, { passive: false });

  canvas.addEventListener('touchmove', (e) => {
    e.preventDefault();
    if (e.touches.length === 1 && rvizMapState.isPanning) {
      rvizMapState.pan.x = e.touches[0].clientX - rvizMapState.startPan.x;
      rvizMapState.pan.y = e.touches[0].clientY - rvizMapState.startPan.y;
      renderRvizFrame();
    } else if (e.touches.length === 2 && initialTouchDist) {
      const dist = Math.hypot(
        e.touches[0].clientX - e.touches[1].clientX,
        e.touches[0].clientY - e.touches[1].clientY
      );
      const factor = dist / initialTouchDist;
      rvizMapState.zoom = Math.max(0.2, Math.min(10.0, rvizMapState.zoom * factor));
      initialTouchDist = dist;
      renderRvizFrame();
    }
  }, { passive: false });

  canvas.addEventListener('touchend', () => {
    rvizMapState.isPanning = false;
    initialTouchDist = null;
  });

  // Wheel zoom
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    const zoomFactor = e.deltaY < 0 ? 1.15 : 0.87;
    const rect = canvas.getBoundingClientRect();
    const mouseX = e.clientX - rect.left;
    const mouseY = e.clientY - rect.top;

    rvizMapState.pan.x = mouseX - (mouseX - rvizMapState.pan.x) * zoomFactor;
    rvizMapState.pan.y = mouseY - (mouseY - rvizMapState.pan.y) * zoomFactor;
    rvizMapState.zoom = Math.max(0.1, Math.min(15.0, rvizMapState.zoom * zoomFactor));
    renderRvizFrame();
  }, { passive: false });

  // Buttons
  const btnZoomIn = document.getElementById('btnRvizZoomIn');
  const btnZoomOut = document.getElementById('btnRvizZoomOut');
  const btnReset = document.getElementById('btnRvizReset');
  const btnCenterRobot = document.getElementById('btnRvizCenterRobot');
  const btnClear = document.getElementById('btnRvizClear');

  if (btnZoomIn) btnZoomIn.onclick = () => { rvizMapState.zoom *= 1.25; renderRvizFrame(); };
  if (btnZoomOut) btnZoomOut.onclick = () => { rvizMapState.zoom /= 1.25; renderRvizFrame(); };
  if (btnReset) btnReset.onclick = () => fitRvizMap();
  if (btnCenterRobot) btnCenterRobot.onclick = () => centerRvizOnRobot();
  if (btnClear) btnClear.onclick = () => clearRvizFrame();

  rvizMapState.initialized = true;
  renderRvizFrame();
}

window.previewSavedMap = function(mapName) {
  state.activeMap = mapName;
  loadHomePose();
  showToast(`Loading map '${mapName}' in RViz frame...`, 1500);
  fetch(`/api/maps/${mapName}/preview`)
    .then(r => r.json())
    .then(data => {
      if (!data.success && data.error) {
        showToast(`❌ Could not load map: ${data.error}`, 3500, 'error');
        return;
      }
      const img = new Image();
      img.onload = () => {
        rvizMapState.mapImage = img;
        rvizMapState.mapMeta = {
          width: data.width,
          height: data.height,
          resolution: data.resolution,
          origin_x: data.origin_x,
          origin_y: data.origin_y
        };
        rvizMapState.mapName = data.name;

        // Update HUD
        const nameEl = document.getElementById('rvizActiveMapName');
        const resEl = document.getElementById('rvizResDisplay');
        const sizeEl = document.getElementById('rvizSizeDisplay');
        const statusEl = document.getElementById('rvizStatusBadge');
        const emptyEl = document.getElementById('rvizEmptyOverlay');

        if (nameEl) nameEl.textContent = `${data.name}.yaml`;
        if (resEl) resEl.textContent = `${data.resolution.toFixed(3)} m/px`;
        if (sizeEl) sizeEl.textContent = `${(data.width * data.resolution).toFixed(1)}m × ${(data.height * data.resolution).toFixed(1)}m`;
        if (statusEl) {
          statusEl.textContent = 'Preview Active';
          statusEl.className = 'badge badge-running';
        }
        if (emptyEl) emptyEl.style.display = 'none';

        fitRvizMap();
      };
      img.src = 'data:image/png;base64,' + data.png_base64;
    })
    .catch(err => {
      showToast(`❌ Failed to preview map: ${err}`, 3500, 'error');
    });
};

function fitRvizMap() {
  const canvas = rvizMapState.canvas;
  if (!canvas || !rvizMapState.mapImage) {
    if (canvas) {
      rvizMapState.pan.x = canvas.width / 2;
      rvizMapState.pan.y = canvas.height / 2;
      rvizMapState.zoom = 1.0;
      renderRvizFrame();
    }
    return;
  }
  const imgW = rvizMapState.mapImage.width;
  const imgH = rvizMapState.mapImage.height;

  const scale = Math.min((canvas.width * 0.85) / imgW, (canvas.height * 0.85) / imgH);
  rvizMapState.zoom = Math.max(0.2, scale);
  rvizMapState.pan.x = (canvas.width - imgW * rvizMapState.zoom) / 2;
  rvizMapState.pan.y = (canvas.height - imgH * rvizMapState.zoom) / 2;
  renderRvizFrame();
}

function centerRvizOnRobot() {
  const canvas = rvizMapState.canvas;
  const meta = rvizMapState.mapMeta;
  if (!canvas || !meta) return;

  const robotMapX = (state.robotPose.x - meta.origin_x) / meta.resolution;
  const robotMapY = meta.height - ((state.robotPose.y - meta.origin_y) / meta.resolution);

  rvizMapState.pan.x = canvas.width / 2 - robotMapX * rvizMapState.zoom;
  rvizMapState.pan.y = canvas.height / 2 - robotMapY * rvizMapState.zoom;
  renderRvizFrame();
}

window.clearRvizFrame = function() {
  rvizMapState.mapImage = null;
  rvizMapState.mapMeta = null;
  rvizMapState.mapName = 'None';

  const nameEl = document.getElementById('rvizActiveMapName');
  const resEl = document.getElementById('rvizResDisplay');
  const sizeEl = document.getElementById('rvizSizeDisplay');
  const statusEl = document.getElementById('rvizStatusBadge');
  const emptyEl = document.getElementById('rvizEmptyOverlay');

  if (nameEl) nameEl.textContent = 'None';
  if (resEl) resEl.textContent = '--';
  if (sizeEl) sizeEl.textContent = '--';
  if (statusEl) {
    statusEl.textContent = 'Status: Standby';
    statusEl.className = 'badge';
  }
  if (emptyEl) emptyEl.style.display = 'flex';

  renderRvizFrame();
};

function renderRvizFrame() {
  const canvas = rvizMapState.canvas;
  const ctx = rvizMapState.ctx;
  if (!canvas || !ctx) return;

  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // 1. Dark RViz Slate Background
  ctx.fillStyle = '#0a0d14';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  // 2. RViz Grid (Standard 1.0m grid with minor grid)
  const res = (rvizMapState.mapMeta && rvizMapState.mapMeta.resolution) ? rvizMapState.mapMeta.resolution : 0.05;
  const pixelsPerMeter = (1.0 / res) * rvizMapState.zoom;

  if (pixelsPerMeter > 4) {
    ctx.lineWidth = 1;
    // Origin in canvas coordinates
    let originCanvasX = rvizMapState.pan.x;
    let originCanvasY = rvizMapState.pan.y;

    if (rvizMapState.mapMeta) {
      const origX = -rvizMapState.mapMeta.origin_x / rvizMapState.mapMeta.resolution;
      const origY = rvizMapState.mapMeta.height - (-rvizMapState.mapMeta.origin_y / rvizMapState.mapMeta.resolution);
      originCanvasX = rvizMapState.pan.x + origX * rvizMapState.zoom;
      originCanvasY = rvizMapState.pan.y + origY * rvizMapState.zoom;
    }

    // Draw grid lines
    ctx.strokeStyle = '#141d2b';
    const startX = originCanvasX % pixelsPerMeter;
    for (let x = startX; x < canvas.width; x += pixelsPerMeter) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, canvas.height);
      ctx.stroke();
    }
    const startY = originCanvasY % pixelsPerMeter;
    for (let y = startY; y < canvas.height; y += pixelsPerMeter) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(canvas.width, y);
      ctx.stroke();
    }

    // Major center lines through origin
    ctx.strokeStyle = 'rgba(239, 68, 68, 0.4)'; // Red for X
    ctx.beginPath();
    ctx.moveTo(0, originCanvasY);
    ctx.lineTo(canvas.width, originCanvasY);
    ctx.stroke();

    ctx.strokeStyle = 'rgba(34, 197, 94, 0.4)'; // Green for Y
    ctx.beginPath();
    ctx.moveTo(originCanvasX, 0);
    ctx.lineTo(originCanvasX, canvas.height);
    ctx.stroke();
  }

  // 3. Render Map Image
  if (rvizMapState.mapImage) {
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(
      rvizMapState.mapImage,
      rvizMapState.pan.x,
      rvizMapState.pan.y,
      rvizMapState.mapImage.width * rvizMapState.zoom,
      rvizMapState.mapImage.height * rvizMapState.zoom
    );

    // 4. Draw Map Origin Coordinate Frame Triad ([0,0] in RViz)
    if (rvizMapState.mapMeta) {
      const origMapPixelX = -rvizMapState.mapMeta.origin_x / rvizMapState.mapMeta.resolution;
      const origMapPixelY = rvizMapState.mapMeta.height - (-rvizMapState.mapMeta.origin_y / rvizMapState.mapMeta.resolution);
      const originX = rvizMapState.pan.x + origMapPixelX * rvizMapState.zoom;
      const originY = rvizMapState.pan.y + origMapPixelY * rvizMapState.zoom;

      const triadLen = 40;
      // Red +X axis arrow (East)
      ctx.strokeStyle = '#ef4444';
      ctx.fillStyle = '#ef4444';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(originX, originY);
      ctx.lineTo(originX + triadLen, originY);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(originX + triadLen, originY, 4, 0, Math.PI * 2);
      ctx.fill();

      // Green +Y axis arrow (North in world, up on canvas)
      ctx.strokeStyle = '#22c55e';
      ctx.fillStyle = '#22c55e';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(originX, originY);
      ctx.lineTo(originX, originY - triadLen);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(originX, originY - triadLen, 4, 0, Math.PI * 2);
      ctx.fill();

      // Label
      ctx.font = '10px monospace';
      ctx.fillStyle = '#ffffff';
      ctx.fillText('map (0,0)', originX + 6, originY + 14);
    }

    // 5. Draw Robot Frame Marker & Footprint (base_link) matching amr.urdf.xacro & Nav2
    if (rvizMapState.mapMeta) {
      const meta = rvizMapState.mapMeta;
      const robotMapX = (state.robotPose.x - meta.origin_x) / meta.resolution;
      const robotMapY = meta.height - ((state.robotPose.y - meta.origin_y) / meta.resolution);
      const rx = rvizMapState.pan.x + robotMapX * rvizMapState.zoom;
      const ry = rvizMapState.pan.y + robotMapY * rvizMapState.zoom;

      ctx.save();
      ctx.translate(rx, ry);
      ctx.rotate(-state.robotPose.yaw);

      // Dimensions from amr.urdf.xacro: body_length=0.35m, body_width=0.22m
      const bodyLenM = 0.35;
      const bodyWidthM = 0.22;
      const rWidthPx = (bodyLenM / meta.resolution) * rvizMapState.zoom;
      const rHeightPx = (bodyWidthM / meta.resolution) * rvizMapState.zoom;

      // Nav2 collision footprint envelope: [ [0.19, 0.18], [0.19, -0.18], [-0.19, -0.18], [-0.19, 0.18] ]
      const fpLenPx = (0.38 / meta.resolution) * rvizMapState.zoom;
      const fpWidthPx = (0.36 / meta.resolution) * rvizMapState.zoom;
      ctx.strokeStyle = 'rgba(0, 210, 255, 0.45)';
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.strokeRect(-fpLenPx / 2, -fpWidthPx / 2, fpLenPx, fpWidthPx);
      ctx.setLineDash([]);

      // 4 Wheels (track_width=0.30m, wheelbase=0.20m, radius=0.075m, width=0.04m)
      ctx.fillStyle = '#0f172a';
      const wPxX = (0.10 / meta.resolution) * rvizMapState.zoom;
      const wPxY = (0.15 / meta.resolution) * rvizMapState.zoom;
      const wPxL = (0.15 / meta.resolution) * rvizMapState.zoom;
      const wPxW = Math.max(2, (0.04 / meta.resolution) * rvizMapState.zoom);
      ctx.fillRect(wPxX - wPxL / 2, -wPxY - wPxW / 2, wPxL, wPxW);
      ctx.fillRect(wPxX - wPxL / 2, wPxY - wPxW / 2, wPxL, wPxW);
      ctx.fillRect(-wPxX - wPxL / 2, -wPxY - wPxW / 2, wPxL, wPxW);
      ctx.fillRect(-wPxX - wPxL / 2, wPxY - wPxW / 2, wPxL, wPxW);

      // Chassis body box (0.35m x 0.22m, Industrial Blue matching URDF)
      ctx.fillStyle = 'rgba(31, 102, 178, 0.60)';
      ctx.strokeStyle = '#00d2ff';
      ctx.lineWidth = 1.5;
      ctx.fillRect(-rWidthPx / 2, -rHeightPx / 2, rWidthPx, rHeightPx);
      ctx.strokeRect(-rWidthPx / 2, -rHeightPx / 2, rWidthPx, rHeightPx);

      // Livox Mid-360 LiDAR puck (x = +0.105m)
      const lPxX = (0.105 / meta.resolution) * rvizMapState.zoom;
      ctx.fillStyle = '#00d2ff';
      ctx.beginPath();
      ctx.arc(lPxX, 0, Math.max(3, (0.03 / meta.resolution) * rvizMapState.zoom), 0, Math.PI * 2);
      ctx.fill();

      // Heading arrow forward (+X)
      ctx.fillStyle = '#00ff88';
      ctx.beginPath();
      ctx.moveTo(rWidthPx / 2 + 12, 0);
      ctx.lineTo(rWidthPx / 2 - 2, -6);
      ctx.lineTo(rWidthPx / 2 - 2, 6);
      ctx.closePath();
      ctx.fill();

      // Coordinate Triad at Robot Base (base_link frame)
      ctx.strokeStyle = '#ef4444'; // Red for X forward
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(24, 0);
      ctx.stroke();

      ctx.strokeStyle = '#22c55e'; // Green for Y left
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(0, -24);
      ctx.stroke();

      ctx.restore();

      // Text label
      ctx.font = '10px monospace';
      ctx.fillStyle = '#00d2ff';
      ctx.fillText(`base_link [${state.robotPose.x.toFixed(2)}, ${state.robotPose.y.toFixed(2)}] (0.35m × 0.22m)`, rx + 12, ry - 12);
    }
  }
}

// -----------------------------------------------------------------------------
// Terminal Logs
// -----------------------------------------------------------------------------
function initLogs() {
  if (els.logTabs) {
    els.logTabs.querySelectorAll('.log-tab-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        els.logTabs.querySelectorAll('.log-tab-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        state.activeLogCategory = btn.dataset.log;
        fetchLogs();
      });
    });
  }

  if (els.btnClearLogs) {
    els.btnClearLogs.addEventListener('click', () => {
      if (els.terminalOutput) els.terminalOutput.textContent = '';
    });
  }
}

let isFetchingLogs = false;
function fetchLogs() {
  if (isFetchingLogs) return;
  isFetchingLogs = true;

  fetchWithTimeout(`/api/processes/${state.activeLogCategory}/logs?lines=100`, {}, 3000)
    .then(r => r.json())
    .then(data => {
      isFetchingLogs = false;
      if (els.terminalOutput && data.logs) {
        els.terminalOutput.textContent = data.logs.join('\n') || '[No logs yet]';
        if (els.autoScrollLogs && els.autoScrollLogs.checked) {
          els.terminalWindow.scrollTop = els.terminalWindow.scrollHeight;
        }
      }
    })
    .catch(() => {
      isFetchingLogs = false;
    });
}

// -----------------------------------------------------------------------------
// OTA Software Update
// -----------------------------------------------------------------------------
function initOTA() {
  if (els.btnOtaCheck) {
    els.btnOtaCheck.addEventListener('click', () => {
      checkOtaStatus();
    });
  }
  if (els.btnOtaApply) {
    els.btnOtaApply.addEventListener('click', () => {
      if (!confirm('⚠️ This will pull the latest code from GitHub, rebuild all ROS 2 packages, and may take several minutes.\n\nRunning processes (Base, Nav2, SLAM) should be stopped first.\n\nContinue?')) return;
      applyOtaUpdate();
    });
  }
}

function checkOtaStatus() {
  if (state.otaChecking) return;
  state.otaChecking = true;
  if (els.btnOtaCheck) els.btnOtaCheck.disabled = true;
  if (els.btnOtaCheck) els.btnOtaCheck.textContent = '🔍 Checking...';
  if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'CHECKING...'; els.otaStatusBadge.className = 'badge'; }

  fetchWithTimeout('/api/ota/status', {}, 7000)
    .then(r => r.json())
    .then(data => {
      state.otaChecking = false;
      if (els.btnOtaCheck) { els.btnOtaCheck.disabled = false; els.btnOtaCheck.textContent = '🔍 Check for Updates'; }

      if (data.is_offline) {
        if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'OFFLINE'; els.otaStatusBadge.className = 'badge badge-stopped'; }
        if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = data.status_note || 'Robot is offline (no internet access)';
        if (els.btnOtaApply) els.btnOtaApply.disabled = true;
        if (els.otaChangelog) els.otaChangelog.innerHTML = '<p style="color:var(--text-secondary);font-size:13px;">ℹ️ Connect robot to an internet Wi-Fi network to check for GitHub updates.</p>';
        return;
      }

      if (data.error) {
        if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'ERROR'; els.otaStatusBadge.className = 'badge badge-danger'; }
        if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = data.error;
        if (els.btnOtaApply) els.btnOtaApply.disabled = true;
        showToast('⚠️ OTA check: ' + data.error, 4000);
        return;
      }

      if (els.otaCurrentVersion) els.otaCurrentVersion.textContent = data.current_version || '--';
      if (els.otaCommitsBehind) els.otaCommitsBehind.textContent = data.commits_behind;
      if (els.otaLastChecked) els.otaLastChecked.textContent = data.last_checked || 'Just now';

      state.otaHasUpdates = data.has_updates;

      if (data.has_updates) {
        if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'UPDATE AVAILABLE'; els.otaStatusBadge.className = 'badge badge-danger'; }
        if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = `${data.commits_behind} new commit(s) available`;
        if (els.btnOtaApply) els.btnOtaApply.disabled = false;
        showToast(`🔔 ${data.commits_behind} update(s) available!`, 3000);

        // Show changelog
        if (els.otaChangelog && data.changelog && data.changelog.length > 0) {
          els.otaChangelog.innerHTML = '<ul style="margin:0; padding-left:20px;">' +
            data.changelog.map(line => `<li style="margin-bottom:4px;"><code>${line}</code></li>`).join('') +
            '</ul>';
        }
      } else {
        if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'UP TO DATE'; els.otaStatusBadge.className = 'badge badge-running'; }
        if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = 'System is up to date';
        if (els.btnOtaApply) els.btnOtaApply.disabled = true;
        if (els.otaChangelog) els.otaChangelog.innerHTML = '<p>✅ No new changes available. Your robot is running the latest version.</p>';
        showToast('✅ Software is up to date!', 2000);
      }
    })
    .catch(err => {
      state.otaChecking = false;
      if (els.btnOtaCheck) { els.btnOtaCheck.disabled = false; els.btnOtaCheck.textContent = '🔍 Check for Updates'; }
      if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'OFFLINE'; els.otaStatusBadge.className = 'badge badge-stopped'; }
      if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = 'Network check timed out';
    });
}

function applyOtaUpdate() {
  if (state.otaUpdating) return;
  state.otaUpdating = true;
  if (els.btnOtaApply) { els.btnOtaApply.disabled = true; els.btnOtaApply.textContent = '⏳ Updating...'; }
  if (els.btnOtaCheck) els.btnOtaCheck.disabled = true;
  if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'UPDATING...'; els.otaStatusBadge.className = 'badge badge-running'; }
  if (els.otaLogBadge) { els.otaLogBadge.textContent = 'RUNNING'; els.otaLogBadge.className = 'badge badge-running'; }
  if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = 'Pulling & rebuilding...';

  fetch('/api/ota/update', { method: 'POST' })
    .then(r => r.json())
    .then(data => {
      showToast(data.message, 3000);
      if (data.success) {
        // Start polling OTA logs
        pollOtaLogs();
      } else {
        state.otaUpdating = false;
        if (els.btnOtaApply) { els.btnOtaApply.disabled = false; els.btnOtaApply.textContent = '⬇️ Download & Install Update'; }
        if (els.btnOtaCheck) els.btnOtaCheck.disabled = false;
      }
    })
    .catch(() => {
      state.otaUpdating = false;
      if (els.btnOtaApply) { els.btnOtaApply.disabled = false; els.btnOtaApply.textContent = '⬇️ Download & Install Update'; }
      if (els.btnOtaCheck) els.btnOtaCheck.disabled = false;
      showToast('Failed to start update', 3000);
    });
}

function pollOtaLogs() {
  fetch('/api/ota/logs')
    .then(r => r.json())
    .then(data => {
      if (els.otaTerminalOutput && data.logs) {
        els.otaTerminalOutput.textContent = data.logs.join('\n') || '[Waiting for output...]';
        // Auto-scroll
        const termWin = els.otaTerminalOutput.parentElement;
        if (termWin) termWin.scrollTop = termWin.scrollHeight;
      }

      if (data.running) {
        // Continue polling
        setTimeout(pollOtaLogs, 800);
      } else {
        // Update finished
        state.otaUpdating = false;
        if (els.btnOtaApply) { els.btnOtaApply.textContent = '⬇️ Download & Install Update'; }
        if (els.btnOtaCheck) els.btnOtaCheck.disabled = false;

        if (data.exit_code === 0) {
          if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'UPDATED ✓'; els.otaStatusBadge.className = 'badge badge-running'; }
          if (els.otaLogBadge) { els.otaLogBadge.textContent = 'SUCCESS'; els.otaLogBadge.className = 'badge badge-running'; }
          if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = 'Update installed successfully!';
          if (els.btnOtaApply) els.btnOtaApply.disabled = true;
          showToast('🎉 OTA update installed successfully! Restart robot processes to use the new version.', 6000);
          // Refresh version info
          setTimeout(checkOtaStatus, 2000);
        } else {
          if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'UPDATE FAILED'; els.otaStatusBadge.className = 'badge badge-danger'; }
          if (els.otaLogBadge) { els.otaLogBadge.textContent = 'FAILED'; els.otaLogBadge.className = 'badge badge-danger'; }
          if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = `Update failed (exit code ${data.exit_code})`;
          if (els.btnOtaApply) els.btnOtaApply.disabled = false;
          showToast('⚠️ OTA update failed! Check logs for details.', 5000);
        }
      }
    })
    .catch(() => {
      // Retry on network error during update
      if (state.otaUpdating) {
        setTimeout(pollOtaLogs, 2000);
      }
    });
}

// -----------------------------------------------------------------------------
// Authentication & Security System (Change Password Support)
// -----------------------------------------------------------------------------
function initAuth() {
  const loginModal = document.getElementById('loginModal');
  const loginForm = document.getElementById('loginForm');
  const loginIdInput = document.getElementById('loginId');
  const loginPwdInput = document.getElementById('loginPassword');
  const loginError = document.getElementById('loginError');
  const btnTogglePwd = document.getElementById('btnTogglePassword');
  const userPill = document.getElementById('userPill');
  const userDisplayBadge = document.getElementById('userDisplayBadge');
  const btnLogout = document.getElementById('btnLogout');

  // Change Password Modal Elements
  const changePwdModal = document.getElementById('changePasswordModal');
  const changePwdForm = document.getElementById('changePasswordForm');
  const btnOpenChangePwd = document.getElementById('btnOpenChangePwd');
  const btnForgotChangePwd = document.getElementById('btnForgotChangePwd');
  const btnCloseChangePwd = document.getElementById('btnCloseChangePwd');
  const btnCancelChangePwd = document.getElementById('btnCancelChangePwd');
  const currentPwdInput = document.getElementById('currentPassword');
  const newPwdInput = document.getElementById('newPassword');
  const confirmPwdInput = document.getElementById('confirmNewPassword');
  const changePwdError = document.getElementById('changePwdError');
  const changePwdSuccess = document.getElementById('changePwdSuccess');

  let wasLoggedBeforeOpenChangePwd = false;

  function showLogin() {
    if (loginModal) {
      loginModal.classList.remove('hidden');
      loginModal.style.removeProperty('display');
      loginModal.style.setProperty('display', 'flex', 'important');
    }
    if (userPill) userPill.style.display = 'none';
    if (loginError) loginError.style.display = 'none';
    if (loginIdInput) loginIdInput.value = '';
    if (loginPwdInput) loginPwdInput.value = '';
    // Pause video feed on login screen to keep UI fast & responsive
    if (els.cameraStream && els.cameraStream.src.includes('/video_feed')) {
      els.cameraStream.src = '';
    }
  }

  function hideLogin() {
    if (loginModal) {
      loginModal.classList.add('hidden');
      loginModal.style.setProperty('display', 'none', 'important');
    }
    if (userPill) userPill.style.display = 'flex';
    const savedUser = localStorage.getItem('hulc_user') || 'HULC1.0';
    if (userDisplayBadge) userDisplayBadge.textContent = `👤 ${savedUser}`;

    // Start video feed only when authenticated on Dashboard
    if (state.activeTab === 'tab-dashboard' && els.cameraStream && !els.cameraStream.src.includes('/video_feed')) {
      els.cameraStream.src = '/video_feed';
    }
  }

  function openChangePassword() {
    wasLoggedBeforeOpenChangePwd = (localStorage.getItem('hulc_authenticated') === 'true');
    if (changePwdModal) {
      changePwdModal.classList.remove('hidden');
      changePwdModal.style.setProperty('display', 'flex', 'important');
      changePwdModal.style.setProperty('opacity', '1', 'important');
      changePwdModal.style.setProperty('visibility', 'visible', 'important');
      changePwdModal.style.setProperty('pointer-events', 'auto', 'important');
      changePwdModal.style.setProperty('z-index', '1000050', 'important');
    }
    if (currentPwdInput) currentPwdInput.value = '';
    if (newPwdInput) newPwdInput.value = '';
    if (confirmPwdInput) confirmPwdInput.value = '';
    if (changePwdError) changePwdError.style.display = 'none';
    if (changePwdSuccess) changePwdSuccess.style.display = 'none';
    setTimeout(() => { if (currentPwdInput) currentPwdInput.focus(); }, 100);
  }

  function closeChangePassword() {
    if (changePwdModal) {
      changePwdModal.classList.add('hidden');
      changePwdModal.style.setProperty('display', 'none', 'important');
      changePwdModal.style.setProperty('opacity', '0', 'important');
      changePwdModal.style.setProperty('visibility', 'hidden', 'important');
      changePwdModal.style.setProperty('pointer-events', 'none', 'important');
    }
    if (!wasLoggedBeforeOpenChangePwd) {
      showLogin();
    }
  }

  // Attach change password button triggers
  if (btnOpenChangePwd) {
    btnOpenChangePwd.addEventListener('click', (e) => {
      e.preventDefault();
      e.stopPropagation();
      openChangePassword();
    });
  }
  if (btnForgotChangePwd) {
    btnForgotChangePwd.addEventListener('click', (e) => {
      e.preventDefault();
      e.stopPropagation();
      openChangePassword();
    });
  }
  if (btnCloseChangePwd) {
    btnCloseChangePwd.addEventListener('click', (e) => {
      e.preventDefault();
      e.stopPropagation();
      closeChangePassword();
    });
  }
  if (btnCancelChangePwd) {
    btnCancelChangePwd.addEventListener('click', (e) => {
      e.preventDefault();
      e.stopPropagation();
      closeChangePassword();
    });
  }

  // Check persistent session
  const urlParams = new URLSearchParams(window.location.search);
  const isAuth = (sessionStorage.getItem('hulc_session_token') === 'true') ||
                 (urlParams.get('bypass_auth') === '1');
  if (isAuth) {
    hideLogin();
  } else {
    showLogin();
  }

  // Password visibility is handled directly via window.toggleFieldPassword / window.toggleLoginPassword

  // Handle Login Submission via secure endpoint
  if (loginForm) {
    loginForm.addEventListener('submit', (e) => {
      e.preventDefault();
      e.stopPropagation();
      if (window.doLogin) {
        window.doLogin();
      }
      return false;
    });
  }

  // Handle Change Password Form Submission
  if (changePwdForm) {
    changePwdForm.addEventListener('submit', (e) => {
      e.preventDefault();
      e.stopPropagation();
      if (window.doChangePassword) {
        window.doChangePassword();
      }
      return false;
    });
  }

  // Logout button
  if (btnLogout) {
    btnLogout.addEventListener('click', (e) => {
      e.preventDefault();
      try {
        localStorage.removeItem('hulc_authenticated');
        localStorage.removeItem('hulc_user');
        sessionStorage.removeItem('hulc_authenticated');
        sessionStorage.removeItem('hulc_user');
      } catch (_) {}
      showLogin();
      showToast('🔒 Logged out of HULC 1.0 Control Station.');
    });
  }
}

// -----------------------------------------------------------------------------
// Wi-Fi & Network Management
// -----------------------------------------------------------------------------
function initWifi() {
  const btnRefresh = document.getElementById('btnWifiRefreshStatus');
  const btnScan = document.getElementById('btnWifiScan');
  const btnConnect = document.getElementById('btnWifiConnect');
  const btnHotspot = document.getElementById('btnToggleHotspot');
  const btnDefaultWifi = document.getElementById('btnConnectDefaultWifi');
  const btnRefreshSaved = document.getElementById('btnWifiRefreshSaved');
  const btnCopyMdns = document.getElementById('btnCopyMdnsUrl');
  const btnCopyDirectIp = document.getElementById('btnCopyDirectIpUrl');
  const mdnsUrlPill = document.getElementById('mdnsUrlPill');

  if (btnRefresh) {
    btnRefresh.addEventListener('click', () => fetchWifiStatus(true));
  }
  if (btnScan) {
    btnScan.addEventListener('click', () => scanWifiNetworks(true));
  }
  if (btnConnect) {
    btnConnect.addEventListener('click', handleWifiConnect);
  }
  if (btnHotspot) {
    btnHotspot.addEventListener('click', () => handleHotspotToggle('start'));
  }
  if (btnDefaultWifi) {
    btnDefaultWifi.addEventListener('click', () => handleHotspotToggle('stop'));
  }
  if (btnRefreshSaved) {
    btnRefreshSaved.addEventListener('click', () => fetchSavedWifiNetworks(true));
  }

  if (mdnsUrlPill) {
    mdnsUrlPill.addEventListener('click', () => {
      const url = document.getElementById('mdnsUrlDisplay')?.textContent.trim() || 'http://gyrotronix.local:5000';
      navigator.clipboard.writeText(url).then(() => {
        showToast(`Copied ${url} to clipboard!`, 2000, 'success');
      }).catch(() => showToast(`URL: ${url}`, 2000));
    });
  }

  if (btnCopyMdns) {
    btnCopyMdns.addEventListener('click', () => {
      const url = document.getElementById('cardMdnsUrl')?.textContent.trim() || 'http://gyrotronix.local:5000';
      navigator.clipboard.writeText(url).then(() => {
        showToast(`Copied ${url}!`, 1500, 'success');
      });
    });
  }

  if (btnCopyDirectIp) {
    btnCopyDirectIp.addEventListener('click', () => {
      const url = document.getElementById('cardDirectIpUrl')?.textContent.trim() || '';
      if (url) {
        navigator.clipboard.writeText(url).then(() => {
          showToast(`Copied ${url}!`, 1500, 'success');
        });
      }
    });
  }

  fetchWifiStatus(false);
  fetchSavedWifiNetworks(false);
}

function fetchWifiStatus(userFeedback = false) {
  const badge = document.getElementById('wifiStatusBadge');
  const modeDisp = document.getElementById('wifiModeDisplay');
  const ssidDisp = document.getElementById('wifiSsidDisplay');
  const ipDisp = document.getElementById('wifiIpDisplay');
  const cardDirectIp = document.getElementById('cardDirectIpUrl');
  const btnHotspot = document.getElementById('btnToggleHotspot');

  fetchWithTimeout('/api/wifi/status', {}, 3000)
    .then(r => r.json())
    .then(data => {
      if (modeDisp) {
        if (data.hotspot_active) {
          modeDisp.textContent = '🔥 Hotspot (AP Mode)';
          modeDisp.style.color = '#f59e0b';
        } else if (data.connected) {
          modeDisp.textContent = '🌐 Router Wi-Fi (Client)';
          modeDisp.style.color = '#10b981';
        } else {
          modeDisp.textContent = '❌ Disconnected';
          modeDisp.style.color = '#ef4444';
        }
      }

      if (badge) {
        if (data.hotspot_active) {
          badge.textContent = 'HOTSPOT ACTIVE';
          badge.className = 'badge badge-warning';
        } else if (data.connected) {
          badge.textContent = 'CONNECTED';
          badge.className = 'badge badge-success';
        } else {
          badge.textContent = 'DISCONNECTED';
          badge.className = 'badge badge-danger';
        }
      }

      if (ssidDisp) ssidDisp.textContent = data.ssid || 'None';
      if (ipDisp) ipDisp.textContent = data.ip || 'No IP';
      if (cardDirectIp && data.ip_url) cardDirectIp.textContent = data.ip_url;

      if (btnHotspot) {
        if (data.hotspot_active) {
          btnHotspot.textContent = '⏹ Stop Hotspot';
          btnHotspot.className = 'btn btn-danger';
        } else {
          btnHotspot.textContent = '📡 Start Hotspot (HULC1.0-AMR)';
          btnHotspot.className = 'btn btn-warning';
        }
      }

      if (userFeedback) {
        showToast('Wi-Fi status updated', 1500, 'info');
      }
    })
    .catch(() => {
      if (userFeedback) showToast('Failed to get Wi-Fi status', 2000, 'error');
    });
}

function scanWifiNetworks(rescan = false) {
  const listEl = document.getElementById('wifiNetworkList');
  const loadingEl = document.getElementById('wifiScanLoading');
  if (loadingEl) loadingEl.style.display = 'block';

  fetchWithTimeout(`/api/wifi/scan?rescan=${rescan}`, {}, 8000)
    .then(r => r.json())
    .then(data => {
      if (loadingEl) loadingEl.style.display = 'none';
      if (!listEl) return;

      const networks = data.networks || [];
      if (networks.length === 0) {
        listEl.innerHTML = '<div style="color:var(--text-secondary);font-size:13px;padding:8px;">No Wi-Fi networks found. Try clicking "Scan Networks" again.</div>';
        return;
      }

      listEl.innerHTML = '';
      networks.forEach(net => {
        const item = document.createElement('div');
        item.style.cssText = `
          display: flex;
          justify-content: space-between;
          align-items: center;
          padding: 8px 12px;
          border-radius: 6px;
          background: ${net.in_use ? 'rgba(16, 185, 129, 0.15)' : 'rgba(255,255,255,0.03)'};
          border: 1px solid ${net.in_use ? 'rgba(16, 185, 129, 0.4)' : 'var(--border-color)'};
          cursor: pointer;
          transition: background 0.15s;
        `;
        item.onmouseover = () => { item.style.background = 'rgba(255,255,255,0.08)'; };
        item.onmouseout = () => { item.style.background = net.in_use ? 'rgba(16, 185, 129, 0.15)' : 'rgba(255,255,255,0.03)'; };

        const signalBars = net.signal > 75 ? '📶 4/4' : net.signal > 50 ? '📶 3/4' : net.signal > 25 ? '📶 2/4' : '📶 1/4';
        const lockIcon = net.security !== 'Open' && net.security !== '--' ? '🔒' : '🔓';

        item.innerHTML = `
          <div style="display: flex; align-items: center; gap: 8px;">
            <span style="font-weight: 600; font-size: 13px; color: ${net.in_use ? '#10b981' : 'var(--text-primary)'};">
              ${net.ssid} ${net.in_use ? '<span class="badge badge-success" style="font-size:10px;padding:2px 6px;">CONNECTED</span>' : ''}
            </span>
            <span style="font-size: 11px; color: var(--text-secondary);">${lockIcon} ${net.security}</span>
          </div>
          <div style="font-size: 12px; color: var(--text-secondary);">
            ${signalBars} (${net.signal}%)
          </div>
        `;

        item.addEventListener('click', () => {
          const ssidInput = document.getElementById('wifiSsidInput');
          const passInput = document.getElementById('wifiPasswordInput');
          if (ssidInput) ssidInput.value = net.ssid;
          if (passInput) {
            passInput.value = '';
            passInput.focus();
          }
          showToast(`Selected "${net.ssid}"`, 1500, 'info');
        });

        listEl.appendChild(item);
      });
    })
    .catch(() => {
      if (loadingEl) loadingEl.style.display = 'none';
      if (listEl) listEl.innerHTML = '<div style="color:#ef4444;font-size:13px;padding:8px;">Failed to scan Wi-Fi.</div>';
    });
}

function handleWifiConnect() {
  const ssidInput = document.getElementById('wifiSsidInput');
  const passInput = document.getElementById('wifiPasswordInput');
  const btn = document.getElementById('btnWifiConnect');

  const ssid = ssidInput?.value.trim();
  const password = passInput?.value.trim();

  if (!ssid) {
    showToast('Please enter or select a Wi-Fi SSID', 2000, 'warning');
    return;
  }

  if (!confirm(`Switch Wi-Fi and connect to "${ssid}"?\n\nNote: Your browser session will disconnect while the robot connects. If that happens, reconnect your laptop/phone to "${ssid}" and refresh.`)) {
    return;
  }

  if (btn) {
    btn.disabled = true;
    btn.textContent = 'Connecting...';
  }

  showToast(`Connecting to ${ssid}...`, 5000, 'info');

  fetch('/api/wifi/connect', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ ssid, password })
  })
    .then(r => r.json())
    .then(data => {
      if (btn) {
        btn.disabled = false;
        btn.textContent = '⚡ Connect';
      }
      if (data.success) {
        showToast(data.message || 'Connected successfully!', 3500, 'success');
        fetchWifiStatus();
      } else {
        showToast(data.message || 'Connection failed', 4000, 'error');
      }
    })
    .catch(() => {
      if (btn) {
        btn.disabled = false;
        btn.textContent = '⚡ Connect';
      }
      showToast('Network disconnected. Please reconnect to the new Wi-Fi and refresh.', 6000, 'warning');
    });
}

function fetchSavedWifiNetworks(userFeedback = false) {
  const listEl = document.getElementById('wifiSavedList');
  if (!listEl) return;

  fetch('/api/wifi/saved')
    .then(r => r.json())
    .then(data => {
      const saved = data.saved || [];
      if (saved.length === 0) {
        listEl.innerHTML = '<div style="color:var(--text-secondary);font-size:13px;padding:8px;">No saved Wi-Fi networks found.</div>';
        return;
      }

      listEl.innerHTML = '';
      saved.forEach(net => {
        const item = document.createElement('div');
        item.style.cssText = `
          display: flex;
          justify-content: space-between;
          align-items: center;
          padding: 8px 12px;
          border-radius: 6px;
          background: ${net.is_protected ? 'rgba(245, 158, 11, 0.08)' : 'rgba(255,255,255,0.03)'};
          border: 1px solid ${net.is_protected ? 'rgba(245, 158, 11, 0.3)' : 'var(--border-color)'};
        `;

        if (net.is_protected) {
          item.innerHTML = `
            <div style="display: flex; align-items: center; gap: 8px;">
              <span style="font-weight: 600; font-size: 13px; color: #f59e0b;">${net.name}</span>
              <span class="badge badge-warning" style="font-size: 10px; padding: 2px 6px;">🔒 SYSTEM HOTSPOT (PROTECTED)</span>
            </div>
            <div style="font-size: 11px; color: var(--text-secondary); font-style: italic;">
              Permanent (Cannot be removed)
            </div>
          `;
        } else {
          item.innerHTML = `
            <div style="display: flex; align-items: center; gap: 8px;">
              <span style="font-weight: 600; font-size: 13px; color: var(--text-primary);">${net.name}</span>
              <span style="font-size: 11px; color: var(--text-secondary);">${net.autoconnect ? '⚡ Autoconnect: Yes' : 'Manual'}</span>
            </div>
            <button class="btn btn-danger btn-xs" style="padding: 4px 10px;" data-name="${net.name}">
              🗑️ Forget Network
            </button>
          `;

          const forgetBtn = item.querySelector('button');
          if (forgetBtn) {
            forgetBtn.addEventListener('click', () => handleWifiForget(net.name));
          }
        }

        listEl.appendChild(item);
      });

      if (userFeedback) showToast('Saved networks refreshed', 1500, 'info');
    })
    .catch(() => {
      if (userFeedback) showToast('Failed to fetch saved networks', 2000, 'error');
    });
}

function handleWifiForget(name) {
  if (!name) return;

  if (!confirm(`Are you sure you want to forget saved network "${name}"?\n\nThe robot will no longer connect to it automatically.`)) {
    return;
  }

  showToast(`Removing "${name}"...`, 2000, 'info');

  fetch('/api/wifi/forget', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ name })
  })
    .then(r => r.json())
    .then(data => {
      if (data.success) {
        showToast(data.message || 'Network removed', 2500, 'success');
        fetchSavedWifiNetworks(false);
        fetchWifiStatus(false);
      } else {
        showToast(data.message || 'Failed to remove network', 3500, 'error');
      }
    })
    .catch(() => {
      showToast('Error sending forget request', 2500, 'error');
    });
}

function handleHotspotToggle(action) {
  const isStart = (action === 'start');
  const msg = isStart
    ? 'Start robot hotspot "HULC1.0-AMR"?\n\nYour current router connection will drop. Connect your laptop to "HULC1.0-AMR" and open http://192.168.4.1:5000'
    : 'Stop hotspot and reconnect to router Wi-Fi?';

  if (!confirm(msg)) return;

  showToast(isStart ? 'Starting hotspot...' : 'Stopping hotspot...', 3000, 'info');

  fetch('/api/wifi/hotspot', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action })
  })
    .then(r => r.json())
    .then(data => {
      showToast(data.message || 'Command executed', 3000, data.success ? 'success' : 'error');
      fetchWifiStatus();
    })
    .catch(() => {
      showToast('Network switched. Reconnect to robot network.', 5000, 'info');
    });
}

// -----------------------------------------------------------------------------
// Global Phone Touch Protection: Disable Right-Click / Context Menu on Phone
// -----------------------------------------------------------------------------
document.addEventListener('contextmenu', (e) => {
  if (e.target.tagName !== 'INPUT' && e.target.tagName !== 'TEXTAREA') {
    e.preventDefault();
    return false;
  }
}, { passive: false });

// -----------------------------------------------------------------------------
// Initialization & High-Frequency Polling Timers (Zero-Delay Error Detection)
// -----------------------------------------------------------------------------
document.addEventListener('DOMContentLoaded', () => {
  initAuth();
  initTabs();
  initSpeedSliders();
  initJoystick();
  initDPad();
  initKeyboard();
  initVideoControls();
  initProcessControls();
  initMapCanvas();
  initMapsManager();
  initRvizFrame();
  initLogs();
  initWaypointPanel();
  init3DViewport();
  initLayerToggles();
  initOTA();
  initWifi();

  fetchMapsList();
  pollProcesses();
  pollTelemetry();
  pollWaypointStatus();
  loadHomePose();

  // Optimized, responsive polling loops
  setInterval(pollTelemetry, 300);      // 3.3 Hz (fast updates for velocity/heading/pose without lag)
  setInterval(pollProcesses, 2500);     // 0.4 Hz (processes only change when user starts/stops)
  setInterval(pollWaypointStatus, 4000);// 0.25 Hz backup (waypoint state is synced live inside pollTelemetry)
  setInterval(pollLidarScan, 700);      // 1.4 Hz (smooth LiDAR wall points overlay)

  // Map updates (cached & only fetched when on tab-map)
  setInterval(() => {
    if (state.activeTab === 'tab-map') {
      fetchMapData();
    }
  }, 1200);

  // Logs polling (only when on tab-logs)
  setInterval(() => {
    if (state.activeTab === 'tab-logs') {
      fetchLogs();
    }
  }, 1500);

  // Screen Wake Lock (prevents monitor/display from going to sleep or turning black after 10 minutes)
  let wakeLock = null;
  async function acquireWakeLock() {
    try {
      if ('wakeLock' in navigator) {
        wakeLock = await navigator.wakeLock.request('screen');
        wakeLock.addEventListener('release', () => { wakeLock = null; });
      }
    } catch (_) {}
  }
  acquireWakeLock();
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'visible' && !wakeLock) {
      acquireWakeLock();
    }
  });
});
