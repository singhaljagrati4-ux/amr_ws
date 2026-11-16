/**
 * AMR Control Station - Frontend Controller
 */

// Global State
const state = {
  activeTab: 'tab-dashboard',
  linearSpeed: 0.5,
  angularSpeed: 1.0,
  isTeleopActive: false,
  teleopTimer: null,
  currentCmd: { linear: 0.0, angular: 0.0 },
  activeLogCategory: 'system',
  mapMode: 'pan', // 'pan', 'goal', 'initial_pose', 'waypoint'
  pan: { x: 0, y: 0 },
  zoom: 1.0,
  isPanning: false,
  startPan: { x: 0, y: 0 },
  dragStartGoal: null,
  mapImage: null,
  mapMetadata: null,
  plannedPath: [],
  robotPose: { x: 0, y: 0, yaw: 0 },
  mapsList: [],
  goalMarker: null,
  // Waypoint queue
  waypointQueue: [],           // [{x, y, yaw, label}, ...]
  wpMissionStatus: 'idle',     // matches backend: idle|running|succeeded|failed|cancelled
  wpCurrentIndex: 0,
  wpTotal: 0,
  // OTA state
  otaChecking: false,
  otaUpdating: false,
  otaHasUpdates: false
};

// UI Elements
const els = {
  urlPill: document.getElementById('urlPill'),
  activeUrlDisplay: document.getElementById('activeUrlDisplay'),
  estopBtn: document.getElementById('estopBtn'),
  tabBtns: document.querySelectorAll('.tab-btn'),
  tabContents: document.querySelectorAll('.tab-content'),
  toast: document.getElementById('toast'),

  // Sliders
  linearSlider: document.getElementById('linearSlider'),
  angularSlider: document.getElementById('angularSlider'),
  linearValDisplay: document.getElementById('linearValDisplay'),
  angularValDisplay: document.getElementById('angularValDisplay'),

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
  odomBadge: document.getElementById('odomBadge'),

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
  btnResetView: document.getElementById('btnResetView'),
  btnSaveQuickMap: document.getElementById('btnSaveQuickMap'),
  mapInstruction: document.getElementById('mapInstruction'),
  mapModeDisplay: document.getElementById('mapModeDisplay'),
  mapSizeDisplay: document.getElementById('mapSizeDisplay'),
  mapResolutionDisplay: document.getElementById('mapResolutionDisplay'),

  // Waypoint Queue Panel
  wpList: document.getElementById('wpList'),
  wpEmptyMsg: document.getElementById('wpEmptyMsg'),
  wpMissionBadge: document.getElementById('wpMissionBadge'),
  wpProgressRow: document.getElementById('wpProgressRow'),
  wpProgressLabel: document.getElementById('wpProgressLabel'),
  wpProgressFill: document.getElementById('wpProgressFill'),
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

  // Network
  networkDetails: document.getElementById('networkDetails'),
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
// Toast & Utility
// -----------------------------------------------------------------------------
function showToast(msg, duration = 3000) {
  if (!els.toast) return;
  els.toast.textContent = msg;
  els.toast.classList.add('show');
  setTimeout(() => {
    els.toast.classList.remove('show');
  }, duration);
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

      if (target === 'tab-map') {
        resizeCanvas();
        fetchMapData();
      } else if (target === 'tab-maps-manager') {
        fetchMapsList();
      } else if (target === 'tab-network') {
        fetchNetworkDetails();
      } else if (target === 'tab-ota') {
        checkOtaStatus();
      }
    });
  });

  // URL Copy
  if (els.urlPill) {
    els.urlPill.addEventListener('click', () => {
      const url = els.activeUrlDisplay.textContent.trim();
      navigator.clipboard.writeText(url).then(() => {
        showToast(`Copied ${url} to clipboard!`);
      }).catch(() => {
        showToast(`URL: ${url}`);
      });
    });
  }

  // E-Stop
  if (els.estopBtn) {
    els.estopBtn.addEventListener('click', () => {
      fetch('/api/estop', { method: 'POST' })
        .then(res => res.json())
        .then(() => {
          showToast('🛑 EMERGENCY STOP ACTIVATED: Zero velocity sent!', 4000);
          resetTeleop();
        });
    });
  }
}

// -----------------------------------------------------------------------------
// Teleoperation & Speed Sliders
// -----------------------------------------------------------------------------
function initSpeedSliders() {
  if (els.linearSlider) {
    els.linearSlider.addEventListener('input', (e) => {
      state.linearSpeed = parseFloat(e.target.value);
      els.linearValDisplay.textContent = state.linearSpeed.toFixed(2) + ' m/s';
    });
  }
  if (els.angularSlider) {
    els.angularSlider.addEventListener('input', (e) => {
      state.angularSpeed = parseFloat(e.target.value);
      els.angularValDisplay.textContent = state.angularSpeed.toFixed(2) + ' rad/s';
    });
  }
}

function sendTeleop(linear, angular) {
  fetch('/api/teleop', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ linear, angular })
  }).catch(() => {});
}

function startTeleopLoop(linear, angular) {
  state.currentCmd.linear = linear;
  state.currentCmd.angular = angular;
  if (!state.isTeleopActive) {
    state.isTeleopActive = true;
    sendTeleop(linear, angular);
    state.teleopTimer = setInterval(() => {
      if (state.isTeleopActive) {
        sendTeleop(state.currentCmd.linear, state.currentCmd.angular);
      }
    }, 100);
  }
}

function stopTeleopLoop() {
  state.isTeleopActive = false;
  state.currentCmd.linear = 0.0;
  state.currentCmd.angular = 0.0;
  if (state.teleopTimer) {
    clearInterval(state.teleopTimer);
    state.teleopTimer = null;
  }
  sendTeleop(0.0, 0.0);
}

function resetTeleop() {
  stopTeleopLoop();
  if (els.joystickStick) {
    els.joystickStick.style.transform = 'translate(0px, 0px)';
  }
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
    { id: 'btnTurnLeft', lin: 0.7, ang: 1 },
    { id: 'btnTurnRight', lin: 0.7, ang: -1 },
    { id: 'btnRotateLeft', lin: 0, ang: 1.2 },
    { id: 'btnRotateRight', lin: 0, ang: -1.2 },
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
    });
  }
  if (els.btnStopNavigation) {
    els.btnStopNavigation.addEventListener('click', () => stopProcess('navigation'));
  }
}

function startProcess(name, args) {
  fetch(`/api/processes/${name}/start`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(args)
  })
    .then(r => r.json())
    .then(data => {
      showToast(data.message);
      pollProcesses();
    });
}

function stopProcess(name) {
  fetch(`/api/processes/${name}/stop`, { method: 'POST' })
    .then(r => r.json())
    .then(data => {
      showToast(data.message);
      pollProcesses();
    });
}

function pollProcesses() {
  fetch('/api/processes')
    .then(r => r.json())
    .then(status => {
      updateProcessBadge('robot_base', status.robot_base, els.btnStartBase, els.btnStopBase, els.statusBase);
      updateProcessBadge('mapping', status.mapping, els.btnStartMapping, els.btnStopMapping, els.statusMapping);
      updateProcessBadge('navigation', status.navigation, els.btnStartNavigation, els.btnStopNavigation, els.statusNavigation);
    })
    .catch(() => {});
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
// Telemetry Poller
// -----------------------------------------------------------------------------
function pollTelemetry() {
  fetch('/api/telemetry')
    .then(r => r.json())
    .then(data => {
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

      // Hardware Interlock Status (Teensy feedback: EM & ALM1..4)
      if (els.telemHwSafety) {
        if (data.teensy_em === 1) {
          els.telemHwSafety.innerHTML = '<span class="badge badge-danger">🛑 ESTOP PRESSED (Power OFF)</span>';
        } else if (data.hardware_fault) {
          const alms = (data.active_alarms && data.active_alarms.length > 0) ? data.active_alarms.join(', ') : 'Active';
          els.telemHwSafety.innerHTML = `<span class="badge badge-danger">⚠️ DRIVER ALARM (${alms})</span>`;
        } else {
          els.telemHwSafety.innerHTML = '<span class="badge badge-running">NORMAL (Drivers ON)</span>';
        }
      }

      // Repaint map canvas with updated robot pose
      if (state.activeTab === 'tab-map') {
        renderMap();
      }
    })
    .catch(() => {});
}

// -----------------------------------------------------------------------------
// Interactive 2D Map Canvas
// -----------------------------------------------------------------------------
function initMapCanvas() {
  const canvas = els.mapCanvas;
  const viewport = els.canvasViewport;
  if (!canvas || !viewport) return;

  window.addEventListener('resize', resizeCanvas);

  // Tools
  els.toolPan.addEventListener('click', () => setMapMode('pan'));
  els.toolGoal.addEventListener('click', () => setMapMode('goal'));
  els.toolInitialPose.addEventListener('click', () => setMapMode('initial_pose'));
  if (els.toolWaypoint) els.toolWaypoint.addEventListener('click', () => setMapMode('waypoint'));
  els.btnResetView.addEventListener('click', centerOnRobot);

  els.btnSaveQuickMap.addEventListener('click', () => {
    const name = prompt('Enter map name:', `map_${Date.now()}`);
    if (name) {
      saveMap(name);
    }
  });

  // Pan & Zoom events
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
    if (state.isPanning && state.mapMode === 'pan') {
      const rect = canvas.getBoundingClientRect();
      const mouseX = e.clientX - rect.left;
      const mouseY = e.clientY - rect.top;
      state.pan.x = mouseX - state.startPan.x;
      state.pan.y = mouseY - state.startPan.y;
      renderMap();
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

      const worldCoords = screenToWorld(state.dragStartGoal.x, state.dragStartGoal.y);
      if (worldCoords) {
        if (state.mapMode === 'goal') {
          sendNavGoal(worldCoords.x, worldCoords.y, yaw);
          state.goalMarker = { x: worldCoords.x, y: worldCoords.y, yaw: yaw };
        } else if (state.mapMode === 'initial_pose') {
          sendInitialPose(worldCoords.x, worldCoords.y, yaw);
        } else if (state.mapMode === 'waypoint') {
          addWaypointToQueue(worldCoords.x, worldCoords.y, yaw);
          // Stay in waypoint mode so user can keep clicking more points
          state.dragStartGoal = null;
          renderMap();
          return;
        }
      }
      state.dragStartGoal = null;
      setMapMode('pan');
      renderMap();
    }
  });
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
  state.mapMode = mode;
  [els.toolPan, els.toolGoal, els.toolInitialPose, els.toolWaypoint].filter(Boolean).forEach(b => b.classList.remove('active'));

  if (mode === 'pan') {
    els.toolPan.classList.add('active');
    els.mapModeDisplay.textContent = 'Mode: Pan & Zoom';
    els.mapInstruction.textContent = 'Click & drag map to navigate viewport.';
  } else if (mode === 'goal') {
    els.toolGoal.classList.add('active');
    els.mapModeDisplay.textContent = 'Mode: Set Nav Goal';
    els.mapInstruction.textContent = 'Click & drag arrow on target location to send Nav2 Goal.';
  } else if (mode === 'initial_pose') {
    els.toolInitialPose.classList.add('active');
    els.mapModeDisplay.textContent = 'Mode: 2D Pose Estimate';
    els.mapInstruction.textContent = 'Click & drag arrow where the robot physically is to set 2D Pose.';
  } else if (mode === 'waypoint') {
    if (els.toolWaypoint) els.toolWaypoint.classList.add('active');
    els.mapModeDisplay.textContent = 'Mode: Add Waypoint';
    els.mapInstruction.textContent = 'Click & drag to place a waypoint with orientation. Repeat for each goal.';
  }
}

function fetchMapData() {
  fetch('/api/map')
    .then(r => r.json())
    .then(data => {
      if (!data.has_map) return;
      state.mapMetadata = data;
      state.plannedPath = data.planned_path || [];

      if (els.mapSizeDisplay) {
        els.mapSizeDisplay.textContent = `${data.width} x ${data.height}`;
      }
      if (els.mapResolutionDisplay) {
        els.mapResolutionDisplay.textContent = `Res: ${data.resolution}m`;
      }

      if (data.png_base64) {
        const img = new Image();
        img.onload = () => {
          state.mapImage = img;
          if (state.pan.x === 0 && state.pan.y === 0) {
            centerOnRobot();
          } else {
            renderMap();
          }
        };
        img.src = 'data:image/png;base64,' + data.png_base64;
      }
    })
    .catch(() => {});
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
  renderMap();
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

  // 5. Draw Robot Footprint & Arrow
  const scrRobot = worldToScreen(state.robotPose.x, state.robotPose.y);
  if (scrRobot) {
    ctx.save();
    ctx.translate(scrRobot.x, scrRobot.y);
    // Canvas Y is down, in ROS standard yaw angle is counter-clockwise, so negate:
    ctx.rotate(-state.robotPose.yaw);

    // Glowing circle halo
    ctx.fillStyle = 'rgba(0, 210, 255, 0.25)';
    ctx.beginPath();
    ctx.arc(0, 0, 16, 0, Math.PI * 2);
    ctx.fill();

    // Robot body chevron
    ctx.fillStyle = '#00d2ff';
    ctx.beginPath();
    ctx.moveTo(14, 0);
    ctx.lineTo(-10, -10);
    ctx.lineTo(-5, 0);
    ctx.lineTo(-10, 10);
    ctx.closePath();
    ctx.fill();

    // Outline
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.stroke();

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
      showToast(`🎯 Nav Goal dispatched: (${x.toFixed(2)}, ${y.toFixed(2)})`);
    });
}

function sendInitialPose(x, y, yaw) {
  fetch('/api/nav/initial_pose', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ x, y, yaw })
  })
    .then(r => r.json())
    .then(data => {
      showToast(`📍 2D Pose Estimate sent: (${x.toFixed(2)}, ${y.toFixed(2)})`);
    });
}

// -----------------------------------------------------------------------------
// Waypoint Queue
// -----------------------------------------------------------------------------

function addWaypointToQueue(x, y, yaw) {
  const idx = state.waypointQueue.length + 1;
  const wp = { x, y, yaw, label: `WP${idx}` };
  state.waypointQueue.push(wp);
  renderWaypointList();
  renderMap();
  showToast(`📌 Waypoint ${idx} added at (${x.toFixed(2)}, ${y.toFixed(2)})`);
}

function removeWaypoint(idx) {
  state.waypointQueue.splice(idx, 1);
  // Relabel remaining
  state.waypointQueue.forEach((wp, i) => { wp.label = `WP${i + 1}`; });
  renderWaypointList();
  renderMap();
}

function clearWaypointQueue() {
  state.waypointQueue = [];
  state.wpMissionStatus = 'idle';
  state.wpCurrentIndex = 0;
  state.wpTotal = 0;
  renderWaypointList();
  renderWaypointStatus();
  renderMap();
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

    return `
      <li class="${cls}">
        <span class="wp-num">${statusIcon}</span>
        <div style="flex:1; overflow:hidden;">
          <div class="wp-label">${wp.label}</div>
          <div class="wp-coords">x:${wp.x.toFixed(2)} y:${wp.y.toFixed(2)}</div>
        </div>
        ${canRemove ? `<button class="wp-remove-btn" onclick="removeWaypoint(${idx})" title="Remove">✕</button>` : ''}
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
}

function initWaypointPanel() {
  if (els.btnStartMission) {
    els.btnStartMission.addEventListener('click', () => {
      if (state.waypointQueue.length === 0) {
        showToast('No waypoints in queue!');
        return;
      }
      fetch('/api/nav/waypoints', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ waypoints: state.waypointQueue })
      })
        .then(r => r.json())
        .then(data => {
          showToast(data.message);
          if (data.success) {
            state.wpMissionStatus = 'running';
            state.wpCurrentIndex = 0;
            state.wpTotal = state.waypointQueue.length;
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
          renderWaypointStatus();
          renderWaypointList();
        })
        .catch(() => showToast('Failed to cancel mission.'));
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
}

function pollWaypointStatus() {
  fetch('/api/nav/waypoints/status')
    .then(r => r.json())
    .then(data => {
      const prevStatus = state.wpMissionStatus;
      state.wpMissionStatus = data.status;
      state.wpCurrentIndex = data.current_index;
      state.wpTotal = data.total;

      renderWaypointStatus();

      // If mission just finished, also refresh waypoint list styling
      if (prevStatus !== data.status) {
        renderWaypointList();
        if (data.status === 'succeeded') showToast('🎉 Waypoint mission completed!', 4000);
        else if (data.status === 'failed') showToast('⚠️ Waypoint mission failed.', 4000);
      }
    })
    .catch(() => {});
}

// Make removeWaypoint accessible globally (called from inline onclick in list)
window.removeWaypoint = removeWaypoint;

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
  if (els.saveMapFeedback) els.saveMapFeedback.textContent = 'Saving map to disk...';
  fetch('/api/maps/save', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ name })
  })
    .then(r => r.json())
    .then(data => {
      showToast(data.message);
      if (els.saveMapFeedback) {
        els.saveMapFeedback.textContent = `Map saved as: ${data.map_name}.yaml`;
      }
      setTimeout(fetchMapsList, 2000);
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
    els.mapsTableBody.innerHTML = '<tr><td colspan="4">No saved maps found in maps/ directory.</td></tr>';
    return;
  }

  els.mapsTableBody.innerHTML = state.mapsList.map(m => `
    <tr>
      <td><strong>${m.name}</strong></td>
      <td><code>${m.yaml_file}</code> ${m.has_pgm ? '+ .pgm' : ''}</td>
      <td>${m.modified}</td>
      <td>
        <button class="btn btn-secondary btn-sm" onclick="selectMapForNav('${m.path}')">Use for Nav</button>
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
  showToast(`Selected map: ${path.split('/').pop()}`);
};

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

function fetchLogs() {
  fetch(`/api/processes/${state.activeLogCategory}/logs?lines=100`)
    .then(r => r.json())
    .then(data => {
      if (els.terminalOutput && data.logs) {
        els.terminalOutput.textContent = data.logs.join('\n') || '[No logs yet]';
        if (els.autoScrollLogs && els.autoScrollLogs.checked) {
          els.terminalWindow.scrollTop = els.terminalWindow.scrollHeight;
        }
      }
    })
    .catch(() => {});
}

// -----------------------------------------------------------------------------
// Network & Static IP Details
// -----------------------------------------------------------------------------
function fetchNetworkDetails() {
  if (!els.networkDetails) return;
  fetch('/api/system/network')
    .then(r => r.json())
    .then(data => {
      const ifaces = Object.values(data.interfaces || {});
      const connList = data.connections || [];

      els.networkDetails.innerHTML = `
        <div style="margin-bottom: 12px;">
          <strong>Active Access URL:</strong> 
          <a href="${data.active_url}" target="_blank" style="color: var(--accent-cyan);">${data.active_url}</a>
        </div>
        <table class="maps-table">
          <thead>
            <tr>
              <th>Interface</th>
              <th>Status</th>
              <th>IP Address</th>
              <th>Connection / Method</th>
            </tr>
          </thead>
          <tbody>
            ${ifaces.map(i => {
              const matchedConn = connList.find(c => c.device === i.name);
              return `
                <tr>
                  <td><strong>${i.name}</strong></td>
                  <td><span class="badge ${i.state === 'UP' ? 'badge-running' : 'badge-stopped'}">${i.state}</span></td>
                  <td><code>${i.ipv4 || 'No IPv4'}</code></td>
                  <td>${matchedConn ? `${matchedConn.name} (${matchedConn.method})` : '--'}</td>
                </tr>
              `;
            }).join('')}
          </tbody>
        </table>
      `;
    })
    .catch(() => {});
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

  fetch('/api/ota/status')
    .then(r => r.json())
    .then(data => {
      state.otaChecking = false;
      if (els.btnOtaCheck) { els.btnOtaCheck.disabled = false; els.btnOtaCheck.textContent = '🔍 Check for Updates'; }

      if (data.error) {
        if (els.otaStatusBadge) { els.otaStatusBadge.textContent = 'ERROR'; els.otaStatusBadge.className = 'badge badge-danger'; }
        if (els.otaUpdateStatus) els.otaUpdateStatus.textContent = data.error;
        if (els.btnOtaApply) els.btnOtaApply.disabled = true;
        showToast('⚠️ OTA check failed: ' + data.error, 4000);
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
      showToast('Failed to check for updates - network error', 3000);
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
// Initialization & Polling Timers
// -----------------------------------------------------------------------------
document.addEventListener('DOMContentLoaded', () => {
  initTabs();
  initSpeedSliders();
  initJoystick();
  initDPad();
  initKeyboard();
  initVideoControls();
  initProcessControls();
  initMapCanvas();
  initMapsManager();
  initLogs();
  initWaypointPanel();
  initOTA();

  fetchMapsList();
  pollProcesses();
  pollTelemetry();
  pollWaypointStatus();

  // Fast loop for telemetry and process monitoring
  setInterval(pollTelemetry, 400);
  setInterval(pollProcesses, 1500);
  setInterval(pollWaypointStatus, 1000);

  // Moderate loop for map updates
  setInterval(() => {
    if (state.activeTab === 'tab-map') {
      fetchMapData();
    }
  }, 1200);

  // Moderate loop for logs
  setInterval(() => {
    if (state.activeTab === 'tab-logs') {
      fetchLogs();
    }
  }, 1000);
});
