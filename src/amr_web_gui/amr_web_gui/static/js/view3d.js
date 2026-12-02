/**
 * AMR Control Station - 3D WebGL Viewport (Three.js)
 * Supports real-time 3D visualization during 2D/3D Mapping and Autonomous Navigation.
 */

class Viewport3D {
  constructor(containerId) {
    this.container = document.getElementById(containerId);
    if (!this.container) return;

    this.active = true;
    this.followRobot = false;
    this.showLidar = true;
    this.showDenseCloud = true;

    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.controls = null;

    // 3D Objects
    this.robotGroup = null;
    this.robotHalo = null;
    this.mapMesh = null;
    this.pathLine = null;
    this.lidarPoints = null;
    this.denseCloudPoints = null;
    this.liveScanPoints = null;
    this.waypointsGroup = null;
    this.gridHelper = null;

    // Point cloud style: 'points' (RViz smooth circular points) or 'flat_squares' (RViz Flat Squares)
    this.pointCloudStyle = localStorage.getItem('amr_3d_point_style') || 'points';
    this.squareTexture = null;
    this.circleTexture = null;

    // Floor Points Filtering: Hides confusing blue ground dots so only 3D walls & persons show
    this.hideFloorPoints = (localStorage.getItem('amr_3d_hide_floor') !== 'false');
    this.lastDenseCloudArgs = null;

    // Cache
    this.lastMapData = null;
    this.lastLidarPoints = [];
    this.lastDensePoints = [];
    this.lastPath = [];
    this.lastRobotPose = { x: 0, y: 0, yaw: 0 };
    this.lastWaypoints = [];
    this.activeWpIndex = 0;
    this.urdfYawOffset = parseFloat(localStorage.getItem('amr_urdf_yaw_offset') || '0');

    this.init();
  }

  createRosAxes(length = 0.4) {
    const group = new THREE.Group();
    const headLen = length * 0.25;
    const headWidth = length * 0.08;

    // In Three.js: ROS +X is Three.js +X (Red - Front / Heading)
    const dirX = new THREE.Vector3(1, 0, 0);
    const arrowX = new THREE.ArrowHelper(dirX, new THREE.Vector3(0, 0, 0), length, 0xef4444, headLen, headWidth);
    group.add(arrowX);

    // In Three.js: ROS +Y is Three.js -Z (Green - Left / Lateral)
    const dirY = new THREE.Vector3(0, 0, -1);
    const arrowY = new THREE.ArrowHelper(dirY, new THREE.Vector3(0, 0, 0), length, 0x22c55e, headLen, headWidth);
    group.add(arrowY);

    // In Three.js: ROS +Z is Three.js +Y (Blue - Up / Elevation)
    const dirZ = new THREE.Vector3(0, 1, 0);
    const arrowZ = new THREE.ArrowHelper(dirZ, new THREE.Vector3(0, 0, 0), length, 0x3b82f6, headLen, headWidth);
    group.add(arrowZ);

    return group;
  }

  getSquareTexture() {
    if (!this.squareTexture && window.THREE) {
      const canvas = document.createElement('canvas');
      canvas.width = 16;
      canvas.height = 16;
      const ctx = canvas.getContext('2d');
      ctx.fillStyle = '#ffffff';
      ctx.fillRect(0, 0, 16, 16);
      this.squareTexture = new THREE.CanvasTexture(canvas);
      this.squareTexture.magFilter = THREE.NearestFilter;
      this.squareTexture.minFilter = THREE.NearestFilter;
    }
    return this.squareTexture;
  }

  getCircleTexture() {
    if (!this.circleTexture && window.THREE) {
      const canvas = document.createElement('canvas');
      canvas.width = 32;
      canvas.height = 32;
      const ctx = canvas.getContext('2d');
      ctx.beginPath();
      ctx.arc(16, 16, 14, 0, Math.PI * 2);
      ctx.fillStyle = '#ffffff';
      ctx.fill();
      this.circleTexture = new THREE.CanvasTexture(canvas);
    }
    return this.circleTexture;
  }

  togglePointCloudStyle() {
    this.pointCloudStyle = (this.pointCloudStyle === 'flat_squares') ? 'points' : 'flat_squares';
    try {
      localStorage.setItem('amr_3d_point_style', this.pointCloudStyle);
    } catch (e) {}
    this.applyPointCloudStyle();
    return this.pointCloudStyle;
  }

  applyPointCloudStyle() {
    const isSquare = (this.pointCloudStyle === 'flat_squares');
    const texture = isSquare ? this.getSquareTexture() : this.getCircleTexture();
    const mapSize = isSquare ? 0.085 : 0.045;
    const scanSize = isSquare ? 0.075 : 0.040;

    if (this.denseCloudPoints && this.denseCloudPoints.material) {
      this.denseCloudPoints.material.map = texture;
      this.denseCloudPoints.material.size = mapSize;
      this.denseCloudPoints.material.needsUpdate = true;
    }
    if (this.liveScanPoints && this.liveScanPoints.material) {
      this.liveScanPoints.material.map = texture;
      this.liveScanPoints.material.size = scanSize;
      this.liveScanPoints.material.needsUpdate = true;
    }
  }

  init() {
    if (!window.THREE) {
      console.warn('[3D View] Three.js not loaded. Retrying in 500ms...');
      setTimeout(() => this.init(), 500);
      return;
    }

    const width = this.container.clientWidth || 800;
    const height = this.container.clientHeight || 600;

    // 1. Scene
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0a0d14);
    this.scene.fog = new THREE.FogExp2(0x0a0d14, 0.035);

    // 2. Camera (Perspective, ROS convention: Z up, Y forward in internal Three: X right, Y up, Z toward user)
    // We will align ROS frame: X = Three.js X, Y = -Three.js Z, Z = Three.js Y (Standard robotics camera)
    this.camera = new THREE.PerspectiveCamera(50, width / height, 0.1, 100);
    this.camera.position.set(0, 10, 8);

    // 3. Renderer
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' });
    this.renderer.setSize(width, height);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.container.appendChild(this.renderer.domElement);

    // WebGL Context Loss & Recovery handler (prevents permanent black screen)
    this.isContextLost = false;
    this.renderer.domElement.addEventListener('webglcontextlost', (e) => {
      e.preventDefault();
      console.warn('[3D View] WebGL context lost! Pausing render loop to prevent crash...');
      this.isContextLost = true;
    }, false);

    this.renderer.domElement.addEventListener('webglcontextrestored', () => {
      console.log('[3D View] WebGL context restored! Restoring 3D scene...');
      this.isContextLost = false;
      this.restoreSceneAfterContextLoss();
    }, false);

    // 4. OrbitControls
    if (window.THREE.OrbitControls) {
      this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
      this.controls.enableDamping = true;
      this.controls.dampingFactor = 0.08;
      this.controls.maxPolarAngle = Math.PI / 2 - 0.02; // Don't go below ground
      this.controls.minDistance = 1.0;
      this.controls.maxDistance = 50.0;
      this.controls.target.set(0, 0, 0);
    }

    // 5. Lights
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.65);
    this.scene.add(ambientLight);

    const dirLight = new THREE.DirectionalLight(0x00d2ff, 0.8);
    dirLight.position.set(10, 20, 10);
    dirLight.castShadow = true;
    this.scene.add(dirLight);

    const warmLight = new THREE.DirectionalLight(0xffa500, 0.4);
    warmLight.position.set(-10, 15, -10);
    this.scene.add(warmLight);

    // 6. Ground Grid & RViz Standard ROS Coordinate Axes
    this.gridHelper = new THREE.GridHelper(50, 50, 0x00d2ff, 0x1e293b);
    this.gridHelper.position.y = -0.01;
    this.scene.add(this.gridHelper);

    // Global Origin Axes (map frame (0,0,0): Red = +X East, Green = +Y North, Blue = +Z Up)
    this.worldAxes = this.createRosAxes(1.2);
    this.scene.add(this.worldAxes);

    // 7. Robot Model
    this.createRobotModel();

    // 8. Containers for Map, Path, Waypoints, LiDAR, Home Marker
    this.waypointsGroup = new THREE.Group();
    this.scene.add(this.waypointsGroup);
    this.createHomeMarkerSystem();

    this.createLidarSystem();
    this.createDenseCloudSystem();
    this.createPathObject();

    // 9. Interactive 3D Initial Pose & 3D Nav Goal System
    this.initInteractionSystem();

    // 10. Resize listener
    window.addEventListener('resize', () => this.onResize());

    // 11. Start render loop
    this.animate();
    console.log('[3D View] Three.js Viewport initialized.');
  }

  createRobotModel() {
    this.robotGroup = new THREE.Group();
    this.robotVisualGroup = new THREE.Group();

    // -------------------------------------------------------------
    // Robot Model Configured Exactly to Match amr.urdf.xacro:
    // body_length = 0.35m, body_width = 0.22m, body_height = 0.22m,
    // ground_clearance = 0.04m, wheel_radius = 0.075m, wheel_width = 0.04m,
    // track_width = 0.30m (y = ±0.15m), wheelbase half = 0.10m (x = ±0.10m),
    // livox_frame LiDAR at x = +0.105m, camera_link at x = +0.175m,
    // gps_link at x = -0.10m, base_link elevation z = 0.04m above base_footprint.
    // -------------------------------------------------------------

    // 1. Chassis Box (Industrial Blue matching URDF: rgba 0.15 0.50 0.80)
    const bodyGeo = new THREE.BoxGeometry(0.35, 0.22, 0.22);
    const bodyMat = new THREE.MeshStandardMaterial({
      color: 0x1f66b2,
      metalness: 0.6,
      roughness: 0.3
    });
    const bodyMesh = new THREE.Mesh(bodyGeo, bodyMat);
    // Center elevation in Three.js Y (ground_clearance 0.04 + body_height/2 0.11 = 0.15m)
    bodyMesh.position.set(0, 0.15, 0);
    bodyMesh.castShadow = true;
    this.robotVisualGroup.add(bodyMesh);

    // 2. Glowing Cyan Trim / Accent Strip
    const trimGeo = new THREE.BoxGeometry(0.352, 0.015, 0.222);
    const trimMat = new THREE.MeshBasicMaterial({ color: 0x00d2ff });
    const trimMesh = new THREE.Mesh(trimGeo, trimMat);
    trimMesh.position.set(0, 0.18, 0);
    this.robotVisualGroup.add(trimMesh);

    // 3. 4 Wheels (radius 0.075m, width 0.04m, track_width 0.30m, wheelbase ±0.10m)
    const wheelGeo = new THREE.CylinderGeometry(0.075, 0.075, 0.04, 20);
    const wheelMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.85 });
    // In Three.js: X is forward (+X), Y is elevation, Z is -ROS Y (so left is -0.15, right is +0.15)
    const wheelPositions = [
      [0.10, 0.075, -0.15],   // front_left
      [0.10, 0.075,  0.15],   // front_right
      [-0.10, 0.075, -0.15],  // rear_left
      [-0.10, 0.075,  0.15]   // rear_right
    ];
    wheelPositions.forEach(([x, y, z]) => {
      const w = new THREE.Mesh(wheelGeo, wheelMat);
      w.rotation.x = Math.PI / 2;
      w.position.set(x, y, z);
      this.robotVisualGroup.add(w);
    });

    // 4. Livox Mid-360 LiDAR Puck (Mounted 70 mm from front edge -> x = +0.105m, elevation = 0.285m)
    const lidarGeo = new THREE.CylinderGeometry(0.030, 0.030, 0.05, 24);
    const lidarMat = new THREE.MeshStandardMaterial({ color: 0x00d2ff, metalness: 0.8, roughness: 0.2 });
    const lidar = new THREE.Mesh(lidarGeo, lidarMat);
    lidar.position.set(0.105, 0.285, 0);
    this.robotVisualGroup.add(lidar);

    // LiDAR Optical Glass Ring
    const ringGeo = new THREE.CylinderGeometry(0.031, 0.031, 0.012, 24);
    const ringMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
    const ring = new THREE.Mesh(ringGeo, ringMat);
    ring.position.set(0.105, 0.295, 0);
    this.robotVisualGroup.add(ring);

    // 5. Intel RealSense D455 Camera (Mounted on front face at x = +0.175m, elevation = 0.194m)
    const cameraGeo = new THREE.BoxGeometry(0.03, 0.03, 0.10);
    const cameraMat = new THREE.MeshStandardMaterial({ color: 0x090d16, roughness: 0.5 });
    const camera = new THREE.Mesh(cameraGeo, cameraMat);
    camera.position.set(0.175 + 0.015, 0.194, 0);
    this.robotVisualGroup.add(camera);

    // Camera Dual Lens Apertures
    const lensGeo = new THREE.CylinderGeometry(0.008, 0.008, 0.004, 16);
    const lensMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8 });
    const lensL = new THREE.Mesh(lensGeo, lensMat);
    lensL.rotation.z = Math.PI / 2;
    lensL.position.set(0.192, 0.194, -0.035);
    this.robotVisualGroup.add(lensL);
    const lensR = new THREE.Mesh(lensGeo, lensMat);
    lensR.rotation.z = Math.PI / 2;
    lensR.position.set(0.192, 0.194, 0.035);
    this.robotVisualGroup.add(lensR);

    // 6. GPS Antenna (Mounted top rear at x = -0.10m, elevation = 0.27m)
    const gpsGeo = new THREE.CylinderGeometry(0.04, 0.04, 0.02, 24);
    const gpsMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.4 });
    const gps = new THREE.Mesh(gpsGeo, gpsMat);
    gps.position.set(-0.10, 0.27, 0);
    this.robotVisualGroup.add(gps);

    // 7. Forward Direction Arrow (Heading Indicator extending beyond front bumper)
    const arrowGeo = new THREE.ConeGeometry(0.05, 0.16, 16);
    const arrowMat = new THREE.MeshBasicMaterial({ color: 0x00d2ff });
    const arrow = new THREE.Mesh(arrowGeo, arrowMat);
    arrow.rotation.z = -Math.PI / 2; // Point forward along +X
    arrow.position.set(0.26, 0.15, 0);
    this.robotVisualGroup.add(arrow);

    // 8. Ground Halo Ring (Pulsing blue ground projector matching 0.35m x 0.22m footprint)
    const haloGeo = new THREE.RingGeometry(0.22, 0.28, 32);
    const haloMat = new THREE.MeshBasicMaterial({
      color: 0x00d2ff,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.4
    });
    this.robotHalo = new THREE.Mesh(haloGeo, haloMat);
    this.robotHalo.rotation.x = -Math.PI / 2;
    this.robotHalo.position.y = 0.01;
    this.robotVisualGroup.add(this.robotHalo);

    // Apply URDF Yaw Offset to visual chassis model so operator can align CAD frame with TF frame
    this.robotVisualGroup.rotation.y = this.urdfYawOffset;
    this.robotGroup.add(this.robotVisualGroup);

    // 9. Standard RViz ROS TF Coordinate Axes for base_link (Red = +X Front, Green = +Y Left, Blue = +Z Up)
    // Placed directly in robotGroup so the TF local frame remains true to ROS odometry / AMCL pose
    const rosAxes = this.createRosAxes(0.35);
    rosAxes.position.set(0, 0.04, 0); // Positioned at exact base_link elevation (ground clearance = 0.04m)
    this.robotGroup.add(rosAxes);

    this.scene.add(this.robotGroup);
  }

  restoreSceneAfterContextLoss() {
    this.lastMapBase64 = null;
    this.lastMapTimestamp = null;
    this.createLidarSystem();
    this.createDenseCloudSystem();
    this.createPathObject();
    if (this.lastMapData) {
      this.updateMap(this.lastMapData);
    }
  }

  createLidarSystem() {
    this.maxLidarPoints = 2000;
    const positions = new Float32Array(this.maxLidarPoints * 3);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setDrawRange(0, 0);

    const mat = new THREE.PointsMaterial({
      color: 0x22c55e,
      size: 0.09,
      transparent: true,
      opacity: 0.85
    });

    if (this.lidarPoints) {
      this.scene.remove(this.lidarPoints);
      if (this.lidarPoints.geometry) this.lidarPoints.geometry.dispose();
      if (this.lidarPoints.material) this.lidarPoints.material.dispose();
    }
    this.lidarPoints = new THREE.Points(geo, mat);
    this.scene.add(this.lidarPoints);
  }

  createDenseCloudSystem() {
    this.maxDensePoints = 40000;
    const geo = new THREE.BufferGeometry();
    const positions = new Float32Array(this.maxDensePoints * 3);
    const colors = new Float32Array(this.maxDensePoints * 3);
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    geo.setDrawRange(0, 0);

    const isSquare = (this.pointCloudStyle === 'flat_squares');
    const texture = isSquare ? this.getSquareTexture() : this.getCircleTexture();
    const mapSize = isSquare ? 0.085 : 0.045;
    const scanSize = isSquare ? 0.075 : 0.040;

    const mat = new THREE.PointsMaterial({
      size: mapSize,
      map: texture,
      vertexColors: true,
      transparent: true,
      opacity: 0.92,
      depthWrite: false
    });

    if (this.denseCloudPoints) {
      this.scene.remove(this.denseCloudPoints);
      if (this.denseCloudPoints.geometry) this.denseCloudPoints.geometry.dispose();
      if (this.denseCloudPoints.material) this.denseCloudPoints.material.dispose();
    }
    this.denseCloudPoints = new THREE.Points(geo, mat);
    this.denseCloudPoints.frustumCulled = false;
    this.scene.add(this.denseCloudPoints);

    // Real-time live scan overlay (/cloud_registered)
    this.maxLiveScanPoints = 8000;
    const scanGeo = new THREE.BufferGeometry();
    const scanPositions = new Float32Array(this.maxLiveScanPoints * 3);
    const scanColors = new Float32Array(this.maxLiveScanPoints * 3);
    scanGeo.setAttribute('position', new THREE.BufferAttribute(scanPositions, 3));
    scanGeo.setAttribute('color', new THREE.BufferAttribute(scanColors, 3));
    scanGeo.setDrawRange(0, 0);

    const scanMat = new THREE.PointsMaterial({
      size: scanSize,
      map: texture,
      vertexColors: true,
      transparent: true,
      opacity: 0.95,
      depthWrite: false
    });

    if (this.liveScanPoints) {
      this.scene.remove(this.liveScanPoints);
      if (this.liveScanPoints.geometry) this.liveScanPoints.geometry.dispose();
      if (this.liveScanPoints.material) this.liveScanPoints.material.dispose();
    }
    this.liveScanPoints = new THREE.Points(scanGeo, scanMat);
    this.liveScanPoints.frustumCulled = false;
    this.scene.add(this.liveScanPoints);
  }

  createPathObject() {
    this.maxPathPoints = 2000;
    const geo = new THREE.BufferGeometry();
    const positions = new Float32Array(this.maxPathPoints * 3);
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setDrawRange(0, 0);

    const mat = new THREE.LineBasicMaterial({ color: 0x00ff88, linewidth: 3 });

    if (this.pathLine) {
      this.scene.remove(this.pathLine);
      if (this.pathLine.geometry) this.pathLine.geometry.dispose();
      if (this.pathLine.material) this.pathLine.material.dispose();
    }
    this.pathLine = new THREE.Line(geo, mat);
    this.scene.add(this.pathLine);
  }

  updateRobotPose(x, y, yaw) {
    const prevX = this.lastRobotPose ? this.lastRobotPose.x : x;
    const prevY = this.lastRobotPose ? this.lastRobotPose.y : y;
    this.lastRobotPose = { x, y, yaw };
    if (!this.robotGroup) return;

    // ROS: X is forward, Y is left. Three.js: X is right, Z is back (-Z is forward).
    // Root robotGroup represents true ROS TF base_link pose
    this.robotGroup.position.set(x, 0, -y);
    this.robotGroup.rotation.y = yaw;

    // Robot visual group holds the URDF mesh with operator-adjusted alignment offset
    if (this.robotVisualGroup) {
      this.robotVisualGroup.rotation.y = this.urdfYawOffset;
    }

    if (this.followRobot && this.controls && this.camera) {
      const dx = x - prevX;
      const dz = -(y - prevY);
      this.camera.position.x += dx;
      this.camera.position.z += dz;
      this.controls.target.set(x, 0, -y);
    }
  }

  rotateUrdfFrame() {
    // Cycles through 0°, 90°, 180°, 270° (-90°) to align GUI URDF with local coordinate frame
    this.urdfYawOffset = (this.urdfYawOffset + Math.PI / 2) % (Math.PI * 2);
    // Keep within [0, 2*PI)
    if (this.urdfYawOffset >= Math.PI * 2 - 0.001) this.urdfYawOffset = 0;
    localStorage.setItem('amr_urdf_yaw_offset', this.urdfYawOffset.toString());
    const deg = Math.round(this.urdfYawOffset * (180 / Math.PI));
    if (this.robotVisualGroup) {
      this.robotVisualGroup.rotation.y = this.urdfYawOffset;
    }
    return { rad: this.urdfYawOffset, deg };
  }

  clearMap() {
    this.lastMapData = null;
    this.lastMapTimestamp = null;
    this.lastMapBase64 = null;
    if (this.mapMesh) {
      this.scene.remove(this.mapMesh);
      if (this.mapMesh.geometry) this.mapMesh.geometry.dispose();
      if (this.mapMesh.material) {
        if (this.mapMesh.material.map) this.mapMesh.material.map.dispose();
        this.mapMesh.material.dispose();
      }
      this.mapMesh = null;
    }
    if (this.pathLine && this.pathLine.geometry) {
      this.pathLine.geometry.setDrawRange(0, 0);
    }
    if (this.lidarPoints && this.lidarPoints.geometry) {
      this.lidarPoints.geometry.setDrawRange(0, 0);
      this.lidarPoints.visible = false;
    }
    if (this.denseCloudPoints && this.denseCloudPoints.geometry) {
      this.denseCloudPoints.geometry.setDrawRange(0, 0);
      this.denseCloudPoints.visible = false;
    }
  }

  updateMap(mapMeta) {
    if (!mapMeta || !mapMeta.has_map) return;
    this.lastMapTimestamp = mapMeta.timestamp;
    this.lastMapBase64 = mapMeta.png_base64;
    this.lastMapData = mapMeta;

    // Remove any 2D gray map floor plane from the 3D scene to keep the pure 3D view clean (matching 3D mapping mode)
    if (this.mapMesh) {
      this.scene.remove(this.mapMesh);
      if (this.mapMesh.geometry) this.mapMesh.geometry.dispose();
      if (this.mapMesh.material) {
        if (this.mapMesh.material.map) this.mapMesh.material.map.dispose();
        this.mapMesh.material.dispose();
      }
      this.mapMesh = null;
    }
  }

  updatePath(pathPts) {
    this.lastPath = pathPts || [];
    if (!this.pathLine || !this.pathLine.geometry) return;

    const count = Math.min(this.lastPath.length, this.maxPathPoints || 2000);
    if (count < 2) {
      this.pathLine.geometry.setDrawRange(0, 0);
      return;
    }

    const posAttr = this.pathLine.geometry.attributes.position;
    const arr = posAttr.array;
    for (let i = 0; i < count; i++) {
      const pt = this.lastPath[i];
      const idx = i * 3;
      arr[idx] = pt.x;
      arr[idx + 1] = 0.04;
      arr[idx + 2] = -pt.y;
    }

    posAttr.needsUpdate = true;
    this.pathLine.geometry.setDrawRange(0, count);
  }

  updateLidar(scanPtsOrObj) {
    let scanPts = [];
    let isWorld = false;
    if (scanPtsOrObj && !Array.isArray(scanPtsOrObj)) {
      if (scanPtsOrObj.world_points && scanPtsOrObj.world_points.length > 0 &&
          (scanPtsOrObj.frame_id === 'map' || scanPtsOrObj.frame_id === 'odom')) {
        scanPts = scanPtsOrObj.world_points;
        isWorld = true;
      } else {
        scanPts = scanPtsOrObj.points || [];
      }
    } else {
      scanPts = scanPtsOrObj || [];
    }

    this.lastLidarPoints = scanPts;
    if (!this.lidarPoints || !this.lidarPoints.geometry || !this.showLidar) {
      if (this.lidarPoints) this.lidarPoints.visible = false;
      return;
    }
    this.lidarPoints.visible = true;

    const maxPts = this.maxLidarPoints || 2000;
    const count = Math.min(this.lastLidarPoints.length, maxPts);
    if (count === 0) {
      this.lidarPoints.geometry.setDrawRange(0, 0);
      return;
    }

    const posAttr = this.lidarPoints.geometry.attributes.position;
    const arr = posAttr.array;
    const rx = this.lastRobotPose.x;
    const ry = this.lastRobotPose.y;
    const yaw = this.lastRobotPose.yaw;
    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);

    for (let i = 0; i < count; i++) {
      const [lx, ly] = this.lastLidarPoints[i];
      const wx = isWorld ? lx : (rx + (lx * cosY - ly * sinY));
      const wy = isWorld ? ly : (ry + (lx * sinY + ly * cosY));
      const idx = i * 3;
      arr[idx] = wx;
      arr[idx + 1] = 0.18;
      arr[idx + 2] = -wy;
    }

    posAttr.needsUpdate = true;
    this.lidarPoints.geometry.setDrawRange(0, count);
  }

  updateDensePointCloud(mapPointsOrObj, mapFrameId, scanPoints, scanFrameId) {
    this.lastDenseCloudArgs = { mapPointsOrObj, mapFrameId, scanPoints, scanFrameId };
    if (!this.showDenseCloud) {
      if (this.denseCloudPoints) this.denseCloudPoints.visible = false;
      if (this.liveScanPoints) this.liveScanPoints.visible = false;
      return;
    }
    if (this.denseCloudPoints) this.denseCloudPoints.visible = true;
    if (this.liveScanPoints) this.liveScanPoints.visible = true;

    let mapPts = [];
    let mapFrame = "camera_init";
    let scanPts = [];
    let scanFrame = "camera_init";

    if (mapPointsOrObj && typeof mapPointsOrObj === "object" && !Array.isArray(mapPointsOrObj)) {
      mapPts = mapPointsOrObj.map_points || mapPointsOrObj.points || [];
      mapFrame = mapPointsOrObj.map_frame_id || mapPointsOrObj.frame_id || "camera_init";
      scanPts = mapPointsOrObj.scan_points || [];
      scanFrame = mapPointsOrObj.scan_frame_id || mapFrame;
    } else {
      mapPts = mapPointsOrObj || [];
      mapFrame = mapFrameId || "camera_init";
      scanPts = scanPoints || [];
      scanFrame = scanFrameId || mapFrame;
    }

    // Fallback only if scanPts are already in a fixed world frame (e.g. FAST-LIO camera_init).
    // Never treat local livox_frame/base_link scan points as the static world map cloud,
    // otherwise the map layer would appear to rotate with the robot pose.
    const isScanWorldFrame = (scanFrame === "camera_init" || scanFrame === "map" || scanFrame === "odom");
    const activeMapPts = (mapPts.length > 0) ? mapPts : (isScanWorldFrame ? scanPts : []);
    const activeMapFrame = (mapPts.length > 0) ? mapFrame : scanFrame;

    const rx = this.lastRobotPose.x;
    const ry = this.lastRobotPose.y;
    const yaw = this.lastRobotPose.yaw;
    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);

    const transformPoint = (pt, frameId) => {
      const px = pt[0];
      const py = pt[1];
      const pz = pt[2];

      const isWorld = (frameId === "camera_init" || frameId === "map" || frameId === "odom");
      let wx, wy, wz;
      if (isWorld) {
        wx = px;
        wy = py;
        wz = pz;
      } else if (frameId === "livox_frame") {
        // Livox Mid-360 TF relative to base_link: origin xyz="0.105 0 0.245" rpy="0 0 -1.570796"
        const bx = 0.105 + py;
        const by = -px;
        const bz = 0.245 + pz;
        wx = rx + (bx * cosY - by * sinY);
        wy = ry + (bx * sinY + by * cosY);
        wz = bz + 0.04; // ground clearance = 0.04m
      } else {
        wx = rx + (px * cosY - py * sinY);
        wy = ry + (px * sinY + py * cosY);
        wz = pz + 0.24;
      }
      return [wx, wz, -wy];
    };

    // Height range for RViz elevation colormap (ground to ceiling)
    const zMin = -0.20;
    const zMax = 2.40;
    const zRange = zMax - zMin;

    const getElevationColor = (wz) => {
      const t = Math.max(0, Math.min(1, (wz - zMin) / zRange));
      let r = 0, g = 0, b = 0;
      if (t < 0.25) {
        const f = t / 0.25;
        r = 0.05;
        g = 0.4 + 0.5 * f;
        b = 1.0;
      } else if (t < 0.5) {
        const f = (t - 0.25) / 0.25;
        r = 0.05 + 0.1 * f;
        g = 0.95;
        b = 1.0 - 0.9 * f;
      } else if (t < 0.75) {
        const f = (t - 0.5) / 0.25;
        r = 0.15 + 0.85 * f;
        g = 0.95;
        b = 0.1;
      } else {
        const f = (t - 0.75) / 0.25;
        r = 1.0;
        g = 0.95 * (1.0 - f);
        b = 0.1;
      }
      return [r, g, b];
    };

    // 1. Update Accumulated 3D Map Cloud (/Laser_map)
    if (this.denseCloudPoints && this.denseCloudPoints.geometry) {
      const maxPts = this.maxDensePoints || 40000;
      const count = Math.min(activeMapPts.length, maxPts);
      const posAttr = this.denseCloudPoints.geometry.attributes.position;
      const colAttr = this.denseCloudPoints.geometry.attributes.color;
      const positions = posAttr.array;
      const colors = colAttr.array;

      let mapRenderCount = 0;
      for (let i = 0; i < count; i++) {
        const coords = transformPoint(activeMapPts[i], activeMapFrame);
        const elevation = coords[1]; // wz is elevation in Three.js Y

        // Floor filtering: If hiding floor points, skip low ground returns below 0.12m
        if (this.hideFloorPoints && elevation < 0.12) {
          continue;
        }

        const idx = mapRenderCount * 3;
        positions[idx] = coords[0];
        positions[idx + 1] = coords[1];
        positions[idx + 2] = coords[2];

        const c = getElevationColor(elevation);
        colors[idx] = c[0];
        colors[idx + 1] = c[1];
        colors[idx + 2] = c[2];
        mapRenderCount++;
      }

      posAttr.needsUpdate = true;
      colAttr.needsUpdate = true;
      this.denseCloudPoints.geometry.setDrawRange(0, mapRenderCount);
    }

    // 2. Update Real-time Live Scan Sweep (/cloud_registered & /livox/lidar_pc2)
    if (this.liveScanPoints && this.liveScanPoints.geometry) {
      if (scanPts.length > 0) {
        const maxScanPts = this.maxLiveScanPoints || 12000;
        const scanCount = Math.min(scanPts.length, maxScanPts);
        const sPosAttr = this.liveScanPoints.geometry.attributes.position;
        const sColAttr = this.liveScanPoints.geometry.attributes.color;
        const sPositions = sPosAttr.array;
        const sColors = sColAttr.array;

        let liveCount = 0;
        for (let i = 0; i < scanCount; i++) {
          const coords = transformPoint(scanPts[i], scanFrame);
          const elevation = coords[1];

          // Filter ground noise so human & obstacle silhouette is clear
          if (this.hideFloorPoints && elevation < 0.06) {
            continue;
          }

          const idx = liveCount * 3;
          sPositions[idx] = coords[0];
          sPositions[idx + 1] = coords[1];
          sPositions[idx + 2] = coords[2];

          // Real-time dynamic obstacle / person coloring:
          // Elevation > 0.3m (person body/torso/head): bright electric coral/orange
          // Elevation <= 0.3m (legs/base): bright electric amber
          if (elevation > 0.3) {
            sColors[idx] = 1.0;
            sColors[idx + 1] = 0.45;
            sColors[idx + 2] = 0.15;
          } else {
            sColors[idx] = 1.0;
            sColors[idx + 1] = 0.82;
            sColors[idx + 2] = 0.20;
          }
          liveCount++;
        }

        sPosAttr.needsUpdate = true;
        sColAttr.needsUpdate = true;
        this.liveScanPoints.geometry.setDrawRange(0, liveCount);
      } else {
        this.liveScanPoints.geometry.setDrawRange(0, 0);
      }
    }
  }

  toggleFloorPoints() {
    this.hideFloorPoints = !this.hideFloorPoints;
    try {
      localStorage.setItem('amr_3d_hide_floor', this.hideFloorPoints.toString());
    } catch (e) {}
    if (this.lastDenseCloudArgs) {
      const { mapPointsOrObj, mapFrameId, scanPoints, scanFrameId } = this.lastDenseCloudArgs;
      this.updateDensePointCloud(mapPointsOrObj, mapFrameId, scanPoints, scanFrameId);
    }
    return this.hideFloorPoints;
  }
  updateWaypoints(waypoints, activeIdx, missionStatus) {
    this.lastWaypoints = waypoints || [];
    this.activeWpIndex = activeIdx || 0;
    if (!this.waypointsGroup) return;

    // Helper for thorough deep GPU resource cleanup
    function disposeHierarchy(obj) {
      if (obj.children) {
        while (obj.children.length > 0) {
          disposeHierarchy(obj.children[0]);
          obj.remove(obj.children[0]);
        }
      }
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        if (Array.isArray(obj.material)) {
          obj.material.forEach(m => m.dispose());
        } else {
          obj.material.dispose();
        }
      }
    }

    // Clear previous waypoint 3D markers with complete GPU cleanup
    while (this.waypointsGroup.children.length > 0) {
      const obj = this.waypointsGroup.children[0];
      disposeHierarchy(obj);
      this.waypointsGroup.remove(obj);
    }

    if (this.lastWaypoints.length === 0) return;

    // Render 3D Pins & Direction Cones
    const connectingPoints = [];

    this.lastWaypoints.forEach((wp, idx) => {
      const isDone = idx < this.activeWpIndex && missionStatus === 'running';
      const isActive = idx === this.activeWpIndex && missionStatus === 'running';
      const hexColor = isDone ? 0x22c55e : (isActive ? 0x00d2ff : 0xf59e0b);

      const pinGroup = new THREE.Group();
      pinGroup.position.set(wp.x, 0, -wp.y);

      // Vertical Marker Pole
      const poleGeo = new THREE.CylinderGeometry(0.02, 0.02, 0.5, 8);
      const poleMat = new THREE.MeshBasicMaterial({ color: hexColor });
      const pole = new THREE.Mesh(poleGeo, poleMat);
      pole.position.y = 0.25;
      pinGroup.add(pole);

      // Top Sphere
      const sphereGeo = new THREE.SphereGeometry(0.09, 16, 16);
      const sphereMat = new THREE.MeshStandardMaterial({
        color: hexColor,
        emissive: hexColor,
        emissiveIntensity: isActive ? 0.6 : 0.2
      });
      const sphere = new THREE.Mesh(sphereGeo, sphereMat);
      sphere.position.y = 0.54;
      pinGroup.add(sphere);

      // Orientation Heading Indicator (Arrow on ground)
      const dirGeo = new THREE.ConeGeometry(0.06, 0.2, 12);
      const dirMat = new THREE.MeshBasicMaterial({ color: hexColor });
      const dir = new THREE.Mesh(dirGeo, dirMat);
      dir.rotation.z = -Math.PI / 2;
      dir.rotation.y = wp.yaw || 0.0;
      dir.position.set(0, 0.02, 0);
      pinGroup.add(dir);

      this.waypointsGroup.add(pinGroup);
      connectingPoints.push(wp.x, 0.06, -wp.y);
    });

    // Connecting dashed 3D line between waypoints
    if (connectingPoints.length >= 6) {
      const lineGeo = new THREE.BufferGeometry();
      lineGeo.setAttribute('position', new THREE.Float32BufferAttribute(connectingPoints, 3));
      const lineMat = new THREE.LineDashedMaterial({
        color: 0xf59e0b,
        dashSize: 0.2,
        gapSize: 0.1,
        linewidth: 2
      });
      const connLine = new THREE.Line(lineGeo, lineMat);
      connLine.computeLineDistances();
      this.waypointsGroup.add(connLine);
    }
  }

  resetCamera() {
    if (!this.controls || !this.camera) return;
    const rx = this.lastRobotPose.x;
    const rz = -this.lastRobotPose.y;
    this.controls.target.set(rx, 0, rz);
    this.camera.position.set(rx, 10, rz + 8);
    this.controls.update();
  }

  toggleFollowRobot() {
    this.followRobot = !this.followRobot;
    if (this.followRobot) this.resetCamera();
    return this.followRobot;
  }

  toggleLidar() {
    this.showLidar = !this.showLidar;
    if (this.lidarPoints) this.lidarPoints.visible = this.showLidar;
    return this.showLidar;
  }

  toggleDenseCloud() {
    this.showDenseCloud = !this.showDenseCloud;
    if (this.denseCloudPoints) this.denseCloudPoints.visible = this.showDenseCloud;
    if (this.liveScanPoints) this.liveScanPoints.visible = this.showDenseCloud;
    return this.showDenseCloud;
  }

  onResize() {
    if (!this.container || !this.renderer || !this.camera) return;
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    if (w <= 0 || h <= 0) return;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  animate() {
    requestAnimationFrame(() => this.animate());
    if (!this.active || this.isContextLost) return; // Save GPU when 2D view is active or context is recovering

    if (this.controls) this.controls.update();

    // Subtle breathing pulse for robot halo
    if (this.robotHalo) {
      const scale = 1.0 + Math.sin(Date.now() * 0.005) * 0.08;
      this.robotHalo.scale.set(scale, scale, 1);
    }

    // Subtle gentle spin for 3D Home Station beacon head
    if (this.homeBeaconHead && this.homeMarkerGroup && this.homeMarkerGroup.visible) {
      this.homeBeaconHead.rotation.y += 0.02;
    }

    if (this.renderer && this.scene && this.camera) {
      this.renderer.render(this.scene, this.camera);
    }
  }

  show() {
    this.active = true;
    if (this.container) this.container.classList.remove('hidden');
    this.onResize();
  }

  hide() {
    this.active = false;
    if (this.container) this.container.classList.add('hidden');
  }

  // -------------------------------------------------------------
  // 3D Interactive Initial Pose & Nav Goal (Raycasting & Markers)
  // -------------------------------------------------------------

  initInteractionSystem() {
    this.interactionMode = 'pan'; // 'pan' | 'initial_pose' | 'goal' | 'waypoint' | 'home'
    this.raycaster = new THREE.Raycaster();
    this.groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
    this.isDraggingPose = false;
    this.dragStartPoint = null;
    this.dragYaw = 0;
    this.onInitialPoseSelected = null;
    this.onGoalSelected = null;
    this.onWaypointSelected = null;
    this.onHomeSelected = null;

    // Interactive 3D Pose / Goal Marker
    this.poseMarkerGroup = new THREE.Group();
    this.poseMarkerGroup.visible = false;

    // 1. Ground Ring Disc
    const discGeo = new THREE.RingGeometry(0.18, 0.25, 32);
    this.poseDiscMat = new THREE.MeshBasicMaterial({
      color: 0x00d2ff,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.85
    });
    this.poseDisc = new THREE.Mesh(discGeo, this.poseDiscMat);
    this.poseDisc.rotation.x = -Math.PI / 2;
    this.poseDisc.position.y = 0.02;
    this.poseMarkerGroup.add(this.poseDisc);

    // 2. Heading Direction Arrow
    const arrowDir = new THREE.Vector3(1, 0, 0);
    this.poseArrowHelper = new THREE.ArrowHelper(arrowDir, new THREE.Vector3(0, 0.03, 0), 0.65, 0x00d2ff, 0.20, 0.09);
    this.poseMarkerGroup.add(this.poseArrowHelper);

    this.scene.add(this.poseMarkerGroup);

    // Attach pointer listeners to domElement
    const el = this.renderer.domElement;
    el.addEventListener('pointerdown', (e) => this.onPointerDown(e));
    el.addEventListener('pointermove', (e) => this.onPointerMove(e));
    window.addEventListener('pointerup', (e) => this.onPointerUp(e));
  }

  getGroundIntersection(e) {
    if (!this.renderer || !this.camera) return null;
    const rect = this.renderer.domElement.getBoundingClientRect();
    const mouse = new THREE.Vector2(
      ((e.clientX - rect.left) / rect.width) * 2 - 1,
      -((e.clientY - rect.top) / rect.height) * 2 + 1
    );
    this.raycaster.setFromCamera(mouse, this.camera);
    const target = new THREE.Vector3();
    const hit = this.raycaster.ray.intersectPlane(this.groundPlane, target);
    return hit ? target : null;
  }

  onPointerDown(e) {
    if (this.interactionMode !== 'initial_pose' && this.interactionMode !== 'goal' && this.interactionMode !== 'waypoint' && this.interactionMode !== 'home') return;
    if (e.button !== 0) return; // Only left-click triggers pose/goal/waypoint/home

    const pt = this.getGroundIntersection(e);
    if (!pt) return;

    this.isDraggingPose = true;
    this.dragStartPoint = pt.clone();
    this.dragYaw = 0;

    if (this.controls) this.controls.enabled = false;

    // Color code: Cyan for Initial Pose, Green for Nav Goal, Amber for Waypoint, Emerald for Home
    let color = 0x22c55e;
    if (this.interactionMode === 'initial_pose') color = 0x00d2ff;
    else if (this.interactionMode === 'waypoint') color = 0xf59e0b;
    else if (this.interactionMode === 'home') color = 0x10b981;

    this.poseDiscMat.color.setHex(color);
    this.poseArrowHelper.setColor(new THREE.Color(color));

    this.updatePoseMarker(pt.x, pt.z, 0);
    this.poseMarkerGroup.visible = true;
  }

  onPointerMove(e) {
    if (!this.isDraggingPose || !this.dragStartPoint) return;
    const pt = this.getGroundIntersection(e);
    if (!pt) return;

    const dx = pt.x - this.dragStartPoint.x;
    const dz = pt.z - this.dragStartPoint.z;
    // In Three.js: ROS X = pt.x, ROS Y = -pt.z
    const dyRos = -dz;
    const dxRos = dx;

    if (Math.hypot(dxRos, dyRos) > 0.05) {
      this.dragYaw = Math.atan2(dyRos, dxRos);
    }
    this.updatePoseMarker(this.dragStartPoint.x, this.dragStartPoint.z, this.dragYaw);
  }

  onPointerUp(e) {
    if (!this.isDraggingPose) return;
    this.isDraggingPose = false;
    this.poseMarkerGroup.visible = false;
    if (this.controls) this.controls.enabled = true;

    if (!this.dragStartPoint) return;
    const x = this.dragStartPoint.x;
    const y = -this.dragStartPoint.z;
    const yaw = this.dragYaw;
    this.dragStartPoint = null;

    if (this.interactionMode === 'initial_pose') {
      if (typeof this.onInitialPoseSelected === 'function') {
        this.onInitialPoseSelected(x, y, yaw);
      }
    } else if (this.interactionMode === 'goal') {
      if (typeof this.onGoalSelected === 'function') {
        this.onGoalSelected(x, y, yaw);
      }
    } else if (this.interactionMode === 'waypoint') {
      if (typeof this.onWaypointSelected === 'function') {
        this.onWaypointSelected(x, y, yaw);
      }
    } else if (this.interactionMode === 'home') {
      if (typeof this.onHomeSelected === 'function') {
        this.onHomeSelected(x, y, yaw);
      }
    }
  }

  createHomeMarkerSystem() {
    this.homeMarkerGroup = new THREE.Group();
    this.homeMarkerGroup.visible = false;
    this.scene.add(this.homeMarkerGroup);

    const emerald = 0x10b981;

    // 1. Ground Docking Disc & Glowing Outer Ring
    const baseGeo = new THREE.RingGeometry(0.04, 0.35, 32);
    baseGeo.rotateX(-Math.PI / 2);
    const baseMat = new THREE.MeshBasicMaterial({
      color: emerald,
      transparent: true,
      opacity: 0.35,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    const baseMesh = new THREE.Mesh(baseGeo, baseMat);
    baseMesh.position.y = 0.005;
    this.homeMarkerGroup.add(baseMesh);

    const ringGeo = new THREE.RingGeometry(0.35, 0.38, 32);
    ringGeo.rotateX(-Math.PI / 2);
    const ringMat = new THREE.MeshBasicMaterial({
      color: emerald,
      transparent: true,
      opacity: 0.85,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    const ringMesh = new THREE.Mesh(ringGeo, ringMat);
    ringMesh.position.y = 0.006;
    this.homeMarkerGroup.add(ringMesh);

    // 2. Heading Direction Arrow
    const arrowDir = new THREE.Vector3(1, 0, 0);
    this.homeArrowHelper = new THREE.ArrowHelper(arrowDir, new THREE.Vector3(0, 0.015, 0), 0.50, emerald, 0.16, 0.09);
    this.homeMarkerGroup.add(this.homeArrowHelper);

    // 3. Central Beacon Mast
    const mastGeo = new THREE.CylinderGeometry(0.02, 0.02, 0.55, 12);
    const mastMat = new THREE.MeshStandardMaterial({
      color: emerald,
      metalness: 0.7,
      roughness: 0.2
    });
    const mast = new THREE.Mesh(mastGeo, mastMat);
    mast.position.y = 0.275;
    this.homeMarkerGroup.add(mast);

    // 4. Stylized Beacon Head (Rotated Octahedron / Diamond)
    const headGeo = new THREE.OctahedronGeometry(0.11, 0);
    const headMat = new THREE.MeshStandardMaterial({
      color: 0x34d399,
      emissive: emerald,
      emissiveIntensity: 0.8,
      metalness: 0.5,
      roughness: 0.3
    });
    this.homeBeaconHead = new THREE.Mesh(headGeo, headMat);
    this.homeBeaconHead.position.y = 0.58;
    this.homeMarkerGroup.add(this.homeBeaconHead);

    // 5. Billboard Text Badge ("🏠 HOME")
    const badgeCanvas = document.createElement('canvas');
    badgeCanvas.width = 180;
    badgeCanvas.height = 70;
    const ctx = badgeCanvas.getContext('2d');
    if (ctx) {
      // Rounded background
      ctx.fillStyle = 'rgba(6, 78, 59, 0.92)';
      ctx.beginPath();
      if (typeof ctx.roundRect === 'function') {
        ctx.roundRect(6, 6, 168, 58, 14);
      } else {
        ctx.rect(6, 6, 168, 58);
      }
      ctx.fill();
      ctx.lineWidth = 3;
      ctx.strokeStyle = '#10b981';
      ctx.stroke();

      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 24px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('🏠 HOME', 90, 35);

      const badgeTex = new THREE.CanvasTexture(badgeCanvas);
      const spriteMat = new THREE.SpriteMaterial({ map: badgeTex, transparent: true });
      const sprite = new THREE.Sprite(spriteMat);
      sprite.position.y = 0.82;
      sprite.scale.set(0.68, 0.27, 1.0);
      this.homeMarkerGroup.add(sprite);
    }
  }

  updateHomeMarker(homePose) {
    if (!this.homeMarkerGroup) return;
    if (!homePose || typeof homePose.x !== 'number' || typeof homePose.y !== 'number') {
      this.homeMarkerGroup.visible = false;
      return;
    }
    // Three.js coords: ROS X = Three.js +X, ROS Y = Three.js -Z
    this.homeMarkerGroup.position.set(homePose.x, 0, -homePose.y);
    const yaw = homePose.yaw || 0;
    const dir = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw)).normalize();
    if (this.homeArrowHelper) {
      this.homeArrowHelper.setDirection(dir);
    }
    this.homeMarkerGroup.visible = true;
  }

  updatePoseMarker(threeX, threeZ, yaw) {
    if (!this.poseMarkerGroup) return;
    this.poseMarkerGroup.position.set(threeX, 0, threeZ);
    // Three.js direction: ROS X is Three.js +X, ROS Y is Three.js -Z
    const dir = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw)).normalize();
    this.poseArrowHelper.setDirection(dir);
  }

  setInteractionMode(mode) {
    this.interactionMode = mode || 'pan';
    if (this.container) {
      this.container.style.cursor = (this.interactionMode === 'pan') ? 'default' : 'crosshair';
    }
    if (this.interactionMode === 'pan' && this.poseMarkerGroup) {
      this.poseMarkerGroup.visible = false;
    }
  }
}

// Global instance
window.Viewport3D = Viewport3D;
