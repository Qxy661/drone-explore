// Drone Explore — Three.js 3D Visualization
// Renders occupancy grid, drone, path, and frontiers in real-time.

let scene, camera, renderer, gridHelper;
let droneMesh, pathLine, frontierGroup, occupiedGroup;
let ws = null;
let showGrid = true;

// Three.js setup
function init() {
    const canvas = document.getElementById('canvas3d');
    scene = new THREE.Scene();
    scene.background = new THREE.Color(0x1a1a2e);
    scene.fog = new THREE.Fog(0x1a1a2e, 30, 80);

    camera = new THREE.PerspectiveCamera(60, window.innerWidth / window.innerHeight, 0.1, 200);
    camera.position.set(15, 15, 15);
    camera.lookAt(0, 0, 3);

    renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    renderer.setSize(window.innerWidth, window.innerHeight);
    renderer.setPixelRatio(window.devicePixelRatio);

    // Lights
    const ambient = new THREE.AmbientLight(0x404040, 1.5);
    scene.add(ambient);
    const dir = new THREE.DirectionalLight(0xffffff, 0.8);
    dir.position.set(10, 20, 10);
    scene.add(dir);

    // Grid
    gridHelper = new THREE.GridHelper(60, 60, 0x333355, 0x222244);
    scene.add(gridHelper);

    // Axes
    const axes = new THREE.AxesHelper(2);
    scene.add(axes);

    // Drone (simple box)
    const droneGeo = new THREE.BoxGeometry(0.6, 0.6, 0.2);
    const droneMat = new THREE.MeshPhongMaterial({ color: 0x4fc3f7, emissive: 0x1a5276 });
    droneMesh = new THREE.Mesh(droneGeo, droneMat);
    scene.add(droneMesh);

    // Path line
    const pathMat = new THREE.LineBasicMaterial({ color: 0x81c784, linewidth: 2 });
    const pathGeo = new THREE.BufferGeometry();
    pathLine = new THREE.Line(pathGeo, pathMat);
    scene.add(pathLine);

    // Groups for dynamic objects
    frontierGroup = new THREE.Group();
    scene.add(frontierGroup);
    occupiedGroup = new THREE.Group();
    scene.add(occupiedGroup);

    // Mouse controls (simple orbit)
    setupControls(canvas);

    animate();
    connectWebSocket();
}

function setupControls(canvas) {
    let isDragging = false;
    let prevX, prevY;
    let theta = Math.PI / 4, phi = Math.PI / 4, radius = 25;

    canvas.addEventListener('mousedown', (e) => { isDragging = true; prevX = e.clientX; prevY = e.clientY; });
    canvas.addEventListener('mousemove', (e) => {
        if (!isDragging) return;
        theta -= (e.clientX - prevX) * 0.005;
        phi -= (e.clientY - prevY) * 0.005;
        phi = Math.max(0.1, Math.min(Math.PI / 2 - 0.1, phi));
        prevX = e.clientX; prevY = e.clientY;
        updateCamera(theta, phi, radius);
    });
    canvas.addEventListener('mouseup', () => { isDragging = false; });
    canvas.addEventListener('wheel', (e) => {
        radius += e.deltaY * 0.02;
        radius = Math.max(5, Math.min(80, radius));
        updateCamera(theta, phi, radius);
    });

    function updateCamera(t, p, r) {
        camera.position.set(
            r * Math.sin(p) * Math.cos(t),
            r * Math.cos(p),
            r * Math.sin(p) * Math.sin(t)
        );
        camera.lookAt(0, 0, 3);
    }
    updateCamera(theta, phi, radius);
}

// WebSocket connection
function connectWebSocket() {
    const wsUrl = `ws://${window.location.hostname}:8080`;
    ws = new WebSocket(wsUrl);
    ws.onopen = () => console.log('WebSocket connected');
    ws.onmessage = (e) => updateScene(JSON.parse(e.data));
    ws.onclose = () => setTimeout(connectWebSocket, 2000);
    ws.onerror = () => {};
}

// Update scene from state
function updateScene(state) {
    // Drone position
    const dp = state.drone?.position || [0, 0, 0];
    droneMesh.position.set(dp[0], dp[2], dp[1]); // Three.js Y=up

    // Status overlay
    document.getElementById('phase').textContent = state.drone?.phase || 'IDLE';
    document.getElementById('pos').textContent = `${dp[0].toFixed(1)}, ${dp[1].toFixed(1)}, ${dp[2].toFixed(1)}`;

    // Frontiers
    const frontiers = state.frontiers || [];
    document.getElementById('frontiers').textContent = frontiers.length;
    while (frontierGroup.children.length > 0) frontierGroup.remove(frontierGroup.children[0]);
    const fGeo = new THREE.SphereGeometry(0.15, 6, 6);
    const fMat = new THREE.MeshPhongMaterial({ color: 0xff9800, emissive: 0x4a2800, transparent: true, opacity: 0.7 });
    const maxFrontiers = 500;
    for (let i = 0; i < Math.min(frontiers.length, maxFrontiers); i++) {
        const f = frontiers[i];
        const m = new THREE.Mesh(fGeo, fMat);
        m.position.set(f[0], f[2], f[1]);
        frontierGroup.add(m);
    }

    // Occupied voxels
    const occupied = state.map?.occupied || [];
    document.getElementById('updates').textContent = state.map?.update_count || 0;
    while (occupiedGroup.children.length > 0) occupiedGroup.remove(occupiedGroup.children[0]);
    const res = state.map?.resolution || 0.2;
    const oGeo = new THREE.BoxGeometry(res * 0.9, res * 0.9, res * 0.9);
    const oMat = new THREE.MeshPhongMaterial({ color: 0x78909c, transparent: true, opacity: 0.5 });
    const maxVoxels = 2000;
    for (let i = 0; i < Math.min(occupied.length, maxVoxels); i++) {
        const v = occupied[i];
        const m = new THREE.Mesh(oGeo, oMat);
        m.position.set(v[0], v[2], v[1]);
        occupiedGroup.add(m);
    }

    // Path
    const path = state.path || [];
    if (path.length > 1) {
        const pts = path.map(p => new THREE.Vector3(p[0], p[2], p[1]));
        pathLine.geometry.dispose();
        pathLine.geometry = new THREE.BufferGeometry().setFromPoints(pts);
    }
}

function resetCamera() {
    camera.position.set(15, 15, 15);
    camera.lookAt(0, 0, 3);
}

function toggleGrid() {
    showGrid = !showGrid;
    gridHelper.visible = showGrid;
}

function animate() {
    requestAnimationFrame(animate);
    renderer.render(scene, camera);
}

window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
});

init();
