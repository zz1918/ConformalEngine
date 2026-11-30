import { MobiusCamera } from './MobiusCamera.js';
import { ShipNavigator } from './ShipNavigator.js';
import { WebGLRenderer } from './WebGLRenderer.js';

const statusEl = document.getElementById('status-text');
const coordsEl = document.getElementById('hud-coords');
const windEl = document.getElementById('hud-wind');
const terrainEl = document.getElementById('hud-terrain');
const shipEl = document.getElementById('hud-ship');
const targetEl = document.getElementById('hud-target');
const zoomEl = document.getElementById('hud-zoom');
const playBtn = document.getElementById('btn-play');
const stepBtn = document.getElementById('btn-step');
const routeBtn = document.getElementById('btn-route');
const windToggle = document.getElementById('toggle-wind');
const contourToggle = document.getElementById('toggle-contours');
const fogToggle = document.getElementById('toggle-fog');
const followToggle = document.getElementById('toggle-follow');
const scenarioSelect = document.getElementById('scenario-select');
const canvas = document.getElementById('chart-canvas');

function setStatus(msg) {
    if (statusEl) statusEl.textContent = msg;
}

async function fetchText(url) {
    const res = await fetch(url);
    if (!res.ok) throw new Error(`Failed to fetch ${url}: ${res.status}`);
    return res.text();
}

async function fetchBytes(url) {
    const res = await fetch(url);
    if (!res.ok) throw new Error(`Failed to fetch ${url}: ${res.status}`);
    return new Uint8Array(await res.arrayBuffer());
}

async function bootstrap() {
    setStatus('Loading Wasm module & planetary assets...');

    let createConformalEngine;
    try {
        const mod = await import('./engine.js');
        createConformalEngine = mod.default || mod.createConformalEngine || window.createConformalEngine;
    } catch (err) {
        setStatus('Wasm bundle ./js/engine.js not found. Build with emcmake to run in browser.');
        return;
    }

    const [Module, configText, shText, sdfBytes, vertSrc, fragSrc] = await Promise.all([
        createConformalEngine(),
        fetchText('./assets/config/earth_params.json'),
        fetchText('./assets/compressed/topo_sh_l128.json'),
        fetchBytes('./assets/compressed/coastline_sdf.bin'),
        fetchText('./shaders/chart.vert'),
        fetchText('./shaders/conformal_map.frag'),
    ]);

    const config = JSON.parse(configText);
    const resolution = Math.min(config.planet?.grid_resolution_per_face || 128, 128);
    const engine = new Module.ConformalEngine(resolution);
    engine.loadConfigJSON(configText);
    engine.loadTopographySH(shText);

    const ptr = Module._malloc(sdfBytes.byteLength);
    Module.HEAPU8.set(sdfBytes, ptr);
    engine.loadCompressedSDF(ptr, sdfBytes.byteLength);
    Module._free(ptr);

    const renderer = new WebGLRenderer(
        canvas,
        vertSrc,
        fragSrc,
        engine.stride(),
        engine.resolution(),
        engine.haloWidth()
    );
    renderer.uploadStaticFields(engine);
    renderer.uploadDynamicFields(engine);

    const camera = new MobiusCamera();
    const ship = new ShipNavigator();
    const scenarios = config.discovery_scenarios || [];
    for (const sc of scenarios) {
        const opt = document.createElement('option');
        opt.value = sc.id;
        opt.textContent = sc.title;
        scenarioSelect.appendChild(opt);
    }

    const applyScenario = (id) => {
        const sc = scenarios.find((s) => s.id === id) || scenarios[0];
        if (sc) {
            const [sLat, sLon] = sc.start_lat_lon;
            const [tLat, tLon] = sc.target_lat_lon;
            ship.reset(sLat, sLon, tLat, tLon);
            camera.centerOnLatLon(sLat, sLon, sc.initial_zoom || 3.5);
        }
    };
    if (scenarios.length > 0) applyScenario(scenarios[0].id);
    scenarioSelect.addEventListener('change', () => applyScenario(scenarioSelect.value));

    let running = true;
    playBtn.addEventListener('click', () => {
        running = !running;
        playBtn.textContent = running ? 'Pause' : 'Play';
    });
    stepBtn.addEventListener('click', () => {
        engine.stepSimulation(1);
        renderer.uploadDynamicFields(engine);
    });
    routeBtn.addEventListener('click', () => {
        ship.routeMode = ship.routeMode === 'rhumb' ? 'great_circle' : 'rhumb';
        routeBtn.textContent = ship.routeMode === 'rhumb' ? 'Route: Rhumb' : 'Route: Great Circle';
    });

    // Pointer drag pan + click-to-set-waypoint + wheel zoom + Q/E rotate + A/D rudder
    let dragging = false;
    let moved = false;
    let lastX = 0;
    let lastY = 0;
    canvas.addEventListener('pointerdown', (e) => {
        dragging = true;
        moved = false;
        lastX = e.clientX;
        lastY = e.clientY;
        canvas.setPointerCapture(e.pointerId);
    });
    canvas.addEventListener('pointermove', (e) => {
        if (!dragging) return;
        const dxPx = e.clientX - lastX;
        const dyPx = e.clientY - lastY;
        if (Math.hypot(dxPx, dyPx) > 3) moved = true;
        const dx = (dxPx / Math.max(canvas.clientHeight, 1)) * 2.0;
        const dy = (dyPx / Math.max(canvas.clientHeight, 1)) * 2.0;
        camera.pan(-dx, dy);
        lastX = e.clientX;
        lastY = e.clientY;
    });
    canvas.addEventListener('pointerup', (e) => {
        dragging = false;
        canvas.releasePointerCapture(e.pointerId);
        if (!moved) {
            const rect = canvas.getBoundingClientRect();
            const ndcX = ((e.clientX - rect.left) / Math.max(rect.width, 1)) * 2.0 - 1.0;
            const ndcY = 1.0 - ((e.clientY - rect.top) / Math.max(rect.height, 1)) * 2.0;
            const aspect = rect.width / Math.max(rect.height, 1);
            const wp = ship.screenToLatLon(ndcX, ndcY, aspect, camera);
            ship.targetLat = wp.lat;
            ship.targetLon = wp.lon;
            ship.arrived = false;
            ship.autopilot = true;
            ship.sailTrim = 1.0;
        }
    });
    canvas.addEventListener('wheel', (e) => {
        e.preventDefault();
        camera.zoomBy(e.deltaY < 0 ? 1.12 : 0.89);
    }, { passive: false });
    window.addEventListener('keydown', (e) => {
        if (e.key === 'q' || e.key === 'Q') camera.rotate(-0.08);
        if (e.key === 'e' || e.key === 'E') camera.rotate(0.08);
        if (e.key === 'a' || e.key === 'A') {
            ship.autopilot = false;
            ship.headingDeg = (ship.headingDeg - 5.0 + 360.0) % 360.0;
        }
        if (e.key === 'd' || e.key === 'D') {
            ship.autopilot = false;
            ship.headingDeg = (ship.headingDeg + 5.0) % 360.0;
        }
        if (e.key === 'w' || e.key === 'W') ship.sailTrim = Math.min(1.0, ship.sailTrim + 0.2);
        if (e.key === 's' || e.key === 'S') ship.sailTrim = Math.max(0.0, ship.sailTrim - 0.2);
    });

    setStatus('Sailing');
    let lastSimMs = performance.now();
    let lastFrameMs = performance.now();
    const frame = (now) => {
        const dtSec = Math.min(0.05, Math.max(0.001, (now - lastFrameMs) * 0.001));
        lastFrameMs = now;
        const t = now * 0.001;

        if (running) {
            if (now - lastSimMs > 33) {
                engine.stepSimulation(1);
                renderer.uploadDynamicFields(engine);
                lastSimMs = now;
            }
            ship.step(dtSec, engine);
            if (followToggle.checked) {
                camera.centerOnLatLon(ship.lat, ship.lon, camera.zoom);
            }
        }

        const shipSphere = MobiusCamera.latLonToSphere(ship.lat, ship.lon);
        const targetSphere = MobiusCamera.latLonToSphere(ship.targetLat, ship.targetLon);

        renderer.render(camera, t, {
            showWind: windToggle.checked,
            showContours: contourToggle.checked,
            showFog: fogToggle.checked,
            shipSphere,
            targetSphere,
        });

        const env = engine.sampleShipEnvironment(ship.lat, ship.lon);
        coordsEl.textContent = `${ship.lat.toFixed(2)}°, ${ship.lon.toFixed(2)}°`;
        windEl.textContent = `${env.wind_speed.toFixed(1)} m/s @ ${env.wind_bearing_deg.toFixed(0)}°`;
        terrainEl.textContent = `${env.is_land ? 'Land' : 'Ocean'} (${env.topo_h.toFixed(0)} m)`;
        shipEl.textContent = `${ship.speedKnots.toFixed(1)} kn @ ${ship.headingDeg.toFixed(0)}°`;
        targetEl.textContent = ship.arrived ? 'Arrived!' : `${ship.distanceToTargetKm().toFixed(0)} km`;
        zoomEl.textContent = `${camera.zoom.toFixed(2)}x`;

        requestAnimationFrame(frame);
    };
    requestAnimationFrame(frame);
}

bootstrap().catch((err) => {
    console.error(err);
    setStatus(`Error: ${err.message}`);
});
