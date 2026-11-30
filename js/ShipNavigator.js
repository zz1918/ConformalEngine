import { MobiusCamera } from './MobiusCamera.js';

const DEG2RAD = Math.PI / 180.0;
const RAD2DEG = 180.0 / Math.PI;
const EARTH_RADIUS_M = 6371000.0;

export class ShipNavigator {
    constructor() {
        this.lat = 0.0;
        this.lon = 0.0;
        this.headingDeg = 90.0;
        this.speedKnots = 0.0;
        this.sailTrim = 1.0; // 0.0 (anchored) .. 1.0 (full sail)
        this.routeMode = 'rhumb'; // 'rhumb' | 'great_circle'
        this.autopilot = true;
        this.targetLat = 0.0;
        this.targetLon = 0.0;
        this.arrived = false;
        this.explored = new Set();
        this.trail = [];
    }

    reset(startLat, startLon, targetLat, targetLon) {
        this.lat = startLat;
        this.lon = startLon;
        this.targetLat = targetLat;
        this.targetLon = targetLon;
        this.arrived = false;
        this.speedKnots = 0.0;
        this.sailTrim = 1.0;
        this.explored.clear();
        this.trail = [{ lat: startLat, lon: startLon }];
        this.headingDeg = this.computeRouteBearing();
        this.#markExplored(startLat, startLon);
    }

    #markExplored(lat, lon) {
        const keyLat = Math.round(lat * 2.0);
        const keyLon = Math.round(lon * 2.0);
        for (let dLat = -2; dLat <= 2; ++dLat) {
            for (let dLon = -2; dLon <= 2; ++dLon) {
                this.explored.add(`${keyLat + dLat},${keyLon + dLon}`);
            }
        }
    }

    isExplored(lat, lon) {
        return this.explored.has(`${Math.round(lat * 2.0)},${Math.round(lon * 2.0)}`);
    }

    static haversineMeters(lat1, lon1, lat2, lon2) {
        const p1 = lat1 * DEG2RAD;
        const p2 = lat2 * DEG2RAD;
        const dp = (lat2 - lat1) * DEG2RAD;
        const dl = (lon2 - lon1) * DEG2RAD;
        const a = Math.sin(dp * 0.5) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl * 0.5) ** 2;
        return 2.0 * EARTH_RADIUS_M * Math.atan2(Math.sqrt(a), Math.sqrt(Math.max(0.0, 1.0 - a)));
    }

    distanceToTargetKm() {
        return ShipNavigator.haversineMeters(this.lat, this.lon, this.targetLat, this.targetLon) / 1000.0;
    }

    computeRouteBearing() {
        const phi1 = this.lat * DEG2RAD;
        const phi2 = this.targetLat * DEG2RAD;
        let dLon = (this.targetLon - this.lon) * DEG2RAD;

        if (this.routeMode === 'rhumb') {
            if (Math.abs(dLon) > Math.PI) {
                dLon = dLon > 0 ? -(2.0 * Math.PI - dLon) : 2.0 * Math.PI + dLon;
            }
            const dPsi = Math.log(
                Math.tan(Math.PI * 0.25 + phi2 * 0.5) /
                Math.max(Math.tan(Math.PI * 0.25 + phi1 * 0.5), 1e-6)
            );
            const brg = Math.atan2(dLon, dPsi) * RAD2DEG;
            return (brg + 360.0) % 360.0;
        }

        // Great-circle initial bearing
        const y = Math.sin(dLon) * Math.cos(phi2);
        const x = Math.cos(phi1) * Math.sin(phi2) - Math.sin(phi1) * Math.cos(phi2) * Math.cos(dLon);
        return (Math.atan2(y, x) * RAD2DEG + 360.0) % 360.0;
    }

    // Age of Discovery caravel/carrack polar curve
    static hullPolarFactor(relativeWindAngleDeg) {
        const a = Math.abs(((relativeWindAngleDeg + 180.0) % 360.0) - 180.0);
        if (a < 32.0) return 0.12; // In irons (head-to-wind)
        if (a < 60.0) return 0.45 + ((a - 32.0) / 28.0) * 0.35;
        if (a < 115.0) return 0.8 + ((a - 60.0) / 55.0) * 0.2; // Beam reach peak (1.0)
        if (a < 155.0) return 1.0 - ((a - 115.0) / 40.0) * 0.2;
        return 0.72; // Running downwind
    }

    step(dtSec, engine) {
        const env = engine.sampleShipEnvironment(this.lat, this.lon);

        if (this.autopilot && !this.arrived) {
            const desired = this.computeRouteBearing();
            const diff = ((desired - this.headingDeg + 540.0) % 360.0) - 180.0;
            this.headingDeg = (this.headingDeg + Math.max(-35.0 * dtSec, Math.min(35.0 * dtSec, diff)) + 360.0) % 360.0;
        }

        const windFromDeg = (env.wind_bearing_deg + 180.0) % 360.0;
        const relAngle = this.headingDeg - windFromDeg;
        const polar = ShipNavigator.hullPolarFactor(relAngle);
        const baseWind = Math.max(env.wind_speed, 2.5); // Trade-wind floor for playability
        const speedMs = Math.min(12.0, baseWind * 0.65 * polar) * this.sailTrim;
        this.speedKnots = speedMs * 1.94384;

        // Accelerated time scale so voyages are observable in real time
        const simAdvanceSec = dtSec * 3600.0;
        const distM = speedMs * simAdvanceSec;
        const hRad = this.headingDeg * DEG2RAD;
        const latRad = this.lat * DEG2RAD;

        const nextLat = Math.max(-85.0, Math.min(85.0,
            this.lat + ((distM * Math.cos(hRad)) / EARTH_RADIUS_M) * RAD2DEG));
        const cosLat = Math.max(Math.cos(latRad), 0.1);
        let nextLon = this.lon + ((distM * Math.sin(hRad)) / (EARTH_RADIUS_M * cosLat)) * RAD2DEG;
        if (nextLon > 180.0) nextLon -= 360.0;
        if (nextLon < -180.0) nextLon += 360.0;

        const nextEnv = engine.sampleShipEnvironment(nextLat, nextLon);
        if (!nextEnv.is_land) {
            this.lat = nextLat;
            this.lon = nextLon;
            this.#markExplored(this.lat, this.lon);
            const last = this.trail[this.trail.length - 1];
            if (!last || ShipNavigator.haversineMeters(last.lat, last.lon, this.lat, this.lon) > 25000.0) {
                this.trail.push({ lat: this.lat, lon: this.lon });
                if (this.trail.length > 250) this.trail.shift();
            }
        } else {
            this.speedKnots = 0.0;
            if (this.autopilot) {
                this.headingDeg = (this.headingDeg + 45.0) % 360.0;
            }
        }

        if (this.distanceToTargetKm() < 60.0) {
            this.arrived = true;
            this.sailTrim = 0.0;
        }
        return env;
    }

    screenToLatLon(ndcX, ndcY, aspect, camera) {
        const w = { x: ndcX * aspect, y: ndcY };
        const scale = 1.0 / Math.max(camera.zoom, 0.05);
        const c = Math.cos(-camera.heading);
        const s = Math.sin(-camera.heading);
        const q = {
            x: (c * w.x - s * w.y) * scale,
            y: (s * w.x + c * w.y) * scale,
        };
        const numX = q.x + camera.z0.x;
        const numY = q.y + camera.z0.y;
        const denX = 1.0 - (camera.z0.x * q.x + camera.z0.y * q.y);
        const denY = -(camera.z0.x * q.y - camera.z0.y * q.x);
        const den2 = Math.max(denX * denX + denY * denY, 1e-8);
        const z = {
            x: (numX * denX + numY * denY) / den2,
            y: (numY * denX - numX * denY) / den2,
        };
        return MobiusCamera.sphereToLatLon(MobiusCamera.stereoToSphere(z));
    }
}
