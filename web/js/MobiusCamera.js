export class MobiusCamera {
    constructor() {
        this.z0 = { x: 0.0, y: 0.0 };
        this.heading = 0.0;
        this.zoom = 1.4;
    }

    static latLonToSphere(latDeg, lonDeg) {
        const lat = (latDeg * Math.PI) / 180.0;
        const lon = (lonDeg * Math.PI) / 180.0;
        const clat = Math.cos(lat);
        return {
            x: clat * Math.cos(lon),
            y: Math.sin(lat),
            z: clat * Math.sin(lon),
        };
    }

    static sphereToLatLon(p) {
        const lat = (Math.asin(Math.max(-1.0, Math.min(1.0, p.y))) * 180.0) / Math.PI;
        const lon = (Math.atan2(p.z, p.x) * 180.0) / Math.PI;
        return { lat, lon };
    }

    static sphereToStereo(p) {
        const denom = Math.max(1.0 + p.y, 1e-5);
        return { x: p.x / denom, y: p.z / denom };
    }

    static stereoToSphere(z) {
        const r2 = z.x * z.x + z.y * z.y;
        const inv = 1.0 / (1.0 + r2);
        return {
            x: 2.0 * z.x * inv,
            y: (1.0 - r2) * inv,
            z: 2.0 * z.y * inv,
        };
    }

    centerOnLatLon(latDeg, lonDeg, zoom = this.zoom) {
        const p = MobiusCamera.latLonToSphere(latDeg, lonDeg);
        this.z0 = MobiusCamera.sphereToStereo(p);
        this.zoom = zoom;
    }

    getCenterLatLon() {
        const p = MobiusCamera.stereoToSphere(this.z0);
        return MobiusCamera.sphereToLatLon(p);
    }

    pan(dxNdc, dyNdc) {
        const scale = 1.0 / Math.max(this.zoom, 0.1);
        const c = Math.cos(-this.heading);
        const s = Math.sin(-this.heading);
        const qx = (c * dxNdc - s * dyNdc) * scale;
        const qy = (s * dxNdc + c * dyNdc) * scale;

        // z_new = (q + z0) / (1 - conj(z0) * q)
        const numX = qx + this.z0.x;
        const numY = qy + this.z0.y;
        const denX = 1.0 - (this.z0.x * qx + this.z0.y * qy);
        const denY = -(this.z0.x * qy - this.z0.y * qx);
        const den2 = Math.max(denX * denX + denY * denY, 1e-8);
        this.z0 = {
            x: (numX * denX + numY * denY) / den2,
            y: (numY * denX - numX * denY) / den2,
        };
    }

    zoomBy(factor) {
        this.zoom = Math.max(0.4, Math.min(24.0, this.zoom * factor));
    }

    rotate(dTheta) {
        this.heading += dTheta;
    }
}
