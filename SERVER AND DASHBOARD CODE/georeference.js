const WGS84 = {
    a: 6378137,
    f: 1 / 298.257223563
};

const e2 = 2 * WGS84.f - WGS84.f ** 2;

let origin = null;
let reference = null;

function radians(degrees) {
    return degrees * Math.PI / 180;
}

function validGeographicCoordinates(lat, lon) {

    return (
        Number.isFinite(lat) &&
        Number.isFinite(lon) &&
        lat >= -90 &&
        lat <= 90 &&
        lon >= -180 &&
        lon <= 180
    );
}

function geodeticToECEF(lat, lon, h = 0) {

    const phi = radians(lat);
    const lambda = radians(lon);

    const N = WGS84.a /
        Math.sqrt(1 - e2 * Math.sin(phi) ** 2);

    return {

        x: (N + h) * Math.cos(phi) * Math.cos(lambda),

        y: (N + h) * Math.cos(phi) * Math.sin(lambda),

        z: (N * (1 - e2) + h) * Math.sin(phi)
    };
}

function setGeoOrigin(lat, lon, h = 0) {

    if (!validGeographicCoordinates(lat, lon)) {

        throw new Error("Invalid geographic origin");
    }

    if (!Number.isFinite(h)) {

        throw new Error("Invalid origin altitude");
    }

    // Prevent accidental changes to the coordinate frame

    if (origin !== null) {

        return origin;
    }

    origin = {
        lat: lat,
        lon: lon,
        h: h
    };

    reference = geodeticToECEF(lat, lon, h);

    console.log("Geographic origin established:", origin);

    return origin;
}

function hasGeoOrigin() {

    return origin !== null && reference !== null;
}

function geodeticToENU(lat, lon, h = 0) {

    if (!hasGeoOrigin()) {

        throw new Error("Geographic origin not established");
    }

    if (!validGeographicCoordinates(lat, lon)) {

        throw new Error("Invalid geographic coordinates");
    }

    const p = geodeticToECEF(lat, lon, h);

    const dx = p.x - reference.x;
    const dy = p.y - reference.y;
    const dz = p.z - reference.z;

    const phi = radians(origin.lat);
    const lambda = radians(origin.lon);

    return {

        east:
            -Math.sin(lambda) * dx
            + Math.cos(lambda) * dy,

        north:
            -Math.sin(phi) * Math.cos(lambda) * dx
            -Math.sin(phi) * Math.sin(lambda) * dy
            +Math.cos(phi) * dz,

        up:
            Math.cos(phi) * Math.cos(lambda) * dx
            +Math.cos(phi) * Math.sin(lambda) * dy
            +Math.sin(phi) * dz
    };
}