let rawPath = [];
let processedPath = [];

let drawingEnabled = false;
let isDrawing = false;

const waypointTolerance = 0.05;

const drawButton = document.getElementById("drawPath");
const processButton = document.getElementById("processPath");
const clearButton = document.getElementById("clearPath");
const pathInfo = document.getElementById("pathInfo");


// Convert pointer position to world coordinates

function getPointerPosition(event) {

    const rect = canvas.getBoundingClientRect();

    const px = (event.clientX - rect.left)
        * canvas.width / rect.width;

    const py = (event.clientY - rect.top)
        * canvas.height / rect.height;

    return screenToWorld(px, py);
}


// Calculate distance between two points

function pointDistance(a, b) {

    return Math.hypot(
        b.x - a.x,
        b.y - a.y
    );
}


// Calculate total path length

function calculatePathLength(path) {

    let length = 0;

    for (let i = 1; i < path.length; i++) {

        length += pointDistance(
            path[i - 1],
            path[i]
        );
    }

    return length;
}


// Enable drawing

drawButton.addEventListener("click", () => {

    if (isDrawing) return;

    drawingEnabled = !drawingEnabled;

    drawButton.classList.toggle(
        "active",
        drawingEnabled
    );

    pathInfo.textContent = drawingEnabled
        ? "Draw a path on the map"
        : "Drawing disabled";
});


// Begin drawing

canvas.addEventListener("pointerdown", event => {

    if (
        !drawingEnabled ||
        isDrawing ||
        event.button !== 0
    ) return;

    isDrawing = true;

    // Clear the previous trajectory

    rawPath = [];
    processedPath = [];

    // Reset the previous simulation

    if (typeof resetTrajectorySimulation === "function") {

        resetTrajectorySimulation();
    }

    canvas.setPointerCapture(event.pointerId);

    rawPath.push(getPointerPosition(event));

    render();
});


// Capture successive points

canvas.addEventListener("pointermove", event => {

    if (!isDrawing) return;

    const point = getPointerPosition(event);

    const lastPoint = rawPath[rawPath.length - 1];

    if (pointDistance(lastPoint, point) >= 0.01) {

        rawPath.push(point);

        pathInfo.textContent =
            `Recording: ${rawPath.length} points`;

        render();
    }
});


// Finish drawing

function finishDrawing() {

    if (!isDrawing) return;

    isDrawing = false;
    drawingEnabled = false;

    drawButton.classList.remove("active");

    pathInfo.textContent =

        `Raw points: ${rawPath.length} | ` +

        `Length: ${calculatePathLength(rawPath)
            .toFixed(2)} m`;
}


canvas.addEventListener("pointerup", event => {

    if (isDrawing) {

        const point = getPointerPosition(event);

        if (
            pointDistance(rawPath.at(-1), point)
            > 0.000001
        ) {

            rawPath.push(point);
        }

        render();
    }

    finishDrawing();
});


canvas.addEventListener(
    "pointercancel",
    finishDrawing
);

canvas.addEventListener(
    "lostpointercapture",
    finishDrawing
);


// Calculate shortest distance from a point
// to a line segment

function perpendicularDistance(point, start, end) {

    const dx = end.x - start.x;
    const dy = end.y - start.y;

    const lengthSquared = dx * dx + dy * dy;

    if (lengthSquared === 0) {

        return pointDistance(point, start);
    }

    let t = (

        (point.x - start.x) * dx +

        (point.y - start.y) * dy

    ) / lengthSquared;

    t = Math.max(0, Math.min(1, t));

    const projection = {

        x: start.x + t * dx,

        y: start.y + t * dy
    };

    return pointDistance(point, projection);
}


// Ramer-Douglas-Peucker simplification

function simplifyPath(path, tolerance) {

    if (path.length <= 2) {

        return path.map(point => ({ ...point }));
    }

    const start = path[0];
    const end = path[path.length - 1];

    let maximumDistance = 0;
    let index = 0;

    // Find the point with maximum deviation

    for (let i = 1; i < path.length - 1; i++) {

        const distance = perpendicularDistance(

            path[i],

            start,

            end
        );

        if (distance > maximumDistance) {

            maximumDistance = distance;

            index = i;
        }
    }

    // Preserve important points

    if (maximumDistance > tolerance) {

        const firstSection = simplifyPath(

            path.slice(0, index + 1),

            tolerance
        );

        const secondSection = simplifyPath(

            path.slice(index),

            tolerance
        );

        return [

            ...firstSection.slice(0, -1),

            ...secondSection
        ];
    }

    // Remove unnecessary intermediate points

    return [

        { ...start },

        { ...end }
    ];
}


// Shortest leg the robot can drive between two turns

const minimumLeg = 0.30;


// Waypoints for the robot: simplified shape without legs that are too short.
// The corner whose removal changes the drawn shape least goes first.

function buildRoute(path, tolerance) {

    const route = simplifyPath(path, tolerance);

    while (route.length > 2) {

        let short = -1;

        for (let i = 1; i < route.length; i++) {

            const leg = pointDistance(route[i - 1], route[i]);

            if (leg < minimumLeg &&
                (short < 0 || leg < pointDistance(route[short - 1], route[short])))
                short = i;
        }

        if (short < 0) break;

        const candidates = [short - 1, short]
            .filter(i => i > 0 && i < route.length - 1);

        const change = i => perpendicularDistance(
            route[i], route[i - 1], route[i + 1]);

        candidates.sort((p, q) => change(p) - change(q));

        route.splice(candidates[0], 1);
    }

    return route;
}


// Process recorded path

processButton.addEventListener("click", () => {

    if (isDrawing) return;

    if (rawPath.length < 2) {

        pathInfo.textContent =
            "Draw a valid path first";

        return;
    }

    // Reset any previous simulation

    if (typeof resetTrajectorySimulation === "function") {

        resetTrajectorySimulation();
    }

    // Generate adaptive waypoints

    processedPath = buildRoute(

        rawPath,

        waypointTolerance
    );

    const rawLength =
        calculatePathLength(rawPath);

    const processedLength =
        calculatePathLength(processedPath);

    if (processedLength < 0.000001) {

        processedPath = [];

        pathInfo.textContent =
            "Path too small. Draw a larger path.";

        render();

        return;
    }

    const reduction = (

        (1 - processedPath.length / rawPath.length)
        * 100

    ).toFixed(1);

    pathInfo.textContent =

        `Raw: ${rawPath.length} | ` +

        `Waypoints: ${processedPath.length} | ` +

        `Reduction: ${reduction}% | ` +

        `Raw Length: ${rawLength.toFixed(2)} m | ` +

        `Planned Length: ${processedLength.toFixed(2)} m`;

    console.log(

        "Adaptive waypoints:",

        processedPath
    );

    render();
});


// Draw a sequence of points

function drawPathLine(path, color) {

    if (path.length === 0) return;

    ctx.beginPath();

    path.forEach((point, index) => {

        const screen = worldToScreen(

            point.x,

            point.y
        );

        if (index === 0) {

            ctx.moveTo(screen.x, screen.y);

        } else {

            ctx.lineTo(screen.x, screen.y);
        }
    });

    ctx.strokeStyle = color;

    ctx.lineWidth = 2;

    ctx.stroke();
}


// Draw trajectory and adaptive waypoints

function drawTrajectory() {

    // Raw drawn trajectory

    drawPathLine(rawPath, "#64748b");

    // Simplified reference trajectory

    drawPathLine(processedPath, "#f59e0b");

    // Adaptive waypoints

    processedPath.forEach(point => {

        const p = worldToScreen(

            point.x,

            point.y
        );

        ctx.beginPath();

        ctx.arc(

            p.x,

            p.y,

            3,

            0,

            Math.PI * 2
        );

        ctx.fillStyle = "#fbbf24";

        ctx.fill();
    });
}


// Clear all paths

clearButton.addEventListener("click", () => {

    rawPath = [];
    processedPath = [];

    isDrawing = false;
    drawingEnabled = false;

    // Clear previous simulation

    if (typeof resetTrajectorySimulation === "function") {

        resetTrajectorySimulation();
    }

    drawButton.classList.remove("active");

    pathInfo.textContent = "No path drawn";

    render();
});


render();