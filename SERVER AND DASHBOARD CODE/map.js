const canvas = document.getElementById("map");
const ctx = canvas.getContext("2d");
let actualTrail = [];

// The second estimate, drawn next to the selected one for comparison.
let otherTrail = [];
let localizationMode = "INS";
let gpsAccuracy = null;
const TRACK_COLOR = { INS: "#38bdf8", GPS: "#4ade80" };

let mapSize = 5;

const robot = {
    x: 0,
    y: 0,
    heading: 0
};

function getScale() {
    return canvas.width / mapSize;
}

function worldToScreen(x, y) {

    const scale = getScale();

    return {
        x: canvas.width / 2 + x * scale,
        y: canvas.height / 2 - y * scale
    };
}

function screenToWorld(px, py) {

    const scale = getScale();

    return {
        x: (px - canvas.width / 2) / scale,
        y: (canvas.height / 2 - py) / scale
    };
}

function drawGrid() {

    ctx.clearRect(0, 0, canvas.width, canvas.height);

    const half = mapSize / 2;

    ctx.strokeStyle = "#243449";
    ctx.lineWidth = 1;

    for (let i = Math.ceil(-half); i <= half; i++) {

        const vertical = worldToScreen(i, 0);
        const horizontal = worldToScreen(0, i);

        ctx.beginPath();

        ctx.moveTo(vertical.x, 0);
        ctx.lineTo(vertical.x, canvas.height);

        ctx.moveTo(0, horizontal.y);
        ctx.lineTo(canvas.width, horizontal.y);

        ctx.stroke();
    }

    // East and North axes

    ctx.strokeStyle = "#64748b";
    ctx.lineWidth = 2;

    ctx.beginPath();

    ctx.moveTo(canvas.width / 2, 0);
    ctx.lineTo(canvas.width / 2, canvas.height);

    ctx.moveTo(0, canvas.height / 2);
    ctx.lineTo(canvas.width, canvas.height / 2);

    ctx.stroke();

    ctx.fillStyle = "white";
    ctx.font = "14px Arial";

    ctx.fillText("N", canvas.width / 2 + 10, 20);
    ctx.fillText("E", canvas.width - 20,
                 canvas.height / 2 - 10);
}

function drawRobot() {

    const p = worldToScreen(robot.x, robot.y);

    ctx.save();

    ctx.translate(p.x, p.y);
    ctx.rotate(radians(robot.heading));

    ctx.fillStyle = TRACK_COLOR[localizationMode];

    ctx.beginPath();

    ctx.moveTo(0, -14);
    ctx.lineTo(-9, 10);
    ctx.lineTo(9, 10);

    ctx.closePath();
    ctx.fill();

    ctx.restore();
}
// How far off the phone itself says its GPS may be
function drawGpsAccuracy() {

    const trail = localizationMode === "GPS" ? actualTrail : otherTrail;
    const point = trail.at(-1);

    if (!point) return;

    const p = worldToScreen(point.x, point.y);

    ctx.fillStyle = TRACK_COLOR.GPS;
    ctx.beginPath();
    ctx.arc(p.x, p.y, 5, 0, Math.PI * 2);
    ctx.fill();

    if (gpsAccuracy === null) return;

    ctx.beginPath();
    ctx.arc(p.x, p.y, gpsAccuracy * getScale(), 0, Math.PI * 2);
    ctx.fillStyle = "rgba(74,222,128,0.07)";
    ctx.fill();
    ctx.strokeStyle = "rgba(74,222,128,0.55)";
    ctx.lineWidth = 1;
    ctx.stroke();
}

function drawActualTrail() {

    drawTrail(otherTrail, TRACK_COLOR[localizationMode === "GPS" ? "INS" : "GPS"]);
    drawTrail(actualTrail, TRACK_COLOR[localizationMode]);
    drawGpsAccuracy();
}

function drawTrail(trail, color) {

    if (trail.length < 2) return;

    ctx.beginPath();

    trail.forEach((point, index) => {

        const p = worldToScreen(
            point.x,
            point.y
        );

        if (index === 0 || point.breakBefore) {

            ctx.moveTo(p.x, p.y);

        } else {

            ctx.lineTo(p.x, p.y);
        }
    });

    ctx.strokeStyle = color;
    ctx.lineWidth = 3;

    ctx.stroke();
}

function render() {

    drawGrid();

    drawActualTrail();

    if (typeof drawTrajectory === "function") {

        drawTrajectory();
    }

    if (typeof drawSimulation === "function") {

        drawSimulation();
    }

    if (actualTrail.length) drawRobot();

    document.getElementById("coordinates").textContent =

        `Grid X: ${robot.x.toFixed(2)} m | ` +

        `Grid Y: ${robot.y.toFixed(2)} m | ` +

        `Grid heading: ${robot.heading.toFixed(1)}°`;
}
document.getElementById("mapSize")
    .addEventListener("change", function () {

        mapSize = Number(this.value);

        render();
    });

render();