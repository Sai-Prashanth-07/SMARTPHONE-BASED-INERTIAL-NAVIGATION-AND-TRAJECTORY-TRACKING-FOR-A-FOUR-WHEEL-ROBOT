// The phone's east/north frame and the drawing's first-leg frame are distinct.
let lastPhoneSession = null;
let measuredPlan = null, measuredRun = null, runOrigin = null;
let otherZero = null;
let phoneZero = null, plottedFrame = null, lastRecovery = 0;
function showTelemetry(s) {
    const d = s.diagnostic;
    const recovery = d.reacquisitions ?? 0;
    const reconnected = recovery !== lastRecovery;
    lastRecovery = recovery;
    if (d.session && d.session !== lastPhoneSession) {
        lastPhoneSession=d.session;
        phoneZero=otherZero=null;
        otherTrail=[];
        if(!s.active) {
            measuredPlan=measuredRun=runOrigin=plottedFrame=null;
            actualTrail=[];
        }
    }
    const pair = d.server_rev==="R5" ? (d.phone_rev==="R5" ? "R5 linked" :
        (s.packets ? "Older phone build" : "Waiting for R5 phone")) : "Older server build";
    if (d.localization) localizationMode = d.localization;
    gpsAccuracy = d.gps?.accuracy_m ?? null;
    const modeName = d.localization === "GPS" ? "Mode 1: phone GPS · " : d.localization === "INS" ? "Mode 2: INS · " : "";
    el("connectionStatus").textContent = modeName + pair + " · " + d.diagnosis +
        (d.motion && s.ready ? " · "+d.motion : "");
    el("geoOrigin").textContent = "Android destination  " + d.android_target;
    el("packetCount").textContent =
        "UDP " + (d.udp_port || d.listening.join("/")) + " · received " + d.raw_packets +
        " · accepted " + s.packets + " · rejected " + d.rejected_packets +
        " · wrong IP " + d.wrong_ip_packets + " · age " + (s.age_ms ?? "—") + " ms" +
        (d.candidate_packets ? " · reacquiring " + d.candidate_packets + "/10" : "") +
        " · recoveries " + (d.reacquisitions ?? 0);
    el("sourceInfo").textContent = (d.expected_phone_ip ? "Phone only " + d.expected_phone_ip :
        s.phone ? "Phone found at " + s.phone : "Looking for the phone on any address") +
        (d.last_sender_ip && d.last_sender_ip !== s.phone ? " · last sender " + d.last_sender_ip : "") +
        (d.last_rejection && !s.ready ? " · " + d.last_rejection : "");
    const ip = s.phone || d.expected_phone_ip;
    if (ip) updateCameraHost(ip);
    if (s.pose) {
        const [x,y,h] = s.pose;
        if (!phoneZero) phoneZero = [x,y];
        el("geoPosition").textContent = "E " + x.toFixed(3) + " m · N " + y.toFixed(3) +
            " m · " + ((h*180/Math.PI+360)%360).toFixed(1) + "°";
        const derived = Number.isFinite(d.position_speed_mps)
            ? d.position_speed_mps.toFixed(3)+" m/s" : "—";
        el("travelledDistance").textContent = "Phone speed " + s.speed.toFixed(3) +
            " m/s · coordinate speed " + derived +
            " · since Clear Trail " + Math.hypot(x-phoneZero[0],y-phoneZero[1]).toFixed(3) + " m";
        el("localizationMotion").textContent =
            "Position unchanged (within 2 cm): " + (d.position_unchanged_s ?? "—") + " s" +
            (d.raw_pose ? " · incoming E/N " + d.raw_pose.slice(0,2).map(n=>n.toFixed(3)).join(", ") + " m" : "");
    }
    // Match the server's tracker frame. Its initial coordinate is the
    // first waypoint, even when the first poll arrives after movement.
    const samePlan = storedID && storedID === s.plan_id;
    if (samePlan && s.active && s.position && s.run_id !== measuredRun) {
        const p = preparedTrajectory?.waypoints?.[0];
        runOrigin = p ? [p.x,p.y] : null;
        measuredPlan = storedID;
        measuredRun = s.run_id;
    }
    const pathFrame = samePlan && s.position && measuredPlan === storedID &&
        measuredRun === s.run_id && runOrigin;
    const frame = pathFrame ? s.run_id : "phone";
    if (frame !== plottedFrame) { actualTrail = []; otherTrail = []; }
    if (frame !== plottedFrame) otherZero = null;
    plottedFrame = frame;
    if (pathFrame) {
        [robot.x,robot.y] = s.position;
        robot.heading = s.heading ?? 0;
        const net = Math.hypot(robot.x-runOrigin[0],robot.y-runOrigin[1]);
        const label = s.mode==="sim" ? "Simulated" : "Estimated";
        const status = !s.active ? " · final snapshot" : s.state==="paused" ? (s.ready ? " · paused, live pose" : " · paused, last pose") : "";
        const speed = s.mode!=="sim" && s.active && s.ready && Number.isFinite(s.speed)
            ? " · Phone speed " + s.speed.toFixed(3) + " m/s" : "";
        el("travelledDistance").textContent = label+" run displacement "+net.toFixed(3)+" m"+status+speed;
        el("frame").textContent = (s.mode === "sim" ? "Simulation" : "Path-relative phone estimate") +
            (s.state==="paused" ? " · paused" : s.active ? "" : " · ended · Clear Trail for live view");
    } else if (s.pose) {
        robot.x = s.pose[0] - phoneZero[0];
        robot.y = s.pose[1] - phoneZero[1];
        robot.heading = (s.pose[2]*180/Math.PI+360)%360;
        el("frame").textContent = s.ready ? "Live phone · relative to reset" : "Last phone position · waiting for stable packets";
    } else {
        el("frame").textContent = "Waiting for phone";
        render();
        return;
    }
    // The estimate that is not selected, zeroed at the same moment.
    const other = localizationMode === "GPS" ? "ins" : "gps";
    let q = null;
    if (pathFrame) q = s.run_tracks?.[other] ?? null;
    else if (d.tracks?.[other]) {
        const p = d.tracks[other];
        if (!otherZero) otherZero = [p[0]-robot.x, p[1]-robot.y];
        q = [p[0]-otherZero[0], p[1]-otherZero[1]];
    }
    if (q) {
        const w = otherTrail.at(-1);
        if (!w || Math.hypot(w.x-q[0],w.y-q[1]) >= .01) otherTrail.push({x:q[0],y:q[1]});
        if (otherTrail.length>10000) otherTrail.splice(0,500);
    }
    el("trackGap").textContent = (q
        ? "INS and GPS are " + Math.hypot(q[0]-robot.x,q[1]-robot.y).toFixed(2) + " m apart"
        : "Only " + (localizationMode==="GPS" ? "GPS" : "INS") + " received") +
        (d.gps ? " · GPS claims ±" + (d.gps.accuracy_m ?? "?") + " m, last fix " +
            (d.gps.age_ms/1000).toFixed(1) + " s old (" + d.gps.source + ")" : "");
    const last = actualTrail.at(-1);
    if (!last || Math.hypot(last.x-robot.x,last.y-robot.y) >= .01)
        actualTrail.push({x:robot.x,y:robot.y,breakBefore:s.mode!=="sim" && (!s.ready || reconnected)});
    if (actualTrail.length>10000) actualTrail.splice(0,500);
    render();
}
document.getElementById("clearTrail").onclick = () => {
    if (current?.active) return;
    measuredPlan = measuredRun = runOrigin = null;
    phoneZero = otherZero = plottedFrame = null;
    actualTrail = [];
    otherTrail = [];
    if (current) showTelemetry(current);
    render();
};
