// Side-by-side accuracy tests. All numbers come from the server.
const testNumber = n => n === null || n === undefined ? "—" : Number(n).toFixed(2);

function showAccuracy(s) {
    const a = s.accuracy;
    el("testStart").disabled = a.running || !a.available || !s.ready;
    el("testFinish").disabled = el("testCancel").disabled = !a.running;
    el("testLive").textContent = a.running
        ? "Test running · INS moved " + testNumber(a.live?.ins) + " m · GPS moved " + testNumber(a.live?.gps) + " m"
        : a.note || (a.available ? "Ready to test" :
            "Waiting for both INS and GPS. Record in Mode 2, or in Mode 1 once the phone shows \"INS comparison ready\".");
    const key = JSON.stringify(a.rows);
    if (key === showAccuracy.key) return;
    showAccuracy.key = key;
    const table = el("testTable");
    table.replaceChildren();
    if (!a.rows.length) { el("testSummary").textContent = "No tests yet"; return; }
    const line = (cells, tag) => {
        const tr = table.insertRow();
        for (const [text, cls] of cells) {
            const c = document.createElement(tag);
            c.textContent = text;
            if (cls) c.className = cls;
            tr.append(c);
        }
    };
    line([["Time"],["Test"],["Taped (m)"],["INS (m)","ins"],["GPS (m)","gps"],
        ["INS error (m)","ins"],["GPS error (m)","gps"],["GPS claims ± (m)"]], "th");
    for (const r of a.rows) {
        const better = r.ins_error_m < r.gps_error_m;
        const worse = r.ins_error_m > r.gps_error_m;
        line([[r.time.slice(5,16)],[r.label],[testNumber(r.true_m)],[testNumber(r.ins_m),"ins"],[testNumber(r.gps_m),"gps"],
            [testNumber(r.ins_error_m),"ins"+(better?" closer":"")],
            [testNumber(r.gps_error_m),"gps"+(worse?" closer":"")],[testNumber(r.gps_claimed_accuracy_m)]], "td");
    }
    const m = a.summary;
    el("testSummary").textContent = "INS was closer in " + m.ins_better + " of " + m.tests +
        " tests · average error INS " + testNumber(m.ins.mean) + " m, GPS " + testNumber(m.gps.mean) +
        " m · worst INS " + testNumber(m.ins.worst) + " m, GPS " + testNumber(m.gps.worst) +
        " m · all results are in logs/accuracy_tests.csv";
}

async function testAction(action, extra) {
    try {
        el("testMessage").textContent = "";
        show(await requestBot(action, extra));
        return true;
    } catch (e) { el("testMessage").textContent = e.message; return false; }
}
el("testStart").onclick = () => testAction("test_start");
el("testCancel").onclick = () => testAction("test_cancel");
el("testFinish").onclick = async () => {
    const value = el("testTrue").value.trim();
    if (value === "") { el("testMessage").textContent = "Enter the taped distance in metres"; return; }
    if (await testAction("test_finish", {true_m: Number(value), label: el("testLabel").value}))
        el("testTrue").value = "";
};
