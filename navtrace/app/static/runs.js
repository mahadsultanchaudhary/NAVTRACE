"use strict";
/* Simulation Lab, Live Monitor and Incidents. Plain DOM; every server value is shown with textContent. */
(function () {
  var $ = function (id) { return document.getElementById(id); };
  function h(tag, props) {
    var node = document.createElement(tag);
    Object.keys(props || {}).forEach(function (k) {
      if (k === "text") { node.textContent = props[k]; }
      else if (k === "class") { node.className = props[k]; }
      else if (k.indexOf("on") === 0) { node.addEventListener(k.slice(2), props[k]); }
      else { node.setAttribute(k, props[k]); }
    });
    for (var i = 2; i < arguments.length; i++) {
      var c = arguments[i];
      if (c === null || c === undefined) { continue; }
      node.appendChild(typeof c === "string" ? document.createTextNode(c) : c);
    }
    return node;
  }
  function clear(n) { while (n.firstChild) { n.removeChild(n.firstChild); } }
  function api(method, url, body) {
    var opts = { method: method, headers: {} };
    if (body !== undefined) { opts.headers["Content-Type"] = "application/json"; opts.body = JSON.stringify(body); }
    return fetch(url, opts).then(function (r) {
      return r.json().then(function (d) { return d; }, function () { return { ok: false, issues: [{ reason: "The server sent an unreadable answer." }] }; });
    }, function () { return { ok: false, issues: [{ reason: "NAVTRACE could not reach the local service." }] }; });
  }
  function firstIssue(d) { return d && d.issues && d.issues[0] ? d.issues[0].reason : "Something went wrong."; }
  function rows(table, data) {
    clear(table);
    data.forEach(function (r) { table.appendChild(h("tr", {}, h("th", { text: r[0] }), h("td", { text: String(r[1]) }))); });
  }
  function fmt(v, n) { return typeof v === "number" ? v.toFixed(n === undefined ? 3 : n) : String(v); }

  /* ------------------------------------------------------------ drawing */
  function fitMap(canvas, pts, extra, obstacles) {
    var all = pts.concat(extra || []);
    (obstacles || []).forEach(function (poly) { poly.forEach(function (p) { all.push(p); }); });
    var minx = -0.5, maxx = 1, miny = -1, maxy = 1;
    all.forEach(function (p) { minx = Math.min(minx, p[0]); maxx = Math.max(maxx, p[0]); miny = Math.min(miny, p[1]); maxy = Math.max(maxy, p[1]); });
    var pad = 0.4; minx -= pad; maxx += pad; miny -= pad; maxy += pad;
    var sx = canvas.width / (maxx - minx), sy = canvas.height / (maxy - miny), s = Math.min(sx, sy);
    return { s: s, tx: function (x) { return (x - minx) * s; }, ty: function (y) { return canvas.height - (y - miny) * s; } };
  }
  var ROBOT_MIN_PX = 14;
  /* Two-wheeled robot drawn to scale in metres (chassis 0.30 x 0.20, wheels 0.10 x 0.02 at y = +/-0.12, caster dot at the
     rear, heading arrow). When the map scale would draw the chassis under ROBOT_MIN_PX, the whole robot is enlarged about its
     centre so that it stays visible; the drawing is then larger than the real robot. */
  function drawRobot(ctx, f, pose) {
    var k = Math.max(1, ROBOT_MIN_PX / (0.30 * f.s)), u = f.s * k;
    ctx.save();
    ctx.translate(f.tx(pose[0]), f.ty(pose[1]));
    ctx.rotate(-pose[2]);
    ctx.scale(u, -u);
    ctx.lineWidth = 1.5 / u;
    ctx.fillStyle = "#4af"; ctx.fillRect(-0.15, -0.10, 0.30, 0.20);
    ctx.fillStyle = "#ddd";
    ctx.fillRect(-0.05, 0.11, 0.10, 0.02); ctx.fillRect(-0.05, -0.13, 0.10, 0.02);
    ctx.fillStyle = "#fff"; ctx.beginPath(); ctx.arc(-0.12, 0, 0.025, 0, 6.3); ctx.fill();
    ctx.strokeStyle = "#fff"; ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0.22, 0); ctx.lineTo(0.17, 0.04); ctx.moveTo(0.22, 0); ctx.lineTo(0.17, -0.04); ctx.stroke();
    ctx.restore();
  }
  function drawMap(canvas, trail, waypoints, marker, obstacles, pose) {
    var ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#101418"; ctx.fillRect(0, 0, canvas.width, canvas.height);
    var f = fitMap(canvas, trail, waypoints, obstacles);
    ctx.fillStyle = "#6a6a78";
    (obstacles || []).forEach(function (poly) { ctx.beginPath(); poly.forEach(function (p, i) { if (i === 0) { ctx.moveTo(f.tx(p[0]), f.ty(p[1])); } else { ctx.lineTo(f.tx(p[0]), f.ty(p[1])); } }); ctx.closePath(); ctx.fill(); });
    ctx.strokeStyle = "#8a8"; ctx.lineWidth = 2; ctx.beginPath();
    trail.forEach(function (p, i) { if (i === 0) { ctx.moveTo(f.tx(p[0]), f.ty(p[1])); } else { ctx.lineTo(f.tx(p[0]), f.ty(p[1])); } });
    ctx.stroke();
    ctx.fillStyle = "#fc3";
    (waypoints || []).forEach(function (w) { ctx.beginPath(); ctx.arc(f.tx(w[0]), f.ty(w[1]), 6, 0, 6.3); ctx.fill(); });
    if (marker) { ctx.strokeStyle = "#f55"; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(f.tx(marker[0]), f.ty(marker[1]), 12, 0, 6.3); ctx.stroke(); }
    if (pose) { drawRobot(ctx, f, pose); }
  }
  function niceStep(span, target) {
    var raw = span / target, pow = Math.pow(10, Math.floor(Math.log(raw) / Math.LN10)), n = raw / pow;
    return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * pow;
  }
  function drawChart(canvas, t, series, triggerTime) {
    var ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#101418"; ctx.fillRect(0, 0, canvas.width, canvas.height);
    if (!t.length) { return; }
    var left = 54, right = 12, top = 10, bottom = 34;
    var t0 = t[0], t1 = t[t.length - 1] || t0 + 1, vmax = 0.05;
    series.forEach(function (s) { s.v.forEach(function (v) { vmax = Math.max(vmax, Math.abs(v)); }); });
    var vstep = niceStep(vmax, 4), vtop = Math.ceil(vmax / vstep) * vstep;
    var tstep = niceStep(Math.max(1e-9, t1 - t0), 6);
    function X(x) { return left + (x - t0) / Math.max(1e-9, t1 - t0) * (canvas.width - left - right); }
    function Y(y) { return canvas.height - bottom - y / vtop * (canvas.height - bottom - top); }
    ctx.font = "11px sans-serif"; ctx.lineWidth = 1;
    ctx.fillStyle = "#ccd"; ctx.strokeStyle = "#2b3340";
    ctx.textAlign = "right"; ctx.textBaseline = "middle";
    for (var v = 0; v <= vtop + vstep / 2; v += vstep) {
      ctx.beginPath(); ctx.moveTo(left, Y(v)); ctx.lineTo(canvas.width - right, Y(v)); ctx.stroke();
      ctx.fillText(fmt(v, vstep < 0.1 ? 2 : 1), left - 5, Y(v));
    }
    ctx.textAlign = "center"; ctx.textBaseline = "top";
    for (var x = Math.ceil(t0 / tstep) * tstep; x <= t1 + 1e-9; x += tstep) {
      ctx.beginPath(); ctx.moveTo(X(x), canvas.height - bottom); ctx.lineTo(X(x), canvas.height - bottom + 4); ctx.stroke();
      ctx.fillText(fmt(x, tstep < 1 ? 1 : 0), X(x), canvas.height - bottom + 6);
    }
    ctx.fillText("time (s)", left + (canvas.width - left - right) / 2, canvas.height - 13);
    ctx.save(); ctx.translate(11, top + (canvas.height - bottom - top) / 2); ctx.rotate(-Math.PI / 2);
    ctx.textBaseline = "middle"; ctx.fillText("speed (m/s)", 0, 0); ctx.restore();
    ctx.strokeStyle = "#667"; ctx.beginPath(); ctx.moveTo(left, top); ctx.lineTo(left, canvas.height - bottom); ctx.lineTo(canvas.width - right, canvas.height - bottom); ctx.stroke();
    series.forEach(function (s) {
      ctx.strokeStyle = s.color; ctx.lineWidth = 2; ctx.beginPath();
      s.v.forEach(function (val, i) { if (i === 0) { ctx.moveTo(X(t[i]), Y(val)); } else { ctx.lineTo(X(t[i]), Y(val)); } });
      ctx.stroke();
    });
    if (triggerTime !== null && triggerTime !== undefined) {
      ctx.lineWidth = 1; ctx.strokeStyle = "#f55"; ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.moveTo(X(triggerTime), top); ctx.lineTo(X(triggerTime), canvas.height - bottom); ctx.stroke(); ctx.setLineDash([]);
    }
  }

  /* ------------------------------------------------------------ lab and monitor */
  var lastStatus = "";
  function applyRun(run) {
    $("lab-status").textContent = run.status;
    var active = ["Running", "Paused", "Capturing incident"].indexOf(run.status) >= 0;
    $("lab-start").disabled = active;
    $("lab-stop").disabled = !active;
    $("lab-pause").disabled = !(run.status === "Running" || run.status === "Capturing incident");
    $("lab-resume").disabled = run.status !== "Paused";
    drawMap($("mon-map"), run.trail || [], run.waypoints || [], null, run.obstacles || [], (run.trail || []).length ? [run.x, run.y, run.yaw || 0] : null);
    rows($("mon-numbers"), [
      ["Status", run.status], [run.source_kind === "project" ? "Imported project" : "Example", run.title || run.example_id || "-"], ["Simulated time (s)", fmt(run.sim_time, 2)], ["Step", run.step],
      ["Position x, y (m)", fmt(run.x, 2) + ", " + fmt(run.y, 2)], ["Commanded speed (m/s)", fmt(run.commanded_speed_m_s, 2)],
      ["Measured speed (m/s)", fmt(run.speed_m_s, 3)], ["Achieved real-time factor", fmt(run.real_time_factor, 2)],
      ["Rolling buffer (MiB)", fmt(run.buffer_mib, 1)], ["Recorded gaps", run.gaps]
    ]);
    var ul = $("mon-events"); clear(ul);
    (run.events || []).slice().reverse().forEach(function (e) { ul.appendChild(h("li", { text: "[" + e.severity + "] t=" + e.sim_time + " s: " + e.text })); });
    var link = $("mon-incident-link"); clear(link);
    (run.incident_ids || []).forEach(function (id) { link.appendChild(h("button", { type: "button", text: "Open incident " + id, onclick: function () { openIncident(id); showArea("incidents"); } })); });
    if (run.error) { $("lab-message").textContent = run.error; $("lab-message").className = "error"; }
    if (lastStatus !== run.status && ["Completed", "Timed Out", "Failed", "Terminated"].indexOf(run.status) >= 0) { loadIncidents(); }
    lastStatus = run.status;
  }
  function poll() { api("GET", "/api/runs/current").then(function (d) { if (d.ok) { applyRun(d.run); } }); }
  function showArea(id) {
    document.querySelectorAll("#tabs button, .area").forEach(function (el) { el.classList.remove("active"); });
    document.querySelector('#tabs button[data-area="' + id + '"]').classList.add("active");
    $(id).classList.add("active");
  }
  function initLab() {
    api("GET", "/api/runs/options").then(function (d) {
      if (!d.ok) { return; }
      d.examples.forEach(function (e) { $("lab-example").appendChild(h("option", { value: e.example_id, text: e.title })); });
      d.speeds.forEach(function (s) { $("lab-speed").appendChild(h("option", { value: s, text: s })); });
      $("lab-example").value = "incident";
      $("lab-speed").value = "5x";
    });
    $("lab-start").addEventListener("click", function () {
      $("lab-message").textContent = ""; $("lab-message").className = "";
      api("POST", "/api/runs", { example_id: $("lab-example").value, speed: $("lab-speed").value }).then(function (d) {
        if (!d.ok) { $("lab-message").textContent = firstIssue(d); $("lab-message").className = "error"; return; }
        applyRun(d.run); showArea("live-monitor");
      });
    });
    ["pause", "resume", "stop"].forEach(function (c) {
      $("lab-" + c).addEventListener("click", function () { api("POST", "/api/runs/current/command", { command: c }).then(function (d) { if (d.ok) { applyRun(d.run); } }); });
    });
    setInterval(poll, 500);
    poll();
  }

  /* ------------------------------------------------------------ incidents */
  var openId = null;
  function loadIncidents() {
    api("GET", "/api/incidents").then(function (d) {
      if (!d.ok) { return; }
      if (window.navtraceRefreshLibrary) { window.navtraceRefreshLibrary(); }
      var ul = $("inc-list"); clear(ul);
      $("inc-empty").hidden = d.incidents.length > 0;
      d.incidents.forEach(function (i) {
        ul.appendChild(h("li", {}, h("button", { type: "button", text: i.title + " | " + i.severity + " | " + i.capture_status + " | replay " + i.replay_availability + " | " + i.created, onclick: function () { openIncident(i.incident_id); } })));
      });
    });
  }
  function openIncident(id) {
    openId = id;
    api("GET", "/api/incidents/" + encodeURIComponent(id)).then(function (d) {
      if (!d.ok) { return; }
      var m = d.incident, tr = m.triggers[0];
      $("inc-detail").hidden = false;
      $("inc-title").textContent = m.title;
      rows($("inc-facts"), [
        ["Detector", tr.detector_id + ": " + tr.message], ["Severity", tr.severity], ["Triggered at", fmt(tr.sim_time, 2) + " s (step " + tr.step + ")"],
        ["Capture status", m.capture_status], ["Replay availability", m.replay_availability],
        ["Missing items", m.missing_items.length ? m.missing_items.join("; ") : "none"],
        ["Replay unavailable because", (m.replay_unavailable_reasons || []).length ? m.replay_unavailable_reasons.join("; ") : "-"],
        ["Replay start checkpoint", "step " + m.start_checkpoint.step + " (t=" + fmt(m.start_checkpoint.sim_time, 2) + " s)"],
        ["Pre-event window", fmt(m.pre_event_window_actual_s, 2) + " s actual, " + m.pre_event_window_nominal_s + " s nominal"],
        ["Post-event window", fmt(m.post_event_window_actual_s, 2) + " s actual, " + m.post_event_window_nominal_s + " s nominal"],
        ["Trigger records", m.triggers.length], ["Run", m.run_id + " (" + m.example_id + ")"],
        ["Recorded on", m.environment.mujoco_version + ", " + m.environment.os + ", " + m.environment.cpu],
        ["Telemetry gaps (do not affect replay)", m.telemetry_gaps.length], ["Control or checkpoint gaps", m.control_gaps.length]
      ]);
      $("inc-cause").textContent = tr.note;
      $("inc-legend-range").textContent = "Simulated time " + fmt((d.series.time || [0])[0], 1) + " s to " + fmt((d.series.time || [0]).slice(-1)[0], 1) + " s.";
      var s = d.series;
      drawChart($("inc-chart"), s.time || [], [{ v: s.cmd_speed || [], color: "#4af" }, { v: s.speed || [], color: "#6c6" }], tr.sim_time);
      var trail = (s.x || []).map(function (x, i) { return [x, s.y[i]]; });
      var trigPt = null, trigPose = null;
      (s.time || []).forEach(function (t, i) { if (trigPt === null && t >= tr.sim_time) { trigPt = [s.x[i], s.y[i]]; trigPose = [s.x[i], s.y[i], (s.yaw || [])[i] || 0]; } });
      drawMap($("inc-map"), trail, [], trigPt, m.obstacles || [], trigPose);
      $("inc-replay").disabled = m.replay_availability !== "Available";
      showReplay(d.replay);
    });
  }
  function showReplay(r) {
    var box = $("inc-replay-result"); clear(box);
    if (!r) { return; }
    box.appendChild(h("h4", { text: "Replay result: " + r.result }));
    box.appendChild(h("p", { text: r.reason }));
    if (r.environment_differences && r.environment_differences.length) {
      box.appendChild(h("p", { class: "warning", text: "Environment differs: " + r.environment_differences.join("; ") + ". Replay verification is not claimed." }));
    }
    if (r.diffs && r.diffs.length) {
      var t = h("table", {}, h("tr", {}, h("th", { text: "Signal" }), h("th", { text: "Max difference" }), h("th", { text: "RMS" }), h("th", { text: "Tolerance" }), h("th", { text: "First step over" }), h("th", { text: "Within" })));
      r.diffs.forEach(function (x) {
        t.appendChild(h("tr", {}, h("td", { text: x.signal }), h("td", { text: x.max_abs.toExponential(2) }), h("td", { text: x.rms.toExponential(2) }),
          h("td", { text: x.tolerance.toExponential(0) }), h("td", { text: x.first_exceeding_step === null ? "-" : String(x.first_exceeding_step) }), h("td", { text: x.within ? "yes" : "no" })));
      });
      box.appendChild(t);
      box.appendChild(h("p", { text: r.compared_steps + " recorded steps compared." }));
    }
    box.appendChild(h("p", { class: "note", text: r.wording }));
  }
  function initIncidents() {
    $("inc-replay").addEventListener("click", function () {
      if (!openId) { return; }
      $("inc-replay").disabled = true;
      $("inc-replay-result").textContent = "Replaying in a new process...";
      api("POST", "/api/incidents/" + encodeURIComponent(openId) + "/replay").then(function (d) {
        $("inc-replay").disabled = false;
        if (!d.ok) { $("inc-replay-result").textContent = firstIssue(d); return; }
        showReplay(d.replay);
      });
    });
    loadIncidents();
  }
  window.navtraceShowRun = function (run) { applyRun(run); showArea("live-monitor"); };
  window.navtraceSelectExample = function (exampleId) {
    $("lab-example").value = exampleId;
    $("lab-message").className = "";
    $("lab-message").textContent = "Example selected. Choose a speed and click Start.";
    showArea("simulation-lab");
  };
  function initSettings() {
    api("GET", "/api/settings-info").then(function (d) {
      if (!d.ok) { $("set-trust").textContent = firstIssue(d); return; }
      $("set-trust").textContent = d.trust_warning;
      $("set-pending").textContent = d.pending_notice;
      rows($("set-env"), [["Data folder", d.data_folder], ["Exports folder", d.exports_folder], ["Port", d.port],
        ["MuJoCo version", d.mujoco_version], ["Operating system", d.os], ["CPU", d.cpu]]);
      function pairs(o) { return Object.keys(o).map(function (k) { return [k, o[k]]; }); }
      rows($("set-tol"), pairs(d.replay_tolerances));
      rows($("set-det"), pairs(d.detector_a));
      rows($("set-limits"), pairs(d.import_limits));
      rows($("set-queues"), pairs(d.queue_bounds));
      $("set-license").textContent = "License: " + d.license;
    });
  }
  initLab();
  initIncidents();
  initSettings();
})();
