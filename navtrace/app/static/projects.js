"use strict";
/* Projects area: welcome, import preflight, project list, wheel setup, removal.
   Plain DOM only. Every server value is shown with textContent, never as HTML. No external files. */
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
  function clear(node) { while (node.firstChild) { node.removeChild(node.firstChild); } }
  function say(text, isError) {
    var m = $("proj-message");
    m.textContent = text || "";
    m.className = isError ? "error" : "";
  }

  function api(method, url, body) {
    var opts = { method: method, headers: {} };
    if (body !== undefined) {
      opts.headers["Content-Type"] = "application/json";
      opts.body = JSON.stringify(body);
    }
    return fetch(url, opts).then(function (r) {
      return r.json().then(function (data) { return { status: r.status, data: data }; },
        function () { return { status: r.status, data: { ok: false, issues: [{ reason: "The server sent an unreadable answer." }] } }; });
    }, function () {
      return { status: 0, data: { ok: false, issues: [{ reason: "NAVTRACE could not reach the local service." }] } };
    });
  }

  function issueList(issues, hideWhere) {
    var ul = h("ul", { class: "issues" });
    (issues || []).forEach(function (i) {
      var li = h("li", {}, h("span", { text: i.reason || i.code || "Problem" }));
      if (!hideWhere && (i.path || i.field)) { li.appendChild(h("span", { class: "where", text: " (" + [i.field, i.path].filter(Boolean).join(": ") + ")" })); }
      if (i.detail) { li.appendChild(h("details", {}, h("summary", { text: "Technical detail" }), h("pre", { text: i.detail }))); }
      ul.appendChild(li);
    });
    return ul;
  }

  /* ---------------------------------------------------------------- examples and recent projects */
  function loadExamples() {
    api("GET", "/api/examples").then(function (res) {
      var box = $("example-cards");
      clear(box);
      (res.data.examples || []).forEach(function (ex) {
        box.appendChild(h("div", { class: "card" },
          h("strong", { text: ex.title }),
          h("button", { type: "button", text: "Create project", onclick: function () { fromExample(ex.example_id); } })));
      });
    });
  }
  function fromExample(id) {
    api("POST", "/api/projects/from-example", { example_id: id }).then(function (res) {
      if (!res.data.ok) { say("The example project could not be created.", true); return; }
      say("Project created from the example.");
      loadProjects();
      openProject(res.data.project.project_id);
    });
  }
  function loadProjects() {
    api("GET", "/api/projects").then(function (res) {
      var ul = $("project-list");
      clear(ul);
      var list = res.data.projects || [];
      if (!list.length) { ul.appendChild(h("li", { text: "No projects yet. Import a model or choose a built-in example." })); return; }
      list.forEach(function (p) {
        var li = h("li", {}, h("strong", { text: p.name }),
          " " + (p.readable ? p.import_status : "unreadable record"), " ");
        if (p.readable) { li.appendChild(h("button", { type: "button", text: "Open", onclick: function () { openProject(p.project_id); } })); }
        li.appendChild(h("button", { type: "button", text: "Remove", onclick: function () { openProject(p.project_id, true); } }));
        ul.appendChild(li);
      });
    });
  }

  /* ---------------------------------------------------------------- import and preflight */
  var currentImport = null;

  function table(rows) {
    var t = h("table", {});
    rows.forEach(function (r) { t.appendChild(h("tr", {}, h("th", { text: r[0] }), h("td", { text: String(r[1]) }))); });
    return t;
  }
  function listOrNone(items) { return items && items.length ? items.map(function (x) { return Array.isArray(x) ? x.join(": ") : x; }).join("; ") : "none"; }

  function renderReport(data) {
    var box = $("preflight-view");
    clear(box);
    var r = data.report;
    box.appendChild(h("p", { class: "warning", text: r.trust_warning }));
    box.appendChild(h("h4", { text: data.ready_to_simulate ? "Ready to simulate" : "Not ready to simulate" }));
    box.appendChild(table([
      ["Format", r.format || "unknown"], ["Parse result", r.parse_result], ["Compile result", r.compile_result],
      ["Model name", r.model_name || ""],
      ["Counts", r.counts ? Object.keys(r.counts).map(function (k) { return k + " " + r.counts[k]; }).join(", ") : "not available"],
      ["Accepted meshes", r.accepted_meshes],
      ["Missing assets", listOrNone(r.missing_assets)], ["Unsupported assets", listOrNone(r.unsupported_assets)],
      ["Invalid paths", listOrNone(r.invalid_paths)], ["Forbidden declarations", listOrNone(r.forbidden_declarations)],
      ["Unsupported features", listOrNone(r.unsupported_features)],
      ["Control profiles offered", listOrNone(r.profiles_offered)]
    ]));
    var stages = h("ul", { class: "stages" });
    (r.stages || []).forEach(function (s) { stages.appendChild(h("li", { text: s.name + ": " + s.status })); });
    box.appendChild(h("h4", { text: "Checks" }));
    box.appendChild(stages);
    if ((r.limit_status || []).length) {
      var lt = h("table", {}, h("tr", {}, h("th", { text: "Limit" }), h("th", { text: "Limit value" }), h("th", { text: "Measured" }), h("th", { text: "Result" })));
      r.limit_status.forEach(function (l) {
        lt.appendChild(h("tr", {}, h("td", { text: l.name }), h("td", { text: String(l.limit) }), h("td", { text: String(l.measured) }), h("td", { text: l.result })));
      });
      box.appendChild(h("h4", { text: "Import limits" }));
      box.appendChild(lt);
    }
    if ((r.issues || []).length) { box.appendChild(h("h4", { text: "Problems found" })); box.appendChild(issueList(r.issues)); }
    if (data.ready_to_simulate) {
      currentImport = data.import_id;
      var nameInput = h("input", { type: "text", id: "imp-name", value: r.model_name || "", size: "30" });
      box.appendChild(h("p", {}, h("label", {}, "Project name ", nameInput), " ",
        h("button", { type: "button", text: "Create project", onclick: createFromImport }),
        h("button", { type: "button", text: "Cancel", onclick: cancelImport })));
    } else {
      currentImport = null;
      box.appendChild(h("p", { class: "note", text: "No project was created. Fix the problems above and check the model again." }));
    }
  }
  function runPreflight() {
    var main = $("imp-main").value.trim();
    var dir = $("imp-dir").value.trim();
    if (!main) { say("Enter the full path of the model file.", true); return; }
    say("Checking the model...");
    var body = { main_file: main };
    if (dir) { body.source_dir = dir; }
    api("POST", "/api/imports/preflight", body).then(function (res) {
      var box = $("preflight-view");
      clear(box);
      if (!res.data.ok) { say("The model was not checked.", true); box.appendChild(issueList(res.data.issues)); return; }
      say("");
      renderReport(res.data);
    });
  }
  function createFromImport() {
    if (!currentImport) { return; }
    api("POST", "/api/imports/" + currentImport + "/create", { name: $("imp-name").value }).then(function (res) {
      if (!res.data.ok) { say("The project could not be created.", true); clear($("preflight-view")); $("preflight-view").appendChild(issueList(res.data.issues)); return; }
      currentImport = null;
      clear($("preflight-view"));
      say("Project created. NAVTRACE copied the model into its own storage; your original files were not changed.");
      loadProjects();
      openProject(res.data.project.project_id);
    });
  }
  function cancelImport() {
    var id = currentImport;
    currentImport = null;
    clear($("preflight-view"));
    if (id) { api("DELETE", "/api/imports/" + id); }
  }

  /* ---------------------------------------------------------------- incident library counts */
  var incidentCounts = {};
  function countFor(exampleId) { return incidentCounts[exampleId] || 0; }
  function loadLibraryNote() {
    api("GET", "/api/incidents").then(function (res) {
      if (!res.data.ok) { return; }
      incidentCounts = {};
      res.data.incidents.forEach(function (i) { incidentCounts[i.example_id] = (incidentCounts[i.example_id] || 0) + 1; });
      var n = res.data.incidents.length;
      $("library-note").textContent = "Incident library: " + n + (n === 1 ? " incident" : " incidents") + " saved. Open the Incidents tab to inspect and replay them.";
    });
  }
  window.navtraceRefreshLibrary = loadLibraryNote;
  /* ---------------------------------------------------------------- project detail */
  function profileLabel(p) { return p === "differential_drive" ? "Differential drive" : p === "passive" ? "Passive" : p === "actuator_test" ? "Actuator test" : p; }

  function renderDetail(data) {
    var p = data.project;
    $("detail-panel").hidden = false;
    var box = $("project-detail");
    clear(box);
    box.appendChild(table([
      ["Name", p.name], ["Model name", p.model_identity.model_name], ["Model hash", p.model_identity.model_hash],
      ["Source", p.source.kind === "builtin" ? "Built-in example" : (p.source.format || "") + " import (managed copy)"],
      ["Import status", p.import_status],
      ["Control profiles offered", p.supported_features.control_profiles.map(profileLabel).join(", ") || "none"],
      ["Detectors", p.supported_features.detectors.join(", ")],
      ["Saved Incidents", p.source.kind === "builtin" ? countFor(p.source.example_id) : p.incident_ids.length]
    ]));
    if ((data.integrity_issues || []).length) {
      box.appendChild(h("p", { class: "error", text: "A managed model file is missing or changed. Runs are blocked until this is fixed." }));
      box.appendChild(issueList(data.integrity_issues));
    }
    var opts = h("div", { class: "options" }, h("h4", { text: "Run options" }));
    var dd = p.differential_drive_available;
    opts.appendChild(h("p", { text: "Passive: available." }));
    opts.appendChild(h("p", { text: dd ? "Differential drive: available." :
      "Differential drive: withheld" + (p.wheel_setup_available ? " until you confirm the left and right wheel joints and the wheel setup below validates." : ".") }));
    if (p.source.kind === "builtin") {
      opts.appendChild(h("button", { type: "button", text: "Open in Simulation Lab", onclick: function () {
        if (window.navtraceSelectExample) { window.navtraceSelectExample(p.source.example_id); }
      } }));
    } else {
      if (dd) { opts.appendChild(runForm(p)); }
      else { opts.appendChild(h("p", { class: "note", text: "Running needs the wheel setup. Confirm the left and right wheel joints below and save the setup, then the run options appear here." })); }
    }
    box.appendChild(opts);
    box.appendChild(h("button", { type: "button", text: "Remove project", onclick: function () { showRemove(p); } }));
    var wp = $("wheel-panel");
    wp.hidden = !p.wheel_setup_available;
    clear(wp);
    if (p.wheel_setup_available) { loadWheelPanel(p); }
  }
  /* ---------------------------------------------------------------- run options for an imported project */
  function runForm(p) {
    var wrap = h("div", { class: "run-form" });
    var msg = h("div", { class: "run-form-messages" });
    wrap.appendChild(h("p", { class: "note", text: "Runs the managed copy of your model with the differential-drive profile. Supported subset: two driven wheels about the base y axis. " +
      "The controller follows your waypoints only: it has no obstacle sensing and no path planning. Imported models get basic validation only; that does not make hostile files safe." }));
    wrap.appendChild(msg);
    api("GET", "/api/projects/" + p.project_id + "/run-options").then(function (res) {
      var d = res.data;
      if (!d.ok || !d.can_run) { msg.appendChild(h("p", { class: "error", text: (d.issues && d.issues[0] && d.issues[0].reason) || d.reason || "This project cannot run yet." })); return; }
      var def = d.defaults;
      var rowsBox = h("div", { class: "wp-rows" });
      function addRow(x, y) {
        var xi = h("input", { type: "text", size: "8", "aria-label": "Waypoint x (m)", value: String(x) });
        var yi = h("input", { type: "text", size: "8", "aria-label": "Waypoint y (m)", value: String(y) });
        var row = h("p", { class: "wp-row" }, "x (m) ", xi, " y (m) ", yi, " ",
          h("button", { type: "button", text: "Remove", onclick: function () { if (rowsBox.children.length > 1) { rowsBox.removeChild(row); } } }));
        row.xi = xi; row.yi = yi;
        rowsBox.appendChild(row);
      }
      def.waypoints.forEach(function (w) { addRow(w[0], w[1]); });
      wrap.appendChild(h("h5", { text: "Waypoints (at least one, in metres, world frame)" }));
      wrap.appendChild(rowsBox);
      wrap.appendChild(h("button", { type: "button", text: "Add waypoint", onclick: function () { addRow(0, 0); } }));
      function field(label, value) { var i = h("input", { type: "text", size: "8", value: String(value) }); wrap.appendChild(h("p", {}, h("label", {}, label + " ", i))); return i; }
      var lin = field("Max linear speed (m/s)", def.max_linear_speed_m_s);
      var ang = field("Max angular speed (rad/s)", def.max_angular_speed_rad_s);
      var dur = field("Max duration (s)", def.max_duration_s);
      wrap.appendChild(h("p", { class: "note", text: "Initial heading is 0 rad. The start position comes from the model. Defaults come from your saved wheel setup: wheel radius " +
        def.wheel_radius_m + " m, separation " + def.wheel_separation_m + " m, wheel speed limit " + def.max_wheel_speed_rad_s + " rad/s." }));
      var speed = h("select", {});
      ["real-time", "5x", "as fast as possible"].forEach(function (s) { speed.appendChild(h("option", { value: s, text: s })); });
      wrap.appendChild(h("p", {}, h("label", {}, "Speed ", speed)));
      function num(el) { var t = el.value.trim(); return t === "" ? null : Number(t); }
      wrap.appendChild(h("button", { type: "button", text: "Run in Simulation Lab", onclick: function () {
        clear(msg);
        Array.prototype.forEach.call(wrap.querySelectorAll("input"), function (el) { el.classList.remove("bad"); });
        var wps = Array.prototype.map.call(rowsBox.children, function (r) { return [num(r.xi), num(r.yi)]; });
        var body = { project_id: p.project_id, speed: speed.value, options: { waypoints: wps, max_linear_speed_m_s: num(lin), max_angular_speed_rad_s: num(ang), max_duration_s: num(dur) } };
        api("POST", "/api/runs", body).then(function (r) {
          if (r.data.ok) { if (window.navtraceShowRun) { window.navtraceShowRun(r.data.run); } return; }
          var issues = r.data.issues || [];
          msg.appendChild(h("p", { class: "error", text: "The run was not started. Fix these values:" }));
          var ul = h("ul", { class: "issues" });
          issues.forEach(function (i) {
            ul.appendChild(h("li", {}, h("strong", { text: (i.field || "run") + ": " }), h("span", { text: i.reason || i.code || "Problem" })));
            var m = /^waypoints\[(\d+)\](?:\.(x|y))?$/.exec(i.field || "");
            if (m && rowsBox.children[Number(m[1])]) {
              var row = rowsBox.children[Number(m[1])];
              if (m[2] !== "y") { row.xi.classList.add("bad"); }
              if (m[2] !== "x") { row.yi.classList.add("bad"); }
            }
            if (i.field === "max_linear_speed_m_s") { lin.classList.add("bad"); }
            if (i.field === "max_angular_speed_rad_s") { ang.classList.add("bad"); }
            if (i.field === "max_duration_s") { dur.classList.add("bad"); }
          });
          msg.appendChild(ul);
        });
      } }));
    });
    return wrap;
  }
  function openProject(id, thenRemove) {
    $("remove-panel").hidden = true;
    api("GET", "/api/projects/" + id).then(function (res) {
      if (!res.data.ok) { say("The project could not be opened.", true); $("detail-panel").hidden = false; clear($("project-detail")); $("project-detail").appendChild(issueList(res.data.issues)); return; }
      say("");
      renderDetail(res.data);
      if (thenRemove) { showRemove(res.data.project); }
    });
  }

  /* ---------------------------------------------------------------- removal */
  function showRemove(p) {
    var box = $("remove-panel");
    clear(box);
    box.hidden = false;
    box.appendChild(h("h4", { text: "Remove project: " + p.name }));
    box.appendChild(h("p", { text: "This removes the NAVTRACE project record. Your original model files are not touched." }));
    var n = p.incident_ids.length;
    var keep = h("input", { type: "radio", name: "inc-choice", value: "keep", id: "inc-keep", checked: "checked" });
    var del = h("input", { type: "radio", name: "inc-choice", value: "delete", id: "inc-delete" });
    if (n > 0) {
      box.appendChild(h("p", { text: "This project has " + n + " saved Incident" + (n === 1 ? "" : "s") + ". Choose what happens to them:" }));
      box.appendChild(h("p", {}, h("label", {}, keep, " Keep the Incidents (default). NAVTRACE keeps the model copies they need, so they stay replayable.")));
      box.appendChild(h("p", {}, h("label", {}, del, " Delete the Incidents and the model copies.")));
    }
    box.appendChild(h("button", { type: "button", text: "Remove", onclick: function () {
      var q = n > 0 ? "?incidents=" + (del.checked ? "delete" : "keep") : "";
      api("DELETE", "/api/projects/" + p.project_id + q).then(function (res) {
        if (!res.data.ok) { say("The project was not removed.", true); box.appendChild(issueList(res.data.issues)); return; }
        say("Project removed. Original files were not touched.");
        box.hidden = true; $("detail-panel").hidden = true;
        loadProjects();
      });
    } }));
    box.appendChild(h("button", { type: "button", text: "Cancel", onclick: function () { box.hidden = true; } }));
  }

  /* ---------------------------------------------------------------- URDF wheel confirmation (task 9.14) */
  function loadWheelPanel(p) {
    var wp = $("wheel-panel");
    var urdf = p.wheel_setup_mode === "urdf_add_actuators";
    wp.appendChild(h("h4", { text: urdf ? "Wheel setup (URDF)" : "Wheel setup (MJCF)" }));
    if (urdf) {
      wp.appendChild(h("p", { class: "note", text: "Supported: two driven wheels about the base y axis. NAVTRACE does not claim that arbitrary URDF files are supported. " +
        "Wheel joint suggestions below are suggestions only. You must confirm the left and right wheel joints. " +
        "NAVTRACE adds actuators to an in-memory copy and stores a separate derived model; your URDF and the managed copy are not modified." }));
    } else {
      wp.appendChild(h("p", { class: "note", text: "Supported: two driven wheels about the base y axis, each with its own velocity actuator in the MJCF file. " +
        "NAVTRACE does not add or change actuators in an MJCF model, and takes the control limits from those actuators. " +
        "Wheel joint suggestions below are suggestions only. You must confirm the left and right wheel joints, enter the wheel radius and separation, and choose the base body." }));
    }
    api("GET", "/api/projects/" + p.project_id + "/inspection").then(function (res) {
      if (!res.data.ok || !res.data.compile_ok) {
        wp.appendChild(h("p", { class: "error", text: "The managed model could not be inspected." }));
        if (res.data.issue) { wp.appendChild(h("p", { text: res.data.issue.reason + " " + (res.data.issue.next_step || "") })); }
        return;
      }
      var sum = res.data.summary;
      if (!urdf && sum.differential_drive.status === "unavailable") {
        wp.appendChild(h("p", { class: "error", text: "Differential drive is withheld: " + sum.differential_drive.reasons.join(" ") +
          " NAVTRACE adds wheel actuators to URDF models only, so add velocity actuators for the two wheel joints to the MJCF file." }));
        return;
      }
      buildWheelForm(wp, p, sum, urdf);
    });
  }
  function select(id, names, blankLabel) {
    var s = h("select", { id: id }, h("option", { value: "", text: blankLabel }));
    names.forEach(function (n) { s.appendChild(h("option", { value: n, text: n })); });
    return s;
  }
  function numField(id, label, value) {
    return h("label", {}, label + " ", h("input", { type: "number", step: "any", id: id, value: value === undefined ? "" : String(value) }));
  }
  function buildWheelForm(wp, p, summary, urdf) {
    var joints = summary.joints.filter(function (j) { return j.type === "hinge"; }).map(function (j) { return j.name; });
    var bases = summary.base_body_candidates.map(function (c) { return c.name; });
    if (summary.suggested_pair) {
      wp.appendChild(h("p", { text: "Suggestion (not applied): left wheel joint " + summary.suggested_pair[0] + ", right wheel joint " + summary.suggested_pair[1] + "." }));
    } else {
      wp.appendChild(h("p", { text: "NAVTRACE found no suggested wheel pair. You can still choose joints yourself if your model has two driven wheels about the base y axis." }));
    }
    var left = select("w-left", joints, "Choose the left wheel joint");
    var right = select("w-right", joints, "Choose the right wheel joint");
    var base = select("w-base", bases, "Choose the base body");
    var confirm = h("input", { type: "checkbox", id: "w-confirm" });
    var kids = [
      h("p", {}, h("label", {}, "Left wheel joint ", left)), h("p", {}, h("label", {}, "Right wheel joint ", right)),
      h("p", {}, h("label", {}, "Base body ", base)),
      h("p", {}, numField("w-radius", "Wheel radius (m)")), h("p", {}, numField("w-sep", "Wheel separation (m)"))];
    if (urdf) {
      kids.push(h("p", {}, numField("w-cmin", "Wheel velocity limit, lower (rad/s)", -20)), h("p", {}, numField("w-cmax", "Wheel velocity limit, upper (rad/s)", 20)),
        h("p", {}, numField("w-force", "Torque limit (N*m, optional)")), h("p", {}, numField("w-kv", "Velocity gain kv", 0.2)));
    }
    kids.push(h("p", {}, h("label", {}, confirm, " I confirm these are the left and right wheel joints of my robot.")));
    var form = h("div", { class: "wheel-form" });
    kids.forEach(function (k) { form.appendChild(k); });
    wp.appendChild(form);
    var out = h("div", { id: "wheel-result" });
    var save = h("button", { type: "button", id: "w-save", text: "Save wheel setup", disabled: "disabled" });
    function num(id) { var el = $(id); if (!el) { return null; } var v = el.value.trim(); return v === "" ? null : Number(v); }
    var anyway = false;  // "Use my values anyway" was chosen for the values now in the form
    var FIELD_IDS = { left_joint: "w-left", right_joint: "w-right", base_body: "w-base", wheel_radius_m: "w-radius",
      wheel_separation_m: "w-sep", ctrl_min: "w-cmin", ctrl_max: "w-cmax", kv: "w-kv", force_limit: "w-force" };
    function body() {
      return { confirmed: confirm.checked, left_joint: left.value || null, right_joint: right.value || null, base_body: base.value || null,
        wheel_radius_m: num("w-radius"), wheel_separation_m: num("w-sep"), ctrl_min: num("w-cmin"), ctrl_max: num("w-cmax"),
        force_limit: num("w-force"), kv: num("w-kv"), use_my_values_anyway: anyway };
    }
    function mark(fields) {
      Object.keys(FIELD_IDS).forEach(function (f) { var el = $(FIELD_IDS[f]); if (el) { el.classList.remove("bad"); } });
      fields.forEach(function (f) { var el = $(FIELD_IDS[f]); if (el) { el.classList.add("bad"); } });
    }
    function validate() {
      api("POST", "/api/projects/" + p.project_id + "/wheels/validate", body()).then(function (r) { show(r, false); });
    }
    function show(res, stored) {
      clear(out);
      var d = res.data;
      var pl = d.plausibility || null;
      var heading = d.ok ? (stored ? "Wheel setup saved" : "Validation passed") : (d.needs_second_confirmation ? "Check your values" : "Validation failed");
      out.appendChild(h("h4", { text: heading }));
      if ((d.issues || []).length) { out.appendChild(issueList(d.issues, true)); }
      else if (d.error) { out.appendChild(h("p", { class: d.ok ? "" : "error", text: d.error })); }
      var bad = (d.issues || []).map(function (i) { return i.field; });
      if (d.needs_second_confirmation && pl) {
        out.appendChild(h("p", { text: "NAVTRACE compared your radius and separation with the model's geometry. This is a plausibility check, not a verification, and your values may be right." }));
        var wl = h("ul", { class: "issues" });
        pl.warnings.forEach(function (w) { wl.appendChild(h("li", { text: w.message })); bad.push(w.field); });
        out.appendChild(wl);
        out.appendChild(h("p", {}, h("button", { type: "button", text: "Use my values anyway", onclick: function () { anyway = true; validate(); } }),
          " Or change the values above and validate again. Nothing has been saved."));
      }
      if (pl && (pl.notes || []).length) {
        out.appendChild(h("p", { class: "note", text: "Not compared with the model: " + pl.notes.join(" ") }));
      }
      if (d.ok && pl && pl.accepted_anyway) {
        out.appendChild(h("p", { class: "note", text: "You chose to use values that differ from what NAVTRACE measured on the model. This is recorded with the project." }));
      }
      mark(bad);
      out.appendChild(h("p", { text: "This project offers now: " + (d.saved_profiles || []).map(profileLabel).join(", ") + "." }));
      if (d.ok && !stored) { out.appendChild(h("p", { text: "After saving, it would also offer: " + (d.profiles_offered || []).filter(function (x) { return (d.saved_profiles || []).indexOf(x) < 0; }).map(profileLabel).join(", ") + "." })); }
      if (!d.ok) { out.appendChild(h("p", { class: "note", text: "Start-related options stay withheld. Differential drive is not offered until validation succeeds. Supported: " + (d.supported_subset || "two driven wheels about the base y axis") + "." })); }
      if (d.ok && (d.added_actuators || []).length) {
        out.appendChild(h("p", { text: "Actuators added to a derived copy (your files are not changed): " + d.added_actuators.map(function (a) { return a.name + " on " + a.target_joint; }).join(", ") }));
      }
      save.disabled = !(d.ok && !stored);
    }
    function changed() { save.disabled = true; anyway = false; }
    form.addEventListener("input", changed);
    form.addEventListener("change", changed);
    wp.appendChild(h("button", { type: "button", text: "Validate", onclick: validate }));
    save.addEventListener("click", function () {
      api("POST", "/api/projects/" + p.project_id + "/wheels/apply", body()).then(function (r) {
        show(r, true);
        if (r.data.ok) { say("Wheel setup saved. Differential drive is now offered."); api("GET", "/api/projects/" + p.project_id).then(function (g) { if (g.data.ok) { renderDetail(g.data); } }); loadProjects(); }
      });
    });
    wp.appendChild(save);
    wp.appendChild(out);
  }

  /* ---------------------------------------------------------------- folder upload (task 9.17) */
  var ALLOWED_EXT = [".xml", ".urdf", ".stl", ".obj", ".png", ".jpg", ".jpeg"];
  var picked = [];         // files that will be sent: { file, rel }
  var skipped = [];        // files not sent: { path, reason }
  var currentUpload = null;

  function extOf(name) { var i = name.lastIndexOf("."); return i < 0 ? "" : name.slice(i).toLowerCase(); }
  function renderRejected(list) {
    var box = $("upload-rejected");
    clear(box);
    if (!list.length) { return; }
    box.appendChild(h("h4", { text: "Files not sent or not accepted (" + list.length + ")" }));
    var ul = h("ul", { class: "issues" });
    list.forEach(function (r) { ul.appendChild(h("li", {}, h("strong", { text: r.path || "(no name)" }), h("span", { text: ": " + r.reason }))); });
    box.appendChild(ul);
  }
  function onFolderChosen(ev) {
    var source = ev && ev.target && ev.target.id === "imp-files" ? "imp-files" : "imp-folder";
    $(source === "imp-files" ? "imp-folder" : "imp-files").value = "";   // one source at a time
    var files = Array.prototype.slice.call($(source).files || []);
    picked = []; skipped = [];
    files.forEach(function (f) {
      var parts = (f.webkitRelativePath || f.name).split("/");
      if (f.webkitRelativePath) { parts.shift(); }   // drop the chosen folder's own name
      var rel = parts.join("/");
      if (parts.some(function (p) { return p.charAt(0) === "."; })) { skipped.push({ path: rel, reason: "Hidden files and folders are not sent." }); return; }
      if (ALLOWED_EXT.indexOf(extOf(f.name)) < 0) { skipped.push({ path: rel, reason: "Not a model, mesh or texture file type NAVTRACE reads, so it was not sent." }); return; }
      picked.push({ file: f, rel: rel });
    });
    var mains = picked.filter(function (x) { var e = extOf(x.rel); return e === ".xml" || e === ".urdf"; })
      .sort(function (a, b) { return a.rel.split("/").length - b.rel.split("/").length || (a.rel < b.rel ? -1 : 1); });
    var sel = $("imp-main-select");
    clear(sel);
    mains.forEach(function (m) { sel.appendChild(h("option", { value: m.rel, text: m.rel })); });
    $("upload-main-row").hidden = mains.length < 2;
    renderRejected(skipped);
    $("btn-upload").disabled = mains.length === 0;
    $("upload-progress").textContent = mains.length === 0
      ? (files.length ? "No .xml or .urdf model file was found in that selection." : "")
      : picked.length + " file(s) will be sent, " + skipped.length + " skipped. The main model file is " + mains[0].rel + (mains.length > 1 ? " (change it above)." : ".");
  }
  function putFile(uid, item) {
    return fetch("/api/uploads/" + uid + "/file?path=" + encodeURIComponent(item.rel), {
      method: "PUT", headers: { "Content-Type": "application/octet-stream" }, body: item.file
    }).then(function (r) { return r.json().then(function (d) { return d; }, function () { return { ok: false, issues: [{ reason: "The server sent an unreadable answer." }] }; }); },
      function () { return { ok: false, issues: [{ reason: "NAVTRACE could not reach the local service." }] }; });
  }
  function uploadAndCheck() {
    var main = $("imp-main-select").value;
    if (!main) { return; }
    $("btn-upload").disabled = true;
    clear($("preflight-view"));
    var rejected = skipped.slice();
    var prev = currentUpload; currentUpload = null;
    (prev ? api("DELETE", "/api/uploads/" + prev) : Promise.resolve()).then(function () { return api("POST", "/api/uploads"); }).then(function (res) {
      if (!res.data.ok) { say("The upload could not be started.", true); $("btn-upload").disabled = false; return; }
      var uid = res.data.upload_id; currentUpload = uid;
      var i = 0;
      function next() {
        if (i >= picked.length) { return Promise.resolve(); }
        var item = picked[i++];
        $("upload-progress").textContent = "Sending file " + i + " of " + picked.length + ": " + item.rel;
        if (item.file.size > res.data.max_file_bytes) {
          rejected.push({ path: item.rel, reason: "The file is over the size limit of " + res.data.max_file_bytes + " bytes, so it was not sent." });
          return next();
        }
        return putFile(uid, item).then(function (d) {
          if (!d.ok) { (d.issues || []).forEach(function (is) { rejected.push({ path: item.rel, reason: is.reason || "Not accepted." }); }); }
          return next();
        });
      }
      return next().then(function () {
        renderRejected(rejected);
        var sent = picked.length - (rejected.length - skipped.length);
        $("upload-progress").textContent = sent + " file(s) uploaded. Checking the model...";
        if (rejected.some(function (r) { return r.path === main; })) {
          $("upload-progress").textContent = "The main model file was not accepted, so the model was not checked. See the list above.";
          $("btn-upload").disabled = false;
          return null;
        }
        return api("POST", "/api/uploads/" + uid + "/preflight", { main_file: main });
      });
    }).then(function (res) {
      $("btn-upload").disabled = false;
      if (!res) { return; }
      if (!res.data.ok) { say("The model was not checked.", true); $("preflight-view").appendChild(issueList(res.data.issues)); return; }
      say("");
      $("upload-progress").textContent = "";
      renderReport(res.data);
      if (res.data.upload_discarded) {
        currentUpload = null;
        $("preflight-view").appendChild(h("p", { class: "note", text: "NAVTRACE removed the uploaded copy. After you fix the files, choose the folder again." }));
      }
    });
  }

  /* ---------------------------------------------------------------- wiring */
  $("btn-import").addEventListener("click", function () { $("import-panel").hidden = false; $("imp-folder").focus(); });
  $("btn-examples").addEventListener("click", function () { $("examples-panel").scrollIntoView(); });
  $("btn-preflight").addEventListener("click", runPreflight);
  $("imp-folder").addEventListener("change", onFolderChosen);
  $("imp-files").addEventListener("change", onFolderChosen);
  $("btn-upload").addEventListener("click", uploadAndCheck);
  loadExamples();
  loadProjects();
  loadLibraryNote();
})();
