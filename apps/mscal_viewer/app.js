/* mscal artifact viewer — read-only camera-calibrate bundle (M5a–M5c). */

(function () {
  "use strict";

  const SAMPLE_BASE = "/examples/artifacts/camera_calibrate_minimal/";
  const API_LOAD_BUNDLE = "/api/load-camera-calibrate-bundle";

  const state = {
    texts: {},
    parsed: {},
    errors: [],
  };

  const viewTableState = {
    sortKey: "max_error_px",
    sortDir: "desc",
    filterFrame: "",
    filterMaxErrorMin: "",
    filterRmseMin: "",
    filterPoseFailedOnly: false,
    filterError: "",
  };

  const THRESHOLDS = {
    maxWarn: 3.0,
    maxSevere: 5.0,
    rmseWarn: 2.0,
  };

  const SORTABLE_COLUMNS = [
    { key: "view_index", label: "view_index", type: "number" },
    { key: "frame_path", label: "frame_path", type: "string" },
    { key: "point_count", label: "point_count", type: "number" },
    { key: "rmse_px", label: "rmse_px", type: "number" },
    { key: "mean_error_px", label: "mean_error_px", type: "number" },
    { key: "max_error_px", label: "max_error_px", type: "number" },
    { key: "pose_ok", label: "pose_ok", type: "bool" },
  ];

  function $(id) {
    return document.getElementById(id);
  }

  function parseYaml(text, label) {
    if (!text || !text.trim()) {
      return { ok: false, error: label + " is empty" };
    }
    try {
      return { ok: true, value: jsyaml.load(text) };
    } catch (e) {
      return { ok: false, error: label + ": " + (e.message || String(e)) };
    }
  }

  function basename(path) {
    if (!path) return "";
    const parts = String(path).split(/[/\\]/);
    return parts[parts.length - 1] || path;
  }

  function fmt(v) {
    if (v === null || v === undefined) return "—";
    if (typeof v === "number") {
      if (!Number.isFinite(v)) return "—";
      return Math.abs(v) >= 100 ? v.toFixed(2) : v.toFixed(4);
    }
    return String(v);
  }

  function tableFromObject(obj, keys) {
    const rows = keys
      .map(function (k) {
        const v = obj && obj[k];
        return (
          "<tr><th>" +
          escapeHtml(k) +
          "</th><td>" +
          escapeHtml(fmt(v)) +
          "</td></tr>"
        );
      })
      .join("");
    return "<table class=\"data\">" + rows + "</table>";
  }

  function escapeHtml(s) {
    return String(s)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;");
  }

  function statusBadge(status) {
    const s = status || "unknown";
    return (
      '<span class="badge badge-' +
      escapeHtml(s) +
      '">' +
      escapeHtml(s) +
      "</span>"
    );
  }

  function listOrNone(arr) {
    if (!arr || !arr.length) {
      return "<p class=\"hint\">(none)</p>";
    }
    return (
      "<ul class=\"compact\">" +
      arr.map(function (x) {
        return "<li>" + escapeHtml(x) + "</li>";
      }).join("") +
      "</ul>"
    );
  }

  function fmtCell(v) {
    if (v === null || v === undefined || v === "") return "n/a";
    if (typeof v === "boolean") return v ? "true" : "false";
    if (typeof v === "number") {
      if (!Number.isFinite(v)) return "n/a";
      return Math.abs(v) >= 100 ? v.toFixed(2) : v.toFixed(4);
    }
    return String(v);
  }

  function warningSummary(view) {
    const w = view && view.warnings;
    if (!w || !w.length) return "0";
    if (w.length === 1) return "1: " + w[0];
    return w.length + ": " + w[0] + "; …";
  }

  function rowHighlightClass(view) {
    const classes = [];
    const maxPx = view && view.max_error_px;
    const rmsePx = view && view.rmse_px;
    if (typeof maxPx === "number" && Number.isFinite(maxPx)) {
      if (maxPx > THRESHOLDS.maxSevere) classes.push("row-severe-max");
      else if (maxPx > THRESHOLDS.maxWarn) classes.push("row-warn-max");
    }
    if (typeof rmsePx === "number" && Number.isFinite(rmsePx)) {
      if (rmsePx > THRESHOLDS.rmseWarn) classes.push("row-warn-rmse");
    }
    return classes.join(" ");
  }

  function parseFilterNumber(text) {
    const t = (text || "").trim();
    if (!t) return { ok: true, value: null };
    const n = Number(t);
    if (!Number.isFinite(n)) {
      return { ok: false, error: "Invalid number: " + t };
    }
    return { ok: true, value: n };
  }

  function readViewFiltersFromDom() {
    viewTableState.filterFrame = ($("filter-frame").value || "").trim();
    viewTableState.filterMaxErrorMin = ($("filter-max-error").value || "").trim();
    viewTableState.filterRmseMin = ($("filter-rmse").value || "").trim();
    viewTableState.filterPoseFailedOnly = $("filter-pose-failed").checked;
    viewTableState.filterError = "";

    const maxF = parseFilterNumber(viewTableState.filterMaxErrorMin);
    const rmseF = parseFilterNumber(viewTableState.filterRmseMin);
    const msgs = [];
    if (!maxF.ok) msgs.push(maxF.error);
    if (!rmseF.ok) msgs.push(rmseF.error);
    if (msgs.length) {
      viewTableState.filterError = msgs.join("; ");
    }
    return { maxF: maxF, rmseF: rmseF };
  }

  function applyViewFilters(views) {
    const parsed = readViewFiltersFromDom();
    const frameNeedle = viewTableState.filterFrame.toLowerCase();
    return views.filter(function (v) {
      if (viewTableState.filterPoseFailedOnly && v.pose_ok !== false) {
        return false;
      }
      if (frameNeedle) {
        const fp = (v.frame_path || "").toLowerCase();
        if (fp.indexOf(frameNeedle) < 0) return false;
      }
      if (parsed.maxF.ok && parsed.maxF.value !== null) {
        const maxPx = v.max_error_px;
        if (typeof maxPx !== "number" || !Number.isFinite(maxPx)) {
          return false;
        }
        if (maxPx < parsed.maxF.value) return false;
      }
      if (parsed.rmseF.ok && parsed.rmseF.value !== null) {
        const rmse = v.rmse_px;
        if (typeof rmse !== "number" || !Number.isFinite(rmse)) {
          return false;
        }
        if (rmse < parsed.rmseF.value) return false;
      }
      return true;
    });
  }

  function sortValue(view, key, type) {
    const v = view[key];
    if (type === "bool") {
      if (v === true) return 1;
      if (v === false) return 0;
      return null;
    }
    if (type === "number") {
      if (typeof v === "number" && Number.isFinite(v)) return v;
      return null;
    }
    if (v === null || v === undefined) return null;
    return String(v).toLowerCase();
  }

  function compareViews(a, b) {
    const col = SORTABLE_COLUMNS.find(function (c) {
      return c.key === viewTableState.sortKey;
    });
    const type = col ? col.type : "number";
    const dir = viewTableState.sortDir === "asc" ? 1 : -1;
    const va = sortValue(a, viewTableState.sortKey, type);
    const vb = sortValue(b, viewTableState.sortKey, type);

    const aMissing = va === null;
    const bMissing = vb === null;
    if (aMissing && bMissing) return 0;
    if (aMissing) return 1;
    if (bMissing) return -1;

    if (type === "string") {
      if (va < vb) return -1 * dir;
      if (va > vb) return 1 * dir;
      return 0;
    }
    if (va < vb) return -1 * dir;
    if (va > vb) return 1 * dir;
    return 0;
  }

  function sortViews(views) {
    return views.slice().sort(compareViews);
  }

  function sortIndicator(key) {
    if (viewTableState.sortKey !== key) return "";
    return viewTableState.sortDir === "asc" ? " ▲" : " ▼";
  }

  function onSortHeaderClick(key) {
    if (viewTableState.sortKey === key) {
      viewTableState.sortDir =
        viewTableState.sortDir === "asc" ? "desc" : "asc";
    } else {
      viewTableState.sortKey = key;
      viewTableState.sortDir = key === "frame_path" ? "asc" : "desc";
    }
    renderReprojectionViewsTable();
  }

  function clearViewFilters() {
    $("filter-frame").value = "";
    $("filter-max-error").value = "";
    $("filter-rmse").value = "";
    $("filter-pose-failed").checked = false;
    viewTableState.filterError = "";
    renderReprojectionViewsTable();
  }

  function renderReprojectionViewsTable() {
    const rep = state.parsed.reproj;
    const filtersEl = $("reprojection-view-filters");
    const countEl = $("reprojection-view-count");
    const tableEl = $("reprojection-views-table");
    const validationEl = $("filter-validation");

    if (!rep) {
      filtersEl.classList.add("hidden");
      countEl.textContent = "";
      tableEl.innerHTML = "<p>Not available</p>";
      return;
    }

    const allViews = rep.views || [];
    if (!allViews.length) {
      filtersEl.classList.add("hidden");
      countEl.textContent = "";
      tableEl.innerHTML =
        "<p class=\"hint\">No reprojection views available</p>";
      return;
    }

    filtersEl.classList.remove("hidden");
    readViewFiltersFromDom();

    if (viewTableState.filterError) {
      validationEl.textContent = viewTableState.filterError;
      validationEl.classList.remove("hidden");
    } else {
      validationEl.textContent = "";
      validationEl.classList.add("hidden");
    }

    const filtered = applyViewFilters(allViews);
    const sorted = sortViews(filtered);

    countEl.textContent =
      "Showing " + sorted.length + " / " + allViews.length + " views";

    const headerCells = SORTABLE_COLUMNS.map(function (col) {
      return (
        '<th class="sortable" data-sort-key="' +
        escapeHtml(col.key) +
        '">' +
        escapeHtml(col.label) +
        sortIndicator(col.key) +
        "</th>"
      );
    }).join("");

    const rows = sorted
      .map(function (v, i) {
        const cls = rowHighlightClass(v);
        return (
          '<tr class="' +
          escapeHtml(cls) +
          '"><td>' +
          (i + 1) +
          "</td><td>" +
          escapeHtml(fmtCell(v.view_index)) +
          '</td><td class="path-cell" title="' +
          escapeHtml(v.frame_path || "") +
          '">' +
          escapeHtml(v.frame_path || "n/a") +
          "</td><td>" +
          escapeHtml(fmtCell(v.timestamp_ns)) +
          "</td><td>" +
          escapeHtml(fmtCell(v.pose_ok)) +
          "</td><td>" +
          escapeHtml(fmtCell(v.point_count)) +
          "</td><td>" +
          escapeHtml(fmtCell(v.rmse_px)) +
          "</td><td>" +
          escapeHtml(fmtCell(v.mean_error_px)) +
          "</td><td>" +
          escapeHtml(fmtCell(v.max_error_px)) +
          "</td><td>" +
          escapeHtml(warningSummary(v)) +
          "</td></tr>"
        );
      })
      .join("");

    tableEl.innerHTML =
      '<div class="table-scroll"><table class="data views-table"><thead><tr>' +
      "<th>#</th>" +
      headerCells +
      "<th>warnings</th></tr></thead><tbody>" +
      rows +
      "</tbody></table></div>";

    tableEl.querySelectorAll("th.sortable").forEach(function (th) {
      th.addEventListener("click", function () {
        onSortHeaderClick(th.getAttribute("data-sort-key"));
      });
    });
  }

  function topViews(views, key, n) {
    if (!views || !views.length) return [];
    return views
      .slice()
      .sort(function (a, b) {
        return (b[key] || 0) - (a[key] || 0);
      })
      .slice(0, n);
  }

  function detectBundleType(artifacts, result, quality, reproj) {
    if (result && result.schema === "mscal.camera_intrinsics.v1") {
      return "camera-calibrate";
    }
    if (quality && quality.calibration_type === "camera_intrinsics") {
      return "camera-calibrate";
    }
    if (reproj && reproj.schema === "mscal.camera_reprojection_report.v1") {
      return "camera-calibrate";
    }
    if (artifacts && artifacts.schema === "mscal.artifacts.v1") {
      return "camera-calibrate (index only)";
    }
    return "unknown";
  }

  function renderBundleSummary() {
    const a = state.parsed.artifacts;
    const named = (a && a.named) || {};
    const expected = ["result", "quality", "reprojection_report"];
    const rows = expected
      .map(function (key) {
        const rel = named[key] || "—";
        const loaded = !!state.parsed[key === "reprojection_report" ? "reproj" : key];
        return (
          "<tr><th>" +
          escapeHtml(key) +
          "</th><td>" +
          escapeHtml(rel) +
          " " +
          (loaded ? "✓ loaded" : "— not loaded") +
          "</td></tr>"
        );
      })
      .join("");
    const bundleType = detectBundleType(
      state.parsed.artifacts,
      state.parsed.result,
      state.parsed.quality,
      state.parsed.reproj
    );
    $("bundle-summary").innerHTML =
      "<p><strong>Bundle type:</strong> " +
      escapeHtml(bundleType) +
      "</p>" +
      (a
        ? tableFromObject(a, ["schema", "run_id", "out_dir"])
        : "<p>artifacts.yaml not loaded</p>") +
      "<h3>Indexed artifacts</h3><table class=\"data\">" +
      rows +
      "</table>";
  }

  function renderResult() {
    const r = state.parsed.result;
    if (!r) {
      $("result-summary").innerHTML = "<p>Not available</p>";
      return;
    }
    const intr = r.intrinsics || {};
    const dist = (r.distortion && r.distortion.coefficients) || [];
    $("result-summary").innerHTML =
      tableFromObject(r, [
        "schema",
        "sensor_id",
        "solver_name",
        "camera_model",
        "success",
      ]) +
      "<h3>Image size</h3>" +
      tableFromObject(r.image_size || {}, ["width", "height"]) +
      "<h3>Intrinsics</h3>" +
      tableFromObject(intr, ["fx", "fy", "cx", "cy"]) +
      "<h3>Distortion (radtan)</h3><table class=\"data\">" +
      dist
        .map(function (c, i) {
          return (
            "<tr><th>k" +
            (i + 1) +
            "</th><td>" +
            escapeHtml(fmt(c)) +
            "</td></tr>"
          );
        })
        .join("") +
      "</table>" +
      "<h3>Fit</h3>" +
      tableFromObject(r, [
        "rms_reprojection_error",
        "view_count",
        "observation_count",
      ]);
  }

  function renderChecks(checks) {
    if (!checks || typeof checks !== "object") {
      return "<p>Not available</p>";
    }
    const rows = Object.keys(checks)
      .sort()
      .map(function (k) {
        const ok = !!checks[k];
        return (
          "<tr><th>" +
          escapeHtml(k) +
          '</th><td class="' +
          (ok ? "check-true" : "check-false") +
          '">' +
          (ok ? "true" : "false") +
          "</td></tr>"
        );
      })
      .join("");
    return "<table class=\"data\">" + rows + "</table>";
  }

  function renderQuality() {
    const q = state.parsed.quality;
    if (!q) {
      $("quality-summary").innerHTML = "<p>Not available</p>";
      return;
    }
    let html =
      "<p><strong>Status:</strong> " +
      statusBadge(q.status) +
      " &nbsp; <strong>Profile:</strong> " +
      escapeHtml(q.profile || "—") +
      "</p>" +
      tableFromObject(q, [
        "schema",
        "sensor_id",
        "calibration_type",
        "solver_name",
        "camera_model",
      ]) +
      "<h3>Warnings</h3>" +
      listOrNone(q.warnings) +
      "<h3>Rejection reasons</h3>" +
      listOrNone(q.rejection_reasons) +
      "<h3>Checks</h3>" +
      renderChecks(q.checks);
    if (q.reprojection_metrics) {
      html +=
        "<h3>Reprojection metrics (quality.yaml)</h3>" +
        tableFromObject(q.reprojection_metrics, [
          "reprojection_rmse_px",
          "reprojection_mean_error_px",
          "reprojection_median_error_px",
          "reprojection_max_error_px",
          "reprojection_view_count",
          "reprojection_total_point_count",
          "worst_view_rmse_px",
          "worst_view_max_error_px",
          "views_over_max_error_threshold",
          "views_over_rmse_threshold",
        ]);
    } else {
      html += "<h3>Reprojection metrics</h3><p>Not available</p>";
    }
    $("quality-summary").innerHTML = html;
  }

  function renderViewTable(views, title) {
    if (!views.length) return "<h3>" + title + "</h3><p>No views</p>";
    const rows = views
      .map(function (v) {
        return (
          "<tr><td>" +
          escapeHtml(basename(v.frame_path)) +
          "</td><td>" +
          escapeHtml(fmt(v.max_error_px)) +
          "</td><td>" +
          escapeHtml(fmt(v.rmse_px)) +
          "</td><td>" +
          escapeHtml(fmt(v.mean_error_px)) +
          "</td></tr>"
        );
      })
      .join("");
    return (
      "<h3>" +
      title +
      '</h3><table class="data"><thead><tr><th>Frame</th><th>max px</th><th>rmse px</th><th>mean px</th></tr></thead><tbody>' +
      rows +
      "</tbody></table>"
    );
  }

  function renderReprojection() {
    const rep = state.parsed.reproj;
    if (!rep) {
      $("reprojection-summary").innerHTML = "<p>Not available</p>";
      return;
    }
    const views = rep.views || [];
    $("reprojection-summary").innerHTML =
      tableFromObject(rep, [
        "schema",
        "sensor_id",
        "solver_name",
        "camera_model",
        "image_width",
        "image_height",
        "view_count",
        "observation_count",
        "total_point_count",
        "rmse_px",
        "mean_error_px",
        "median_error_px",
        "max_error_px",
        "min_error_px",
      ]) +
      renderViewTable(
        topViews(views, "max_error_px", 5),
        "Top 5 views by max_error_px"
      ) +
      renderViewTable(topViews(views, "rmse_px", 5), "Top 5 views by rmse_px");
  }

  function renderRaw() {
    const tree = {
      artifacts: state.parsed.artifacts || null,
      result: state.parsed.result || null,
      quality: state.parsed.quality || null,
      reprojection_report: state.parsed.reproj || null,
    };
    $("raw-tree").textContent = JSON.stringify(tree, null, 2);
    $("raw-yaml").textContent = [
      "=== artifacts.yaml ===",
      state.texts.artifacts || "",
      "\n=== result.yaml ===",
      state.texts.result || "",
      "\n=== quality.yaml ===",
      state.texts.quality || "",
      "\n=== reprojection_report.yaml ===",
      state.texts.reproj || "",
    ].join("\n");
  }

  function renderAll() {
    renderBundleSummary();
    renderResult();
    renderQuality();
    renderReprojection();
    renderReprojectionViewsTable();
    renderRaw();
    $("content").classList.remove("hidden");
  }

  function showError(msg) {
    const el = $("error-banner");
    el.textContent = msg;
    el.classList.remove("hidden");
  }

  function clearError() {
    $("error-banner").classList.add("hidden");
    $("error-banner").textContent = "";
  }

  function loadFromTexts(texts) {
    state.texts = texts;
    state.parsed = {};
    state.errors = [];

    const specs = [
      ["artifacts", texts.artifacts, "artifacts.yaml"],
      ["result", texts.result, "result.yaml"],
      ["quality", texts.quality, "quality.yaml"],
      ["reproj", texts.reproj, "reprojection_report.yaml"],
    ];

    specs.forEach(function (spec) {
      const key = spec[0];
      const text = spec[1];
      const label = spec[2];
      if (!text) return;
      const pr = parseYaml(text, label);
      if (pr.ok) {
        state.parsed[key] = pr.value;
      } else {
        state.errors.push(pr.error);
      }
    });

    if (state.errors.length) {
      showError(state.errors.join("; "));
      $("content").classList.add("hidden");
      return false;
    }
    clearError();
    renderAll();
    return true;
  }

  function readFile(file) {
    return new Promise(function (resolve, reject) {
      const reader = new FileReader();
      reader.onload = function () {
        resolve(reader.result);
      };
      reader.onerror = function () {
        reject(new Error("failed to read " + file.name));
      };
      reader.readAsText(file);
    });
  }

  async function fetchText(url) {
    const r = await fetch(url);
    if (!r.ok) throw new Error("HTTP " + r.status + " for " + url);
    return r.text();
  }

  function apiFilesToTexts(files) {
    return {
      artifacts: files["artifacts.yaml"],
      result: files["result.yaml"],
      quality: files["quality.yaml"],
      reproj: files["reprojection_report.yaml"],
    };
  }

  async function loadDirectoryBundle() {
    const dir = ($("input-bundle-dir").value || "").trim();
    if (!dir) {
      showError("Enter a directory path.");
      return;
    }
    $("load-status").textContent = "Loading directory bundle…";
    try {
      const url =
        API_LOAD_BUNDLE + "?dir=" + encodeURIComponent(dir);
      const r = await fetch(url);
      let payload;
      try {
        payload = await r.json();
      } catch (parseErr) {
        throw new Error(
          "Server did not return JSON. Use python3 tools/serve_mscal_viewer.py — " +
            parseErr.message
        );
      }
      if (!payload.ok) {
        let msg = payload.error || "Failed to load bundle";
        if (payload.missing && payload.missing.length) {
          msg += " (missing: " + payload.missing.join(", ") + ")";
        }
        $("load-status").textContent = "";
        showError(msg);
        return;
      }
      const texts = apiFilesToTexts(payload.files || {});
      if (loadFromTexts(texts)) {
        $("load-status").textContent =
          "Loaded directory: " + (payload.directory || dir);
        if (payload.warnings && payload.warnings.length) {
          $("load-status").textContent += " — " + payload.warnings.join("; ");
        }
      }
    } catch (e) {
      $("load-status").textContent = "";
      showError(e.message || String(e));
    }
  }

  async function loadSampleBundle() {
    $("load-status").textContent = "Loading sample…";
    try {
      const texts = {
        artifacts: await fetchText(SAMPLE_BASE + "artifacts.yaml"),
        result: await fetchText(SAMPLE_BASE + "result.yaml"),
        quality: await fetchText(SAMPLE_BASE + "quality.yaml"),
        reproj: await fetchText(SAMPLE_BASE + "reprojection_report.yaml"),
      };
      if (loadFromTexts(texts)) {
        $("load-status").textContent =
          "Loaded sample: examples/artifacts/camera_calibrate_minimal/";
      }
    } catch (e) {
      $("load-status").textContent = "";
      showError(
        "Sample load failed. Serve from repo root: python3 tools/serve_mscal_viewer.py — " +
          e.message
      );
    }
  }

  async function loadFromInputs() {
    const files = {
      result: $("file-result").files[0],
      quality: $("file-quality").files[0],
      reproj: $("file-reproj").files[0],
      artifacts: $("file-artifacts").files[0],
    };
    const texts = {};
    try {
      if (files.result) texts.result = await readFile(files.result);
      if (files.quality) texts.quality = await readFile(files.quality);
      if (files.reproj) texts.reproj = await readFile(files.reproj);
      if (files.artifacts) texts.artifacts = await readFile(files.artifacts);
    } catch (e) {
      showError(e.message);
      return;
    }
    if (!texts.result && !texts.quality && !texts.reproj && !texts.artifacts) {
      showError("Select at least one YAML file.");
      return;
    }
    if (loadFromTexts(texts)) {
      $("load-status").textContent = "Loaded from file picker.";
    }
  }

  $("btn-load-directory").addEventListener("click", loadDirectoryBundle);
  $("btn-load-sample").addEventListener("click", loadSampleBundle);
  $("btn-clear-view-filters").addEventListener("click", clearViewFilters);

  ["filter-frame", "filter-max-error", "filter-rmse"].forEach(function (id) {
    $(id).addEventListener("input", renderReprojectionViewsTable);
  });
  $("filter-pose-failed").addEventListener(
    "change",
    renderReprojectionViewsTable
  );

  ["file-result", "file-quality", "file-reproj", "file-artifacts"].forEach(
    function (id) {
      $(id).addEventListener("change", loadFromInputs);
    }
  );
})();
