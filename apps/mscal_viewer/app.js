/* mscal artifact viewer — read-only camera + IMU bundles (M5a–M5e). */

(function () {
  "use strict";

  const SAMPLE_CAMERA_BASE = "/examples/artifacts/camera_calibrate_minimal/";
  const SAMPLE_IMU_BASE = "/examples/artifacts/imu_calibrate_minimal/";
  const API_LOAD_CAMERA = "/api/load-camera-calibrate-bundle";
  const API_LOAD_BUNDLE = "/api/load-artifact-bundle";

  const state = {
    texts: {},
    parsed: {},
    errors: [],
    bundleType: "unknown",
    source: "",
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

  const ALLAN_PAGE_SIZE = 25;
  const ALLAN_TAU_COLUMNS = ["tau_s", "tau", "cluster_time_s"];
  const ALLAN_META_COLUMNS = [
    "tau_s",
    "cluster_size_m",
    "effective_sample_count",
  ];
  const ALLAN_AXIS_ADEV = {
    gyro_x: "gyro_x_adev_rad_per_s",
    gyro_y: "gyro_y_adev_rad_per_s",
    gyro_z: "gyro_z_adev_rad_per_s",
    accel_x: "accel_x_adev_m_per_s2",
    accel_y: "accel_y_adev_m_per_s2",
    accel_z: "accel_z_adev_m_per_s2",
  };

  const allanCurveState = {
    page: 0,
    axisFilter: "all",
    columnFilter: "all",
    plotColumn: "",
  };

  let allanCurveListenersBound = false;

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

  function inferBundleType() {
    const result = state.parsed.result;
    const reproj = state.parsed.reproj;
    const texts = state.texts;
    if (result && result.schema === "mscal.imu_noise.v1") {
      return "imu-calibrate";
    }
    if (texts.allan_curve || texts.allan_noise_summary) {
      return "imu-calibrate";
    }
    if (result && result.schema === "mscal.camera_intrinsics.v1") {
      return "camera-calibrate";
    }
    if (state.parsed.quality && state.parsed.quality.calibration_type === "camera_intrinsics") {
      return "camera-calibrate";
    }
    if (reproj && reproj.schema === "mscal.camera_reprojection_report.v1") {
      return "camera-calibrate";
    }
    if (texts.reproj) {
      return "camera-calibrate";
    }
    const named = (state.parsed.artifacts && state.parsed.artifacts.named) || {};
    if (named.allan_curve || named.allan_noise_summary) {
      return "imu-calibrate";
    }
    if (named.reprojection_report) {
      return "camera-calibrate";
    }
    return "unknown";
  }

  function updateSectionVisibility() {
    const t = state.bundleType;
    document.querySelectorAll(".bundle-camera").forEach(function (el) {
      el.classList.toggle("hidden", t !== "camera-calibrate");
    });
    document.querySelectorAll(".bundle-imu").forEach(function (el) {
      el.classList.toggle("hidden", t !== "imu-calibrate");
    });
  }

  function parseCsv(text) {
    if (!text || !text.trim()) {
      return { headers: [], rows: [] };
    }
    const lines = text.trim().split(/\r?\n/).filter(function (ln) {
      return ln.trim().length > 0;
    });
    if (!lines.length) {
      return { headers: [], rows: [] };
    }
    const headers = lines[0].split(",").map(function (c) {
      return c.trim();
    });
    const rows = lines.slice(1).map(function (line) {
      const cells = line.split(",");
      const row = {};
      headers.forEach(function (h, i) {
        row[h] = (cells[i] || "").trim();
      });
      return row;
    });
    return { headers: headers, rows: rows };
  }

  function csvCellDisplay(v) {
    const s = v === null || v === undefined ? "" : String(v);
    if (!s || s.toLowerCase() === "nan") {
      return "n/a";
    }
    return s;
  }

  function renderCsvTable(csv, emptyMsg) {
    if (!csv.headers.length) {
      return "<p>" + escapeHtml(emptyMsg || "No CSV data") + "</p>";
    }
    const head =
      "<thead><tr>" +
      csv.headers
        .map(function (h) {
          return "<th>" + escapeHtml(h) + "</th>";
        })
        .join("") +
      "</tr></thead>";
    const body = csv.rows
      .map(function (row) {
        return (
          "<tr>" +
          csv.headers
            .map(function (h) {
              return "<td>" + escapeHtml(csvCellDisplay(row[h])) + "</td>";
            })
            .join("") +
          "</tr>"
        );
      })
      .join("");
    return (
      '<div class="table-scroll"><table class="data">' +
      head +
      "<tbody>" +
      body +
      "</tbody></table></div>"
    );
  }

  function renderRejections(rej) {
    if (!rej || !rej.length) {
      return "<p class=\"hint\">(none)</p>";
    }
    return (
      "<ul class=\"compact\">" +
      rej
        .map(function (r) {
          if (typeof r === "string") {
            return "<li>" + escapeHtml(r) + "</li>";
          }
          return (
            "<li>" +
            escapeHtml((r.code || "rejection") + ": " + (r.reason || "")) +
            "</li>"
          );
        })
        .join("") +
      "</ul>"
    );
  }

  function renderMetricsTable(metrics) {
    if (!metrics || typeof metrics !== "object") {
      return "<p>Not available</p>";
    }
    const rows = Object.keys(metrics)
      .sort()
      .map(function (k) {
        return (
          "<tr><th>" +
          escapeHtml(k) +
          "</th><td>" +
          escapeHtml(fmt(metrics[k])) +
          "</td></tr>"
        );
      })
      .join("");
    return "<table class=\"data\">" + rows + "</table>";
  }

  function renderAxisNoiseBlock(block, title) {
    if (!block || typeof block !== "object") {
      return "<h3>" + escapeHtml(title) + "</h3><p>Not available</p>";
    }
    const axes = ["x", "y", "z"];
    const coeffKeys = [
      "noise_density",
      "random_walk",
      "bias_instability",
      "bias_instability_tau_s",
      "noise_density_converted",
      "random_walk_converted",
      "bias_instability_converted",
      "random_walk_ok",
      "rate_random_walk_ok",
      "bias_instability_ok",
    ];
    let html = "<h3>" + escapeHtml(title) + "</h3>";
    axes.forEach(function (ax) {
      const fit = block[ax];
      if (!fit) return;
      html += "<h4>axis " + escapeHtml(ax) + "</h4>";
      html += tableFromObject(fit, coeffKeys);
    });
    return html;
  }

  function artifactLoaded(key) {
    if (key === "reprojection_report") {
      return !!state.texts.reproj;
    }
    if (key === "allan_curve") {
      return !!state.texts.allan_curve;
    }
    if (key === "allan_noise_summary") {
      return !!state.texts.allan_noise_summary;
    }
    if (key === "diagnostics") {
      return !!state.texts.diagnostics;
    }
    return !!state.texts[key];
  }

  function renderBundleSummary() {
    const a = state.parsed.artifacts;
    const named = (a && a.named) || {};
    const t = state.bundleType;
    let expected;
    if (t === "imu-calibrate") {
      expected = [
        "result",
        "quality",
        "diagnostics",
        "allan_curve",
        "allan_noise_summary",
      ];
    } else if (t === "camera-calibrate") {
      expected = ["result", "quality", "reprojection_report"];
    } else {
      expected = Object.keys(named).sort();
      if (!expected.length) {
        expected = ["result", "quality"];
      }
    }
    const rows = expected
      .map(function (key) {
        const rel = named[key] || "—";
        return (
          "<tr><th>" +
          escapeHtml(key) +
          "</th><td>" +
          escapeHtml(rel) +
          " " +
          (artifactLoaded(key) ? "✓ loaded" : "— not loaded") +
          "</td></tr>"
        );
      })
      .join("");

    let html =
      "<p><strong>Bundle type:</strong> " + escapeHtml(t) + "</p>";
    if (state.source) {
      html += "<p><strong>Source:</strong> " + escapeHtml(state.source) + "</p>";
    }
    if (t === "unknown") {
      html +=
        '<p class="hint">Unsupported or incomplete bundle. Load a camera-calibrate or imu-calibrate output directory.</p>';
    }
    html += a
      ? tableFromObject(a, ["schema", "run_id", "out_dir"])
      : "<p>artifacts.yaml not loaded</p>";
    html += "<h3>Indexed artifacts</h3><table class=\"data\">" + rows + "</table>";
    if (state.errors.length) {
      html +=
        "<h3>Parse warnings</h3><ul class=\"compact\">" +
        state.errors
          .map(function (e) {
            return "<li>" + escapeHtml(e) + "</li>";
          })
          .join("") +
        "</ul>";
    }
    $("bundle-summary").innerHTML = html;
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

  function renderImuResult() {
    const r = state.parsed.result;
    if (!r) {
      $("imu-result-summary").innerHTML = "<p>Not available</p>";
      return;
    }
    const sensor = r.sensor || {};
    const allan = r.allan || {};
    let html =
      tableFromObject(r, [
        "schema",
        "run_id",
        "input_path",
        "sample_count",
        "sample_rate_hz",
        "duration_s",
      ]) +
      "<h3>Sensor</h3>" +
      tableFromObject(sensor, ["kind", "id"]) +
      "<h3>Allan metadata</h3>" +
      tableFromObject(allan, [
        "method",
        "integrated_signal",
        "mean_dt_t0",
        "max_num_m",
      ]) +
      renderAxisNoiseBlock(r.gyro, "Gyro noise (N/K/B per axis)") +
      renderAxisNoiseBlock(r.accel, "Accel noise (N/K/B per axis)") +
      "<h3>Warnings</h3>" +
      listOrNone(r.warnings);
    $("imu-result-summary").innerHTML = html;
  }

  function renderImuQuality() {
    const q = state.parsed.quality;
    if (!q) {
      $("imu-quality-summary").innerHTML = "<p>Not available</p>";
      return;
    }
    $("imu-quality-summary").innerHTML =
      "<p><strong>Status:</strong> " +
      statusBadge(q.status) +
      " &nbsp; <strong>Profile:</strong> " +
      escapeHtml(q.profile || "—") +
      "</p>" +
      tableFromObject(q, ["schema"]) +
      "<h3>Metrics</h3>" +
      renderMetricsTable(q.metrics) +
      "<h3>Warnings</h3>" +
      listOrNone(q.warnings) +
      "<h3>Rejections</h3>" +
      renderRejections(q.rejections);
  }

  function renderImuDiagnostics() {
    const d = state.parsed.diagnostics;
    if (!d) {
      $("imu-diagnostics-summary").innerHTML = "<p>Not available</p>";
      return;
    }
    const imu = d.imu || {};
    let html =
      tableFromObject(d, ["schema", "run_id", "has_imu", "has_camera"]) +
      "<h3>IMU dataset</h3>" +
      tableFromObject(imu, [
        "input_path",
        "sample_count",
        "duration_s",
        "sample_rate_hz",
        "median_dt_s",
        "max_gap_s",
        "gap_count",
        "timestamp_monotonic",
        "non_monotonic_count",
        "duplicate_timestamp_count",
        "inferred_time_unit",
        "static_segment_count",
      ]);
    const sensor = imu.sensor || {};
    if (sensor.kind || sensor.id) {
      html += "<h3>Sensor</h3>" + tableFromObject(sensor, ["kind", "id"]);
    }
    html +=
      "<h3>Norm stats</h3>" +
      tableFromObject(imu, [
        "gyro_norm_min",
        "gyro_norm_mean",
        "gyro_norm_max",
        "gyro_norm_std",
        "accel_norm_min",
        "accel_norm_mean",
        "accel_norm_max",
        "accel_norm_std",
      ]) +
      "<h3>Warnings</h3>" +
      listOrNone(imu.warnings) +
      "<h3>Rejection reasons</h3>" +
      listOrNone(imu.rejection_reasons);
    if (d.notes && d.notes.length) {
      html += "<h3>Notes</h3>" + listOrNone(d.notes);
    }
    $("imu-diagnostics-summary").innerHTML = html;
  }

  function renderImuAllanSummary() {
    const csv = state.parsed.allan_noise_summary;
    if (!csv || !csv.headers.length) {
      $("imu-allan-summary").innerHTML = "<p>Not available</p>";
      return;
    }
    $("imu-allan-summary").innerHTML =
      "<p><strong>Rows:</strong> " +
      csv.rows.length +
      "</p>" +
      renderCsvTable(csv, "Empty Allan noise summary");
  }

  function parseCsvNumber(text) {
    const s = (text === null || text === undefined ? "" : String(text)).trim();
    if (!s || s.toLowerCase() === "nan" || s.toLowerCase() === "-nan") {
      return null;
    }
    const n = Number(s);
    return Number.isFinite(n) ? n : null;
  }

  function detectTauColumn(headers) {
    for (let i = 0; i < ALLAN_TAU_COLUMNS.length; i++) {
      if (headers.indexOf(ALLAN_TAU_COLUMNS[i]) >= 0) {
        return ALLAN_TAU_COLUMNS[i];
      }
    }
    return null;
  }

  function detectAdevColumns(headers) {
    return headers.filter(function (h) {
      return h.indexOf("adev") >= 0;
    });
  }

  function detectAllanAxes(headers) {
    const axes = [];
    Object.keys(ALLAN_AXIS_ADEV).forEach(function (axis) {
      if (headers.indexOf(ALLAN_AXIS_ADEV[axis]) >= 0) {
        axes.push(axis);
      }
    });
    return axes;
  }

  function computeAllanCurveSummary(csv) {
    const tauCol = detectTauColumn(csv.headers);
    const adevCols = detectAdevColumns(csv.headers);
    let finiteAdev = 0;
    let nanAdev = 0;
    let tauMin = null;
    let tauMax = null;

    csv.rows.forEach(function (row) {
      if (tauCol) {
        const t = parseCsvNumber(row[tauCol]);
        if (t !== null && t > 0) {
          if (tauMin === null || t < tauMin) tauMin = t;
          if (tauMax === null || t > tauMax) tauMax = t;
        }
      }
      adevCols.forEach(function (col) {
        const v = parseCsvNumber(row[col]);
        if (v === null) {
          nanAdev += 1;
        } else if (v > 0) {
          finiteAdev += 1;
        }
      });
    });

    return {
      totalRows: csv.rows.length,
      columnCount: csv.headers.length,
      tauCol: tauCol,
      tauMin: tauMin,
      tauMax: tauMax,
      finiteAdev: finiteAdev,
      nanAdev: nanAdev,
      axes: detectAllanAxes(csv.headers),
      adevCols: adevCols,
    };
  }

  function getAllanTableColumns(csv) {
    const headers = csv.headers;
    const axis = allanCurveState.axisFilter;
    const mode = allanCurveState.columnFilter;

    if (mode === "all") {
      return headers.slice();
    }

    const cols = [];
    const tauCol = detectTauColumn(headers);
    if (tauCol) {
      cols.push(tauCol);
    }
    ALLAN_META_COLUMNS.forEach(function (c) {
      if (c !== tauCol && headers.indexOf(c) >= 0 && cols.indexOf(c) < 0) {
        cols.push(c);
      }
    });
    if (axis === "all") {
      detectAdevColumns(headers).forEach(function (c) {
        if (cols.indexOf(c) < 0) {
          cols.push(c);
        }
      });
    } else {
      const adev = ALLAN_AXIS_ADEV[axis];
      if (adev && headers.indexOf(adev) >= 0) {
        cols.push(adev);
      }
    }
    return cols.length ? cols : headers.slice();
  }

  function syncAllanPlotColumnOptions(csv, summary) {
    const sel = $("allan-plot-column");
    if (!sel) return;
    const prev = allanCurveState.plotColumn;
    const cols = summary.adevCols;
    sel.innerHTML = cols
      .map(function (c) {
        return (
          '<option value="' +
          escapeHtml(c) +
          '">' +
          escapeHtml(c) +
          "</option>"
        );
      })
      .join("");
    if (prev && cols.indexOf(prev) >= 0) {
      sel.value = prev;
    } else if (cols.length) {
      const axis = allanCurveState.axisFilter;
      if (axis !== "all" && ALLAN_AXIS_ADEV[axis]) {
        sel.value = ALLAN_AXIS_ADEV[axis];
      } else {
        sel.value = cols[0];
      }
    }
    allanCurveState.plotColumn = sel.value || "";
  }

  function renderAllanCurveSummaryBlock(summary) {
    const rows = [
      ["total rows", String(summary.totalRows)],
      ["columns", String(summary.columnCount)],
      ["finite ADEV values", String(summary.finiteAdev)],
      ["NaN ADEV values", String(summary.nanAdev)],
      ["tau min", summary.tauMin !== null ? fmt(summary.tauMin) : "n/a"],
      ["tau max", summary.tauMax !== null ? fmt(summary.tauMax) : "n/a"],
      ["tau column", summary.tauCol || "n/a"],
      ["detected axes", summary.axes.length ? summary.axes.join(", ") : "n/a"],
      [
        "columns detected",
        summary.adevCols.length ? summary.adevCols.join(", ") : "n/a",
      ],
    ];
    const body = rows
      .map(function (r) {
        return (
          "<tr><th>" +
          escapeHtml(r[0]) +
          "</th><td>" +
          escapeHtml(r[1]) +
          "</td></tr>"
        );
      })
      .join("");
    return "<table class=\"data\">" + body + "</table>";
  }

  function renderCsvTableSubset(csv, columns, rows, emptyMsg) {
    if (!columns.length) {
      return "<p>" + escapeHtml(emptyMsg || "No columns") + "</p>";
    }
    const head =
      "<thead><tr>" +
      columns
        .map(function (h) {
          return "<th>" + escapeHtml(h) + "</th>";
        })
        .join("") +
      "</tr></thead>";
    const body = rows
      .map(function (row) {
        return (
          "<tr>" +
          columns
            .map(function (h) {
              return "<td>" + escapeHtml(csvCellDisplay(row[h])) + "</td>";
            })
            .join("") +
          "</tr>"
        );
      })
      .join("");
    return (
      '<div class="table-scroll"><table class="data">' +
      head +
      "<tbody>" +
      (body || "<tr><td colspan=\"" + columns.length + "\">(empty)</td></tr>") +
      "</tbody></table></div>"
    );
  }

  function renderAllanLogLogPlot(csv, column) {
    const tauCol = detectTauColumn(csv.headers);
    if (!tauCol || !column) {
      return "<p class=\"hint\">Select a tau column and ADEV column to plot.</p>";
    }
    const points = [];
    csv.rows.forEach(function (row) {
      const tau = parseCsvNumber(row[tauCol]);
      const adev = parseCsvNumber(row[column]);
      if (tau !== null && tau > 0 && adev !== null && adev > 0) {
        points.push({ tau: tau, adev: adev });
      }
    });
    if (points.length < 2) {
      return (
        "<p class=\"hint\">Not enough finite points for log-log plot " +
        "(need at least 2).</p>"
      );
    }

    const logTau = points.map(function (p) {
      return Math.log10(p.tau);
    });
    const logAdev = points.map(function (p) {
      return Math.log10(p.adev);
    });
    let minLt = Math.min.apply(null, logTau);
    let maxLt = Math.max.apply(null, logTau);
    let minLa = Math.min.apply(null, logAdev);
    let maxLa = Math.max.apply(null, logAdev);
    const pad = 0.08;
    const rangeLt = maxLt - minLt || 1;
    const rangeLa = maxLa - minLa || 1;
    minLt -= rangeLt * pad;
    maxLt += rangeLt * pad;
    minLa -= rangeLa * pad;
    maxLa += rangeLa * pad;

    const W = 480;
    const H = 300;
    const ml = 52;
    const mr = 16;
    const mt = 16;
    const mb = 44;
    const pw = W - ml - mr;
    const ph = H - mt - mb;

    function xMap(lt) {
      return ml + ((lt - minLt) / (maxLt - minLt)) * pw;
    }
    function yMap(la) {
      return mt + ph - ((la - minLa) / (maxLa - minLa)) * ph;
    }

    const poly = points
      .map(function (p, i) {
        return (
          (i === 0 ? "M" : "L") +
          xMap(Math.log10(p.tau)).toFixed(2) +
          " " +
          yMap(Math.log10(p.adev)).toFixed(2)
        );
      })
      .join(" ");

    return (
      '<svg viewBox="0 0 ' +
      W +
      " " +
      H +
      '" width="' +
      W +
      '" height="' +
      H +
      '" role="img" aria-label="Allan deviation log-log plot">' +
      '<rect x="' +
      ml +
      '" y="' +
      mt +
      '" width="' +
      pw +
      '" height="' +
      ph +
      '" fill="#fff" stroke="#d8dce3"/>' +
      '<path fill="none" stroke="#2b6cb0" stroke-width="2" d="' +
      poly +
      '"/>' +
      '<text x="' +
      (ml + pw / 2) +
      '" y="' +
      (H - 10) +
      '" text-anchor="middle" font-size="12" fill="#5c6370">tau (' +
      escapeHtml(tauCol) +
      ", log10)</text>" +
      '<text x="14" y="' +
      (mt + ph / 2) +
      '" text-anchor="middle" font-size="12" fill="#5c6370" transform="rotate(-90 14 ' +
      (mt + ph / 2) +
      ')">Allan deviation (log10)</text>' +
      '<text x="' +
      ml +
      '" y="' +
      (mt - 4) +
      '" font-size="10" fill="#5c6370">' +
      escapeHtml(column) +
      "</text>" +
      "</svg>"
    );
  }

  function renderImuAllanCurve() {
    const csv = state.parsed.allan_curve;
    const summaryEl = $("imu-allan-curve-summary");
    const tableEl = $("imu-allan-curve-table");
    const plotEl = $("imu-allan-curve-plot");
    const pageEl = $("imu-allan-curve-page-status");

    if (!csv || !csv.headers.length) {
      if (summaryEl) summaryEl.innerHTML = "";
      if (tableEl) {
        tableEl.innerHTML =
          "<p class=\"hint\">No Allan curve data available</p>";
      }
      if (plotEl) plotEl.innerHTML = "";
      if (pageEl) pageEl.textContent = "";
      return;
    }

    const summary = computeAllanCurveSummary(csv);
    syncAllanPlotColumnOptions(csv, summary);

    if (summaryEl) {
      summaryEl.innerHTML = renderAllanCurveSummaryBlock(summary);
    }

    const columns = getAllanTableColumns(csv);
    const totalRows = csv.rows.length;
    const pageSize = ALLAN_PAGE_SIZE;
    const totalPages = Math.max(1, Math.ceil(totalRows / pageSize));
    if (allanCurveState.page >= totalPages) {
      allanCurveState.page = totalPages - 1;
    }
    if (allanCurveState.page < 0) {
      allanCurveState.page = 0;
    }
    const start = allanCurveState.page * pageSize;
    const pageRows = csv.rows.slice(start, start + pageSize);

    if (pageEl) {
      pageEl.textContent =
        "Page " +
        (allanCurveState.page + 1) +
        " / " +
        totalPages +
        " — rows " +
        (totalRows ? start + 1 : 0) +
        "–" +
        Math.min(start + pageRows.length, totalRows) +
        " of " +
        totalRows;
    }

    if (tableEl) {
      tableEl.innerHTML =
        totalRows === 0
          ? "<p class=\"hint\">No Allan curve rows in CSV</p>"
          : renderCsvTableSubset(csv, columns, pageRows, "Empty page");
    }

    if (plotEl) {
      plotEl.innerHTML = renderAllanLogLogPlot(
        csv,
        allanCurveState.plotColumn
      );
    }

    bindAllanCurveListeners();
  }

  function bindAllanCurveListeners() {
    if (allanCurveListenersBound) return;
    allanCurveListenersBound = true;

    const axisSel = $("allan-axis-filter");
    const colSel = $("allan-column-filter");
    const plotSel = $("allan-plot-column");
    const prevBtn = $("allan-page-prev");
    const nextBtn = $("allan-page-next");

    if (axisSel) {
      axisSel.addEventListener("change", function () {
        allanCurveState.axisFilter = axisSel.value;
        allanCurveState.page = 0;
        renderImuAllanCurve();
      });
    }
    if (colSel) {
      colSel.addEventListener("change", function () {
        allanCurveState.columnFilter = colSel.value;
        allanCurveState.page = 0;
        renderImuAllanCurve();
      });
    }
    if (plotSel) {
      plotSel.addEventListener("change", function () {
        allanCurveState.plotColumn = plotSel.value;
        const plotEl = $("imu-allan-curve-plot");
        const csv = state.parsed.allan_curve;
        if (plotEl && csv) {
          plotEl.innerHTML = renderAllanLogLogPlot(
            csv,
            allanCurveState.plotColumn
          );
        }
      });
    }
    if (prevBtn) {
      prevBtn.addEventListener("click", function () {
        if (allanCurveState.page > 0) {
          allanCurveState.page -= 1;
          renderImuAllanCurve();
        }
      });
    }
    if (nextBtn) {
      nextBtn.addEventListener("click", function () {
        const csv = state.parsed.allan_curve;
        if (!csv) return;
        const totalPages = Math.max(
          1,
          Math.ceil(csv.rows.length / ALLAN_PAGE_SIZE)
        );
        if (allanCurveState.page < totalPages - 1) {
          allanCurveState.page += 1;
          renderImuAllanCurve();
        }
      });
    }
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
      bundle_type: state.bundleType,
      artifacts: state.parsed.artifacts || null,
      result: state.parsed.result || null,
      quality: state.parsed.quality || null,
      reprojection_report: state.parsed.reproj || null,
      diagnostics: state.parsed.diagnostics || null,
      allan_noise_summary_rows:
        (state.parsed.allan_noise_summary &&
          state.parsed.allan_noise_summary.rows) ||
        null,
      allan_curve_row_count:
        (state.parsed.allan_curve && state.parsed.allan_curve.rows.length) ||
        0,
    };
    $("raw-tree").textContent = JSON.stringify(tree, null, 2);
    const parts = [];
    function add(name, text) {
      if (text) parts.push("=== " + name + " ===\n" + text);
    }
    add("artifacts.yaml", state.texts.artifacts);
    add("result.yaml", state.texts.result);
    add("quality.yaml", state.texts.quality);
    add("reprojection_report.yaml", state.texts.reproj);
    add("diagnostics.yaml", state.texts.diagnostics);
    add("allan_curve.csv", state.texts.allan_curve);
    add("allan_noise_summary.csv", state.texts.allan_noise_summary);
    $("raw-yaml").textContent = parts.join("\n\n");
  }

  function renderAll() {
    state.bundleType = inferBundleType();
    updateSectionVisibility();
    renderBundleSummary();
    if (state.bundleType === "camera-calibrate") {
      renderResult();
      renderQuality();
      renderReprojection();
      renderReprojectionViewsTable();
    } else if (state.bundleType === "imu-calibrate") {
      renderImuResult();
      renderImuQuality();
      renderImuDiagnostics();
      renderImuAllanSummary();
      renderImuAllanCurve();
    }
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

  function loadFromTexts(texts, meta) {
    state.texts = texts || {};
    state.parsed = {};
    state.errors = [];
    state.source = (meta && meta.source) || "";
    if (meta && meta.bundleType) {
      state.bundleType = meta.bundleType;
    }

    const yamlSpecs = [
      ["artifacts", texts.artifacts, "artifacts.yaml"],
      ["result", texts.result, "result.yaml"],
      ["quality", texts.quality, "quality.yaml"],
      ["reproj", texts.reproj, "reprojection_report.yaml"],
      ["diagnostics", texts.diagnostics, "diagnostics.yaml"],
    ];

    yamlSpecs.forEach(function (spec) {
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

    if (texts.allan_noise_summary) {
      state.parsed.allan_noise_summary = parseCsv(texts.allan_noise_summary);
    }
    if (texts.allan_curve) {
      state.parsed.allan_curve = parseCsv(texts.allan_curve);
      allanCurveState.page = 0;
      allanCurveState.axisFilter = "all";
      allanCurveState.columnFilter = "all";
      allanCurveState.plotColumn = "";
    }

    if (!meta || !meta.bundleType) {
      state.bundleType = inferBundleType();
    }

    const hasPayload =
      texts.artifacts ||
      texts.result ||
      texts.quality ||
      texts.reproj ||
      texts.diagnostics ||
      texts.allan_curve ||
      texts.allan_noise_summary;
    if (!hasPayload) {
      showError("No artifact files loaded.");
      $("content").classList.add("hidden");
      return false;
    }

    if (state.bundleType === "unknown") {
      showError(
        "Unsupported bundle type. Expected camera-calibrate or imu-calibrate outputs."
      );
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
      diagnostics: files["diagnostics.yaml"],
      allan_curve: files["allan_curve.csv"],
      allan_noise_summary: files["allan_noise_summary.csv"],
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
      if (
        loadFromTexts(texts, {
          bundleType: payload.bundle_type,
          source: payload.directory || dir,
        })
      ) {
        $("load-status").textContent =
          "Loaded " +
          (payload.bundle_type || "bundle") +
          ": " +
          (payload.directory || dir);
        if (payload.warnings && payload.warnings.length) {
          $("load-status").textContent += " — " + payload.warnings.join("; ");
        }
      }
    } catch (e) {
      $("load-status").textContent = "";
      showError(e.message || String(e));
    }
  }

  async function loadCameraSampleBundle() {
    $("load-status").textContent = "Loading camera sample…";
    try {
      const texts = {
        artifacts: await fetchText(SAMPLE_CAMERA_BASE + "artifacts.yaml"),
        result: await fetchText(SAMPLE_CAMERA_BASE + "result.yaml"),
        quality: await fetchText(SAMPLE_CAMERA_BASE + "quality.yaml"),
        reproj: await fetchText(SAMPLE_CAMERA_BASE + "reprojection_report.yaml"),
      };
      if (
        loadFromTexts(texts, {
          bundleType: "camera-calibrate",
          source: "examples/artifacts/camera_calibrate_minimal/",
        })
      ) {
        $("load-status").textContent =
          "Loaded camera sample: examples/artifacts/camera_calibrate_minimal/";
      }
    } catch (e) {
      $("load-status").textContent = "";
      showError(
        "Camera sample load failed. Serve from repo root: python3 tools/serve_mscal_viewer.py — " +
          e.message
      );
    }
  }

  async function loadImuSampleBundle() {
    $("load-status").textContent = "Loading IMU sample…";
    try {
      const texts = {
        artifacts: await fetchText(SAMPLE_IMU_BASE + "artifacts.yaml"),
        result: await fetchText(SAMPLE_IMU_BASE + "result.yaml"),
        quality: await fetchText(SAMPLE_IMU_BASE + "quality.yaml"),
        diagnostics: await fetchText(SAMPLE_IMU_BASE + "diagnostics.yaml"),
        allan_curve: await fetchText(SAMPLE_IMU_BASE + "allan_curve.csv"),
        allan_noise_summary: await fetchText(
          SAMPLE_IMU_BASE + "allan_noise_summary.csv"
        ),
      };
      if (
        loadFromTexts(texts, {
          bundleType: "imu-calibrate",
          source: "examples/artifacts/imu_calibrate_minimal/",
        })
      ) {
        $("load-status").textContent =
          "Loaded IMU sample: examples/artifacts/imu_calibrate_minimal/";
      }
    } catch (e) {
      $("load-status").textContent = "";
      showError(
        "IMU sample load failed. Serve from repo root: python3 tools/serve_mscal_viewer.py — " +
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
    if (loadFromTexts(texts, { source: "file picker" })) {
      $("load-status").textContent = "Loaded from file picker.";
    }
  }

  $("btn-load-directory").addEventListener("click", loadDirectoryBundle);
  $("btn-load-sample-camera").addEventListener("click", loadCameraSampleBundle);
  $("btn-load-sample-imu").addEventListener("click", loadImuSampleBundle);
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
