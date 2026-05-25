/* mscal artifact viewer — read-only camera-calibrate bundle (M5a). */

(function () {
  "use strict";

  const SAMPLE_BASE = "/examples/artifacts/camera_calibrate_minimal/";
  const API_LOAD_BUNDLE = "/api/load-camera-calibrate-bundle";

  const state = {
    texts: {},
    parsed: {},
    errors: [],
  };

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

  ["file-result", "file-quality", "file-reproj", "file-artifacts"].forEach(
    function (id) {
      $(id).addEventListener("change", loadFromInputs);
    }
  );
})();
