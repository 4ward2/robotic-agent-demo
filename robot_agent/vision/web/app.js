(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const img = $("stream");
  const canvas = $("overlay");
  const ctx = canvas.getContext("2d");
  const videoWrap = $("videoWrap");

  let drawMode = false;
  let dragging = false;
  let startPoint = null;
  let currentPoint = null;
  let dpr = window.devicePixelRatio || 1;
  let objectsSignature = "";
  let lastState = null;
  let streamRetry = null;
  let lastFrameSeq = -1;
  let lastFrameChange = Date.now();
  let backendDown = false;

  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  function naturalSize() {
    return {
      w: img.naturalWidth || 1280,
      h: img.naturalHeight || 720,
    };
  }

  function imageRect() {
    const rect = canvas.getBoundingClientRect();
    const { w, h } = naturalSize();
    const scale = Math.min(rect.width / w, rect.height / h);
    const dw = w * scale;
    const dh = h * scale;
    return {
      rect,
      scale,
      ox: (rect.width - dw) / 2,
      oy: (rect.height - dh) / 2,
      dw,
      dh,
    };
  }

  function clientToVideo(ev) {
    const { rect, scale, ox, oy } = imageRect();
    const { w, h } = naturalSize();
    return {
      x: clamp((ev.clientX - rect.left - ox) / scale, 0, w),
      y: clamp((ev.clientY - rect.top - oy) / scale, 0, h),
    };
  }

  function videoToClient(p) {
    const { scale, ox, oy } = imageRect();
    return { x: ox + p.x * scale, y: oy + p.y * scale };
  }

  function resizeCanvas() {
    const rect = videoWrap.getBoundingClientRect();
    dpr = window.devicePixelRatio || 1;
    canvas.width = Math.max(1, Math.round(rect.width * dpr));
    canvas.height = Math.max(1, Math.round(rect.height * dpr));
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    redraw();
  }

  function redraw() {
    const rect = canvas.getBoundingClientRect();
    ctx.clearRect(0, 0, rect.width, rect.height);
    if (!dragging || !startPoint || !currentPoint) return;

    const a = videoToClient(startPoint);
    const b = videoToClient(currentPoint);
    const x = Math.min(a.x, b.x);
    const y = Math.min(a.y, b.y);
    const w = Math.abs(a.x - b.x);
    const h = Math.abs(a.y - b.y);

    ctx.save();
    ctx.fillStyle = "rgba(94, 234, 212, 0.10)";
    ctx.strokeStyle = "#5eead4";
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 4]);
    ctx.fillRect(x, y, w, h);
    ctx.strokeRect(x, y, w, h);
    ctx.restore();
  }

  function setDrawMode(on) {
    drawMode = on;
    canvas.classList.toggle("drawing", on);
    $("drawBtn").classList.toggle("active", on);
    $("drawBtn").textContent = on ? "取消框选" : "框选登记";
    $("drawHint").textContent = on
      ? "在画面里拖一个框，松手即登记。"
      : "点击后，在左侧画面里拖一个尽量贴合物体的框。";
    if (!on) {
      dragging = false;
      startPoint = null;
      currentPoint = null;
      redraw();
    }
    $("videoHint").classList.toggle("hidden", !!lastState?.tracking || on);
  }

  let toastTimer = null;
  function toast(message, isError = false) {
    const el = $("toast");
    el.textContent = message;
    el.classList.toggle("error", isError);
    el.classList.add("show");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove("show"), 2600);
  }

  async function api(url, options = {}) {
    const res = await fetch(url, {
      headers: { "Content-Type": "application/json" },
      ...options,
    });
    if (!res.ok) {
      let detail = `${res.status} ${res.statusText}`;
      try {
        const body = await res.json();
        if (body?.detail) detail = body.detail;
      } catch (_) {
        /* ignore */
      }
      throw new Error(detail);
    }
    return res.json();
  }

  async function enroll(box) {
    const name = $("nameInput").value.trim() || "object";
    try {
      const result = await api("/api/enroll", {
        method: "POST",
        body: JSON.stringify({ name, box }),
      });
      toast(`已记住「${result.object.name}」`);
      setDrawMode(false);
      await refresh();
      if ($("autoTrack").checked) {
        await startTracking(result.object.id);
      }
    } catch (err) {
      toast(`登记失败：${err.message}`, true);
    }
  }

  async function startTracking(id) {
    try {
      const result = await api("/api/track", {
        method: "POST",
        body: JSON.stringify({ object_id: id }),
      });
      applyState(result.state);
      toast("开始跟踪");
    } catch (err) {
      toast(`跟踪失败：${err.message}`, true);
    }
  }

  async function stopTracking() {
    try {
      const result = await api("/api/stop", { method: "POST" });
      applyState(result.state);
      toast("已停止跟踪");
    } catch (err) {
      toast(`停止失败：${err.message}`, true);
    }
  }

  async function redetect() {
    try {
      const result = await api("/api/redetect", { method: "POST" });
      applyState(result.state);
      toast(result.ok ? "已重新锁定" : "仍然没找到，试试重新框选", !result.ok);
    } catch (err) {
      toast(`重新检测失败：${err.message}`, true);
    }
  }

  async function clearMemory() {
    if (!confirm("清空所有物体记忆？")) return;
    try {
      const result = await api("/api/clear", { method: "POST" });
      applyState(result.state);
      toast("已清空");
    } catch (err) {
      toast(`清空失败：${err.message}`, true);
    }
  }

  async function deleteObject(id) {
    if (!confirm("删除这个物体的记忆？")) return;
    try {
      const result = await api(`/api/objects/${id}`, { method: "DELETE" });
      applyState(result.state);
      toast("已删除");
    } catch (err) {
      toast(`删除失败：${err.message}`, true);
    }
  }

  async function snapshot() {
    try {
      const result = await api("/api/snapshot", { method: "POST" });
      const name = result.path.split(/[\\/]/).pop();
      toast(`截图已保存：captures/${name}`);
    } catch (err) {
      toast(`截图失败：${err.message}`, true);
    }
  }

  function statusText(status) {
    return {
      idle: "待机",
      tracking: "跟踪中",
      too_close: "太近",
      lost: "丢失",
      error: "错误",
    }[status] || status || "待机";
  }

  function pct(value) {
    if (value === null || value === undefined) return "—";
    return `${Math.round(Number(value) * 100)}%`;
  }

  function escapeHtml(text) {
    return String(text)
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;")
      .replaceAll("'", "&#039;");
  }

  function timeAgo(epochSeconds) {
    const seconds = Math.max(0, Math.floor(Date.now() / 1000 - epochSeconds));
    if (seconds < 60) return "刚刚";
    if (seconds < 3600) return `${Math.floor(seconds / 60)} 分钟前`;
    if (seconds < 86400) return `${Math.floor(seconds / 3600)} 小时前`;
    return `${Math.floor(seconds / 86400)} 天前`;
  }

  function renderObjects(objects, activeId) {
    const list = $("objectList");
    const signature = JSON.stringify(objects.map((o) => [o.id, o.name, o.negatives]));
    if (signature !== objectsSignature) {
      objectsSignature = signature;
      if (!objects.length) {
        list.innerHTML = '<div class="empty">还没有记忆。框选一个物体开始。</div>';
        return;
      }
      list.innerHTML = objects
        .map(
          (o) => `
          <div class="object-card ${o.id === activeId ? "active" : ""}" data-id="${o.id}">
            <img src="${o.thumb}?t=${Math.floor(o.created)}" alt="">
            <div class="object-info">
              <strong>${escapeHtml(o.name)}</strong>
              <span>${timeAgo(o.created)} · BG ${o.negatives ?? 0}</span>
            </div>
            <div class="object-actions">
              <button class="primary-small track-btn">跟踪</button>
              <button class="text-btn delete-btn">删除</button>
            </div>
          </div>`
        )
        .join("");
    } else {
      list.querySelectorAll(".object-card").forEach((card) => {
        card.classList.toggle("active", card.dataset.id === activeId);
      });
    }
  }

  function applyState(state) {
    lastState = state;

    // If the backend restarted while this tab was open, re-open the MJPEG
    // stream once the REST API comes back.
    if (backendDown) {
      backendDown = false;
      img.src = `/video?t=${Date.now()}`;
    }

    // MJPEG streams do not always fire an error event when the server
    // restarts. Use the server frame counter as a heartbeat and reconnect
    // the <img> if it has been stuck for ~3 s.
    if (typeof state.frame_seq === "number") {
      if (state.frame_seq !== lastFrameSeq) {
        lastFrameSeq = state.frame_seq;
        lastFrameChange = Date.now();
      } else if (Date.now() - lastFrameChange > 3000) {
        lastFrameChange = Date.now();
        img.src = `/video?t=${Date.now()}`;
      }
    }

    const cam = state.camera || {};
    $("camInfo").textContent = cam.width ? `${cam.width}×${cam.height}` : "camera";
    $("fpsInfo").textContent = `${state.fps ?? 0} FPS`;
    if (state.auto_identify !== undefined) {
      $("autoIdentify").checked = !!state.auto_identify;
    }

    const pill = $("statePill");
    pill.className = `pill ${state.status || "idle"}`;
    pill.textContent = statusText(state.status);

    $("errorText").textContent = state.error || "";

    const tracking = state.tracking;
    if (tracking) {
      $("trackState").textContent = `跟踪：${tracking.name}`;
      $("scoreValue").textContent = pct(tracking.score);
      $("scoreBar").style.width = `${Math.round(tracking.score * 100)}%`;
      $("clsScore").textContent = pct(tracking.cls);
      $("patchScore").textContent = pct(tracking.patch);
      $("colorScore").textContent = pct(tracking.color);
      $("geoScore").textContent = tracking.geo_available ? pct(tracking.geo) : "—";
      $("negScore").textContent = tracking.neg !== undefined ? pct(tracking.neg) : "—";
      const trendLabels = { approaching: "靠近", receding: "远离", stable: "稳定" };
      if (tracking.trend) {
        const growth = Number(tracking.area_growth || 0);
        $("trendValue").textContent = `${trendLabels[tracking.trend] || tracking.trend} ${(
          growth * 100
        ).toFixed(1)}%`;
      } else {
        $("trendValue").textContent = "—";
      }
      $("presenceValue").textContent =
        tracking.p_present !== undefined ? pct(tracking.p_present) : "—";
      $("areaValue").textContent = tracking.mask_area
        ? `${(Number(tracking.mask_area) / 1000).toFixed(0)}k px`
        : "—";
      $("stopBtn").disabled = false;
      $("redetectBtn").disabled = false;
      if (state.status === "too_close") {
        $("trackState").textContent = `太近：${tracking.name}`;
        $("trackHint").textContent = "物体太近/占满画面：往后退一点，系统会自动恢复跟踪。";
      } else if (state.status === "lost") {
        $("trackState").textContent = `丢失：${tracking.name}`;
        $("trackHint").textContent = "跟踪丢失，正在自动搜索…也可以点「重新检测」或重新框选。";
      } else {
        $("trackState").textContent = `跟踪：${tracking.name}`;
        $("trackHint").textContent = "移动物体，分数应保持在 0.55 以上。";
      }
    } else {
      $("trackState").textContent = "未跟踪";
      $("scoreValue").textContent = "—";
      $("scoreBar").style.width = "0%";
      $("clsScore").textContent = "—";
      $("patchScore").textContent = "—";
      $("colorScore").textContent = "—";
      $("geoScore").textContent = "—";
      $("negScore").textContent = "—";
      $("trendValue").textContent = "—";
      $("presenceValue").textContent = "—";
      $("areaValue").textContent = "—";
      $("stopBtn").disabled = true;
      $("redetectBtn").disabled = true;
      $("trackHint").textContent = "在右下角物体列表里点「跟踪」开始。";
    }

    renderObjects(state.objects || [], tracking?.id);

    const streamError = $("streamError");
    if (state.error) {
      streamError.textContent = state.error;
      streamError.classList.remove("hidden");
    } else {
      streamError.classList.add("hidden");
    }

    $("videoHint").classList.toggle("hidden", !!tracking || drawMode);
  }

  async function refresh() {
    try {
      const state = await api("/api/state", { method: "GET" });
      applyState(state);
    } catch (err) {
      backendDown = true;
      $("errorText").textContent = "无法连接后端";
    }
  }

  // ------------------------------------------------------------------ events
  $("drawBtn").addEventListener("click", () => setDrawMode(!drawMode));
  $("autoIdentify").addEventListener("change", async (ev) => {
    try {
      const result = await api("/api/auto", {
        method: "POST",
        body: JSON.stringify({ enabled: ev.target.checked }),
      });
      applyState(result.state);
      toast(ev.target.checked ? "已开启自动识别" : "已关闭自动识别");
    } catch (err) {
      toast(`切换失败：${err.message}`, true);
    }
  });
  $("stopBtn").addEventListener("click", stopTracking);
  $("redetectBtn").addEventListener("click", redetect);
  $("clearBtn").addEventListener("click", clearMemory);
  $("snapshotBtn").addEventListener("click", snapshot);

  $("objectList").addEventListener("click", (ev) => {
    const card = ev.target.closest(".object-card");
    if (!card) return;
    const id = card.dataset.id;
    if (ev.target.closest(".track-btn")) startTracking(id);
    if (ev.target.closest(".delete-btn")) deleteObject(id);
  });

  canvas.addEventListener("mousedown", (ev) => {
    if (!drawMode) return;
    ev.preventDefault();
    dragging = true;
    startPoint = clientToVideo(ev);
    currentPoint = startPoint;
    redraw();
  });

  window.addEventListener("mousemove", (ev) => {
    if (!dragging) return;
    currentPoint = clientToVideo(ev);
    redraw();
  });

  window.addEventListener("mouseup", async (ev) => {
    if (!dragging) return;
    dragging = false;
    const a = startPoint;
    const b = clientToVideo(ev);
    startPoint = null;
    currentPoint = null;
    redraw();
    if (!a) return;

    const x0 = Math.min(a.x, b.x);
    const y0 = Math.min(a.y, b.y);
    const x1 = Math.max(a.x, b.x);
    const y1 = Math.max(a.y, b.y);
    if (x1 - x0 < 16 || y1 - y0 < 16) {
      toast("框太小，重新拖一个大一点的框", true);
      return;
    }
    await enroll([x0, y0, x1, y1]);
  });

  window.addEventListener("keydown", (ev) => {
    if (ev.key === "Escape" && drawMode) setDrawMode(false);
  });

  img.addEventListener("load", () => {
    $("streamError").classList.add("hidden");
    resizeCanvas();
  });

  img.addEventListener("error", () => {
    const el = $("streamError");
    el.textContent = "视频流断开，正在重连…";
    el.classList.remove("hidden");
    clearTimeout(streamRetry);
    streamRetry = setTimeout(() => {
      img.src = `/video?t=${Date.now()}`;
    }, 3000);
  });

  window.addEventListener("resize", resizeCanvas);
  if ("ResizeObserver" in window) {
    new ResizeObserver(resizeCanvas).observe(videoWrap);
  }

  resizeCanvas();
  refresh();
  setInterval(refresh, 400);
})();
