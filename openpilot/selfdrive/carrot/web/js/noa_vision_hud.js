/* 웹당근(Carrot Vision) NOA/RO 실시간 HUD & 앰비언트 디밍 오버레이 컨트롤러 */
(function () {
  "use strict";

  const POLL_MS = 250;
  let rootEl = null;
  let titleEl = null;
  let lanesEl = null;
  let chipsEl = null;
  let guideEl = null;
  let guideTagEl = null;
  let statusEl = null;
  let timerId = null;
  let inFlight = false;

  function ensureMounted() {
    if (rootEl && rootEl.isConnected) return true;
    const stage = document.getElementById("carrotStage");
    if (!stage) return false;

    const root = document.createElement("div");
    root.id = "noaVisionHudRoot";
    root.className = "noa-vision-root";
    root.hidden = true;
    root.setAttribute("aria-hidden", "true");
    root.innerHTML =
      '<div class="noa-vision-ambient"></div>' +
      '<div class="noa-vision-top-zone">' +
      '  <div class="noa-vision-hud">' +
      '    <div class="noa-vision-toprow">' +
      '      <span class="noa-vision-dot"></span>' +
      '      <span class="noa-vision-title"></span>' +
      '      <div class="noa-vision-lanes" hidden></div>' +
      '      <span class="noa-vision-chips" style="display:inline-flex;gap:4px;"></span>' +
      '    </div>' +
      '  </div>' +
      '</div>' +
      '<div class="noa-vision-bottom-zone">' +
      '  <div class="noa-vision-guide" hidden>' +
      '    <span class="noa-vision-guide-tag">경로 안내</span>' +
      '    <span class="noa-vision-status"></span>' +
      '  </div>' +
      '</div>';

    stage.appendChild(root);
    rootEl = root;
    titleEl = root.querySelector(".noa-vision-title");
    lanesEl = root.querySelector(".noa-vision-lanes");
    chipsEl = root.querySelector(".noa-vision-chips");
    guideEl = root.querySelector(".noa-vision-guide");
    guideTagEl = root.querySelector(".noa-vision-guide-tag");
    statusEl = root.querySelector(".noa-vision-status");
    return true;
  }

  function isDrivePageVisible() {
    const page = document.getElementById("pageCarrot");
    if (!page || page.hidden) return false;
    return page.style.display !== "none" && page.offsetParent !== null;
  }

  function renderState(data) {
    if (!ensureMounted()) return;
    if (!data || !data.visible) {
      rootEl.hidden = true;
      return;
    }

    const sev = data.severity || "normal";
    rootEl.dataset.severity = sev;
    rootEl.dataset.standby = data.standby ? "1" : "0";
    rootEl.hidden = false;

    // 1) 제목(모드명) 정리: 차로 표시는 별도 미니 차로 스트립으로 시각화
    const rawBadge = String(data.badge_text || "NOA");
    const mainTitle = rawBadge.split("·")[0].trim() || rawBadge;
    titleEl.textContent = mainTitle;

    // 2) 미니 차로 시각화 스트립 ([1] [●2] [3] [4])
    const cur = Number(data.current_lane || 0);
    const tot = Number(data.total_lanes || 0);
    if (cur >= 1 && tot >= 2 && cur <= tot) {
      lanesEl.hidden = false;
      let html = "";
      for (let i = 1; i <= tot; i++) {
        const cls = i === cur ? "noa-vision-lane-cell is-ego" : "noa-vision-lane-cell";
        html += '<span class="' + cls + '">' + i + "</span>";
      }
      lanesEl.innerHTML = html;
    } else {
      lanesEl.hidden = true;
      lanesEl.innerHTML = "";
    }

    // 3) 보조 칩(N16 하이브리드 / 시험주행 / 목표속도)
    let chipsHtml = "";
    if (rawBadge.indexOf("N16") !== -1) {
      chipsHtml += '<span class="noa-vision-chip">N16 하이브리드</span>';
    }
    if (data.dry_run) {
      chipsHtml += '<span class="noa-vision-chip">시험주행</span>';
    }
    const vKph = Number(data.v_target_kph || 0);
    if (!data.standby && vKph >= 1) {
      chipsHtml += '<span class="noa-vision-chip">' + Math.round(vKph) + " km/h</span>";
    }
    chipsEl.innerHTML = chipsHtml;

    // 4) 하단 분리 경로·동작 안내 바
    const stText = String(data.status_text || data.alert_text1 || "");
    const tagMap = {
      normal: data.standby ? "대기" : "주행 안내",
      action: "경로 이동",
      caution: "감속·정지",
      warning: "안전 주의",
    };
    guideTagEl.textContent = tagMap[sev] || "경로 안내";
    statusEl.textContent = stText;
    guideEl.hidden = !stText;
  }

  async function pollOnce() {
    if (inFlight || document.hidden || !isDrivePageVisible()) return;
    inFlight = true;
    try {
      const resp = await fetch("/api/noa_state", { cache: "no-store" });
      if (resp.ok) {
        const data = await resp.json();
        renderState(data);
      }
    } catch (_e) {
      // 네트워크 일시 중단 시 조용히 무시
    } finally {
      inFlight = false;
    }
  }

  function start() {
    if (timerId !== null) return;
    timerId = window.setInterval(pollOnce, POLL_MS);
    pollOnce();
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", start, { once: true });
  } else {
    start();
  }
})();
