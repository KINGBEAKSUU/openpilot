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
  let warnEl = null;
  let warnTitleEl = null;
  let warnSubEl = null;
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
      '<div class="noa-vision-glow-group">' +
      '  <div class="noa-vision-ambient"></div>' +
      '  <div class="noa-vision-turn-bracket" hidden></div>' +
      '</div>' +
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
      '</div>' +
      '<div class="noa-vision-warn-center" hidden>' +
      '  <div class="noa-vision-warn-title"></div>' +
      '  <div class="noa-vision-warn-sub"></div>' +
      '</div>';

    stage.appendChild(root);
    rootEl = root;
    titleEl = root.querySelector(".noa-vision-title");
    lanesEl = root.querySelector(".noa-vision-lanes");
    chipsEl = root.querySelector(".noa-vision-chips");
    guideEl = root.querySelector(".noa-vision-guide");
    guideTagEl = root.querySelector(".noa-vision-guide-tag");
    statusEl = root.querySelector(".noa-vision-status");
    warnEl = root.querySelector(".noa-vision-warn-center");
    warnTitleEl = root.querySelector(".noa-vision-warn-title");
    warnSubEl = root.querySelector(".noa-vision-warn-sub");
    return true;
  }

  function isDrivePageVisible() {
    const page = document.getElementById("pageCarrot");
    if (!page || page.hidden) return false;
    return page.style.display !== "none" && page.offsetParent !== null;
  }

  function isVisionActive() {
    if (!isDrivePageVisible()) return false;
    // "주행 비전 시작" 오버레이가 표시 중이면 아직 당근비전 활성화 전 -> 엠비언트·상태표시줄 숨김
    const startOverlay = document.getElementById("visionStartOverlay");
    if (startOverlay && !startOverlay.hidden) {
      const style = window.getComputedStyle(startOverlay);
      if (style.display !== "none" && style.visibility !== "hidden" && startOverlay.offsetParent !== null) {
        return false;
      }
    }
    return true;
  }

  function renderState(data) {
    if (!ensureMounted()) return;
    if (!isVisionActive() || !data || !data.visible) {
      rootEl.hidden = true;
      return;
    }

    const sev = data.severity || "normal";
    const lcDir = (data.lane_change_dir === "left" || data.lane_change_dir === "right") ? data.lane_change_dir : "none";
    rootEl.dataset.severity = sev;
    rootEl.dataset.standby = data.standby ? "1" : "0";
    rootEl.dataset.lcDir = data.standby ? "none" : lcDir;
    const bracketEl = rootEl.querySelector(".noa-vision-turn-bracket");
    if (bracketEl) {
      bracketEl.hidden = data.standby || lcDir === "none";
    }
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

    // 3) 보조 칩: 속도 중복 제거 -> N16 하이브리드 / 시험주행만 간결히 표시
    let chipsHtml = "";
    if (rawBadge.indexOf("N16") !== -1) {
      chipsHtml += '<span class="noa-vision-chip">N16</span>';
    }
    if (data.dry_run) {
      chipsHtml += '<span class="noa-vision-chip">시험</span>';
    }
    chipsEl.innerHTML = chipsHtml;

    // 4) 위험 차단(warning)은 화면 정중앙 ⚠️ 경고 배너로 분리 표시
    const stText = String(data.status_text || "");
    const a1 = String(data.alert_text1 || "");
    const a2 = String(data.alert_text2 || "");
    if (sev === "warning") {
      warnTitleEl.textContent = "⚠️ " + (a1 || stText || "위험 감지 · 차선변경 차단");
      warnSubEl.textContent = a2 || stText;
      warnEl.hidden = false;
      guideEl.hidden = true;
      return;
    }
    warnEl.hidden = true;

    // 5) 하단 바: 일반 순항·대기 중에는 완전히 숨기고, 실제 경로·감속 안내가 있을 때만 표시
    const isRouteGuide = !data.standby && (sev === "action" || sev === "caution") && !!stText;
    if (isRouteGuide) {
      guideTagEl.textContent = sev === "action" ? "경로 안내" : "감속·대기";
      statusEl.textContent = stText;
      guideEl.hidden = false;
    } else {
      guideEl.hidden = true;
    }
  }

  async function pollOnce() {
    if (inFlight || document.hidden) return;
    if (!isVisionActive()) {
      if (rootEl) rootEl.hidden = true;
      return;
    }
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
