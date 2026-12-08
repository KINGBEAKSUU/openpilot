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
    // 상단(시계 줄 바로 아래): 경로·감속 안내 바 / 하단 정중앙(속도계·TPMS 사이): 모드 + 차로판
    root.innerHTML =
      '<div class="noa-vision-glow-group">' +
      '  <div class="noa-vision-ambient"></div>' +
      '  <div class="noa-vision-turn-bracket" hidden></div>' +
      '</div>' +
      '<div class="noa-vision-top-zone">' +
      '  <div class="noa-vision-guide" hidden>' +
      '    <span class="noa-vision-guide-tag">경로 안내</span>' +
      '    <span class="noa-vision-status"></span>' +
      '  </div>' +
      '</div>' +
      '<div class="noa-vision-bottom-zone">' +
      '  <div class="noa-vision-hud">' +
      '    <div class="noa-vision-toprow">' +
      '      <span class="noa-vision-dot"></span>' +
      '      <span class="noa-vision-title"></span>' +
      '      <div class="noa-vision-lanes" hidden></div>' +
      '      <span class="noa-vision-chips" style="display:inline-flex;gap:4px;"></span>' +
      '    </div>' +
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

  function buildLaneArrowSvg(turnCode) {
    const code = Number(turnCode || 0);
    if (!Number.isFinite(code) || code <= 0 || code > 0x3f) {
      return '<svg class="noa-navi-arrow" viewBox="0 0 24 24" aria-hidden="true"><line x1="7" y1="12" x2="17" y2="12"/></svg>';
    }
    let parts = "";
    // TMAP RGData_laneInfo 비트마스크 (캡처 스타일: 굵은 몸통 + 채워진 삼각 화살촉)
    if (code & 0x01) {
      // 유턴
      parts += '<path d="M16.5 20V8.5a4.2 4.2 0 0 0-8.4 0v5.3"/><polygon points="4.3,12.5 8.1,18.2 11.9,12.5"/>';
    }
    if (code & 0x02) {
      // 좌회전
      parts += '<path d="M14.5 20v-7.5a2 2 0 0 0-2-2H8.2"/><polygon points="9.2,6.8 3.2,10.5 9.2,14.2"/>';
    }
    if (code & 0x04) {
      // 좌측방면
      parts += '<path d="M13.5 20v-6.5L8.2 8.2"/><polygon points="5.2,11.6 4.8,4.8 11.6,5.2"/>';
    }
    if (code & 0x08) {
      // 직진
      parts += '<line x1="12" y1="20" x2="12" y2="8.6"/><polygon points="7.5,9.6 12,3.4 16.5,9.6"/>';
    }
    if (code & 0x10) {
      // 우측방면
      parts += '<path d="M10.5 20v-6.5l5.3-5.3"/><polygon points="12.4,5.2 19.2,4.8 18.8,11.6"/>';
    }
    if (code & 0x20) {
      // 우회전
      parts += '<path d="M9.5 20v-7.5a2 2 0 0 1 2-2h4.3"/><polygon points="14.8,6.8 20.8,10.5 14.8,14.2"/>';
    }
    return '<svg class="noa-navi-arrow" viewBox="0 0 24 24" aria-hidden="true">' + parts + "</svg>";
  }

  function renderLaneStrip(data, lcDir) {
    const cur = Number(data.current_lane || 0);
    const tot = Number(data.total_lanes || 0);
    const naviLane = data.navi_lane;
    const targetIdx = (!data.standby && cur >= 1 && lcDir === "left")
      ? (cur - 1)
      : ((!data.standby && cur >= 1 && lcDir === "right") ? (cur + 1) : 0);

    // 1) 당근네비 차로·화살표 정보가 활성일 때: 네비 화살표 + 권장/가능 색상 그대로 표시 + 내 주행 차로(▲) 강조
    if (naviLane && naviLane.visible && Number(naviLane.count || 0) >= 1) {
      const count = Math.min(8, Math.max(1, Math.round(Number(naviLane.count))));
      const turnInfo = Array.isArray(naviLane.turn_info) ? naviLane.turn_info : [];
      const availInfo = Array.isArray(naviLane.available) ? naviLane.available : [];
      const etcInfo = Array.isArray(naviLane.etc_info) ? naviLane.etc_info : [];
      const egoLane = (cur >= 1 && cur <= count) ? cur : 0;

      lanesEl.hidden = false;
      lanesEl.classList.add("is-navi");
      let html = "";
      for (let i = 0; i < count; i++) {
        const laneNum = i + 1;
        const turnCode = i < turnInfo.length ? Number(turnInfo[i]) : 0;
        const availVal = i < availInfo.length ? Number(availInfo[i]) : 0;
        const etcVal = i < etcInfo.length ? Number(etcInfo[i]) : 0;
        const hasTurn = turnCode > 0 && turnCode <= 0x3f;
        const isAvail = hasTurn
          ? (availVal > 0 && availVal <= 0x3f && (availVal & ~turnCode) === 0)
          : (availVal > 0);
        const isRec = isAvail && etcVal >= 0 && etcVal <= 0xff && (etcVal & 0x80) !== 0;

        let cls = "noa-navi-cell " + (isRec ? "is-navi-rec" : (isAvail ? "is-navi-avail" : "is-navi-off"));
        if (laneNum === egoLane) cls += " is-ego";
        if (egoLane >= 1 && laneNum === targetIdx) cls += " is-lc-target";

        html += '<span class="' + cls + '">' + buildLaneArrowSvg(turnCode) + "</span>";
      }
      html += '<span class="noa-navi-lane-ratio">' + (egoLane > 0 ? egoLane : "-") + "/" + count + "</span>";
      lanesEl.innerHTML = html;
      return;
    }

    // 2) 당근네비 차로 정보가 없는 구간: 센서 기반 미니 차로 스트립 폴백 ([1] [●2] [3] [4])
    lanesEl.classList.remove("is-navi");
    if (cur >= 1 && tot >= 2 && cur <= tot) {
      lanesEl.hidden = false;
      let html = "";
      for (let i = 1; i <= tot; i++) {
        let cls = "noa-vision-lane-cell";
        if (i === cur) cls += " is-ego";
        if (i === targetIdx) cls += " is-lc-target";
        html += '<span class="' + cls + '">' + i + "</span>";
      }
      lanesEl.innerHTML = html;
    } else {
      lanesEl.hidden = true;
      lanesEl.innerHTML = "";
    }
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

    // 1) 제목(모드명) 정리: '고속도로/시내·국도' 접두어 없이 NOA / NOD로 간결히 표시
    const rawBadge = String(data.badge_text || "NOA");
    const mainTitle = (rawBadge.split("·")[0].trim() || rawBadge)
      .replace(/^(고속도로|시내·국도|시내)\s+/, "");
    titleEl.textContent = mainTitle;

    // 2) 당근네비 화살표 + 내 차로 강조 스트립 (미수신 시 센서 미니 스트립 폴백)
    renderLaneStrip(data, lcDir);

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
