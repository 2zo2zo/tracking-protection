// 위쪽 표시줄과 자세한 정보. 모르는 값은 "--"
import { drawMap } from "./draw.js";

export const MODE = { STOP: "STOP", MANUAL: "모드 1", AUTO: "모드 2" };
const WORK = { MANUAL: "작업자 추종", AUTO: "라인 방호" };
const RISK = ["차량 없음", "차량 주의", "차량 경고", "차량 위험"];
const CUTIN = { IDLE: "대기", CUTIN: "끼어드는 중", GUARD: "옆에서 막는 중", SEARCH: "작업자 찾는 중", RETURN: "차선 복귀 중", BACK: "물러나는 중", LINE: "라인 따라 후진 중" };
const AUTO = { DRIVE: "주행", ALIGN_YAW: "방향 맞춤", ALIGN_LAT: "간격 맞춤", AVOID: "라바콘 비킴", PASS: "라바콘 지나감", HOLD: "정지 (차선 못 찾음 등)", YIELD: "방호에 양보", RETURN: "라인으로 복귀" };
const GUARD = { "": "방호 안 함", worker_beside: "작업자 옆에서 막는 중", advance_until_right_sensor: "작업자 옆으로 가는 중", worker_temporarily_unseen: "작업자가 잠깐 안 보임",
  worker_lost: "작업자를 놓침", no_lane: "차선 못 찾음", no_person_data: "사람 검출 없음", resume_line_tracking: "라인추종으로 복귀", right_5cm: "오른쪽 5 cm 이내",
  physical_guard_not_verified: "실측값이 비어 정지", rear_coordinate_unverified: "후방 실측값이 비어 정지", waiting_for_right_sensor: "초음파 기다림", latched_stop: "안전 정지 (모드를 다시 켜야 함)" };
const FOLLOW = { "NO TARGET": "대상 없음", "NO LANE": "차선 못 찾음", STALE: "값이 오래됨", RANGE: "거리 범위 밖", HOLD: "간격 유지", "": "--" };
const LED = { OFF: "꺼짐", RED: "빨강", YELLOW: "노랑" };

const $ = (s) => document.querySelector(s);
const num = (v, digits = 2, unit = "") => v === null || v === undefined ? "--" : `${v.toFixed(digits)}${unit}`;
const word = (map, v) => v === null || v === undefined ? "--" : map[v] ?? v;
export function setText(el, text) { if (el.textContent !== text) el.textContent = text; }

const mainOn = (s) => Boolean(s && (s.control.linked ? s.control.main : s.mode !== null));
let trackerLost = -9;                               // 추적이 끊긴 것을 마지막으로 본 때. 끊겼다 이어졌다 할 때 깜빡이지 않게 1초는 보인다

export function showTop(s, mode, was) {
  const net = $("#net"), c = s?.control, main = mainOn(s), now = performance.now() / 1000;
  setText(net, !s ? (was ? "연결 끊김" : "연결 중") : !main ? "main 끊김" : c.linked ? "연결됨" : "보기만 됨");
  net.className = `chip ${main ? "ok" : "bad"}`;
  const m = $("#mode");
  setText(m, !mode ? "모드 --" : WORK[mode] ? `${MODE[mode]} ${WORK[mode]}` : "정지 (STOP)");
  m.classList.toggle("run", mode === "MANUAL" || mode === "AUTO");
  const risk = $("#risk"), r = s?.risk;
  setText(risk.firstElementChild, !r ? "차량 경고 끊김" : r.level === 0 ? RISK[0] : `${RISK[Math.min(3, r.level)]} ${num(r.ttc, 1, "초")} ${num(r.distance, 2, " m")}`);
  risk.className = `chip risk ${r ? `l${Math.min(3, r.level)}` : "lost"}`;
  if (main && s.tracker === false) trackerLost = now;
  $("#tracker").hidden = !main || now - trackerLost > 1;      // main도 끊겼으면 "main 끊김"만
}

function table(box, head, rows, empty) {
  if (!rows?.length) return void (box.dataset.k !== empty && (box.replaceChildren(Object.assign(document.createElement("p"), { className: "note", textContent: empty })), box.dataset.k = empty));
  const key = JSON.stringify(rows);
  if (box.dataset.k === key) return;
  box.dataset.k = key;
  const t = document.createElement("table"), h = t.createTHead().insertRow();
  for (const x of head) h.append(Object.assign(document.createElement("th"), { textContent: x }));
  const body = t.createTBody();
  for (const { cells, off } of rows) {
    const tr = body.insertRow();
    if (off) tr.className = "off";
    for (const x of cells) tr.insertCell().textContent = x;
  }
  box.replaceChildren(t);
}

export function showInfo(s, hello) {
  const noTracks = !s ? "연결 끊김" : !mainOn(s) ? "main 끊김" : s.tracker === false ? "작업자 추적 끊김" : "--";
  setText($("#mapnote"), drawMap($("#map"), s, hello, noTracks));
  table($("#workers"), ["번호", "라인까지", "도달", ""], s?.tracks?.map((w) => ({
    cells: [`#${w.id}`, num(w.dist_to_line, 2, " m"), w.time_to_line === 0 ? "넘음" : num(w.time_to_line, 1, "초"), w.visible === false ? "예측" : w.visible ? "보임" : "--"] })),
  s?.tracks ? "추적 중인 작업자 없음" : noTracks);
  const st = s?.status, w = s?.wheels;
  const rows = [
    ["전방 각도 보정", st ? word({ true: "끝남", false: "보정 중" }, st.ready) : "--"],
    ["모드 1 추종", word(FOLLOW, st?.follow)], ["모드 1 끼어들기", word(CUTIN, st?.cutin)],
    ["모드 2 라인추종", st ? `${word(AUTO, st.auto)}, ${word({ 1: "앞으로", "-1": "뒤로" }, st.direction)}` : "--"], ["모드 2 방호", word(GUARD, st?.guard)],
    ["우측 초음파", num(s?.side, 2, " m")],
    ["바퀴 (좌앞 좌뒤 우앞 우뒤)", w ? [w.fl, w.rl, w.fr, w.rr].map((v) => num(v, 0)).join("  ") : "--"],
    ["LED / 부저", st ? `${word(LED, st.led)} / ${word({ true: "울림", false: "꺼짐" }, st.beep)}` : "--"],
    ["카메라·AI 오류", st ? [["전방", st.front_error], ["후방", st.rear_error], ["AI", st.ai_error]].filter(([, e]) => e).map(([n, e]) => `${n}: ${e}`).join(", ") || "없음" : "--"],
  ];
  const dl = $("#robot"), key = JSON.stringify(rows);
  if (dl.dataset.k !== key) {
    dl.dataset.k = key;
    dl.replaceChildren(...rows.flatMap(([a, b]) => [Object.assign(document.createElement("dt"), { textContent: a }), Object.assign(document.createElement("dd"), { textContent: b })]));
  }
  table($("#topics"), ["토픽", "초당", "상태"], s?.topics.map((t) => t.topic === "perception.cones" && !t.ok ? { cells: ["라바콘", "", "모드 2에서 main이 직접 처리"] } : ({      // 안 오는 것이 정상
    off: !t.ok, cells: [t.name, t.hz.toFixed(1), t.ok ? "정상" : t.age === null ? "안 옴" : `끊김 ${t.age.toFixed(0)}초`] })), "서버 연결 끊김");
}
