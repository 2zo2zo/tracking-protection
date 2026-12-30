// 화면 전체의 흐름: 연결, 버튼, 알림. 그리기는 draw.js, 글자 표시는 panel.js
import { Camera } from "./draw.js";
import { MODE, setText, showInfo, showTop } from "./panel.js";

const $ = (s) => document.querySelector(s), $$ = (s) => [...document.querySelectorAll(s)];
const clock = () => performance.now() / 1000;       // 이 브라우저 안에서 경과 시간을 재는 데만 쓴다
const STATE_LOST = 1.0, RECONNECT = 2.5, STOP_RETRY = 10;
let hello = null, state = null, stateAt = -99;
let stopWait = null;                                // 아직 서버가 받았다고 답하지 않은 STOP {at}
let estopWait = null;                               // 아직 서버가 받았다고 답하지 않은 긴급 정지 {at}
let note = null;                                    // 버튼 옆에 잠깐 보이는 말 {text, bad, until}
let token = sessionStorage.getItem("token");

// ---- 연결 ----
class Socket {
  constructor(path, onMessage, onOpen) {
    Object.assign(this, { path, onMessage, onOpen });
    this.open();
  }
  open() {
    clearTimeout(this.timer);
    this.at = clock();
    const ws = this.ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}${this.path}`);
    ws.binaryType = "arraybuffer";
    ws.onopen = () => ws === this.ws && this.onOpen();
    ws.onmessage = (e) => { if (ws === this.ws) { this.at = clock(); this.onMessage(e.data); } };
    ws.onclose = () => { if (ws === this.ws) this.timer = setTimeout(() => this.open(), 700); };
  }
  restart() {                                       // 끊긴 줄 모르고 남아 있는 연결을 버리고 새로 연결
    const old = this.ws;
    this.ws = null;
    old.close();
    this.open();
  }
  get ready() { return this.ws?.readyState === WebSocket.OPEN; }
  send(data) {
    if (!this.ready) return false;
    this.ws.send(JSON.stringify(data));
    return true;
  }
}

const control = new Socket("/ws", (text) => {
  const m = JSON.parse(text);
  if (m.type === "state") {
    control.send({ type: "ack", n: m.n });
    [state, stateAt] = [m, clock()];
    render();
  } else if (m.type === "hello") {
    if (hello && hello.version !== m.version) return location.reload();     // 웹이 바뀌었는데 옛 화면이 열려 있음
    hello = m;
    document.documentElement.style.setProperty("--hold", `${m.hold}s`);
    for (const c of Object.values(cams)) c.ref = m.cameras[c.name].bbox;
  } else if (m.type === "reply") replied(m);
}, () => {
  if (token) control.send({ type: "resume", token });
  if (stopWait && clock() - stopWait.at < STOP_RETRY) control.send({ type: "stop" });
  if (estopWait) control.send({ type: "estop" });   // 긴급 정지는 늦게라도 보낸다
});

function replied(m) {
  if (m.to === "stop") stopWait = null;
  if (m.to === "estop") estopWait = null;
  if (m.to === "login" && m.ok) {
    sessionStorage.setItem("token", token = m.token);
    ask.close();
  }
  if (m.to === "resume" && !m.ok || m.to === "logout") sessionStorage.removeItem("token"), token = null;
  if (m.ok) return;
  if (m.to === "login" && ask.open) setText($("#askerr"), m.why);
  else if (m.to !== "resume") say(m.why, true);
}
const say = (text, bad) => { note = { text, bad, until: clock() + 6 }; };
setInterval(() => { if (token) control.send({ type: "beat" }); }, 500);

// ---- 영상 ----
const cams = Object.fromEntries($$(".cam").map((el) => [el.dataset.cam, new Camera(el)]));
const video = new Socket("/video", async (data) => {
  if (typeof data === "string") {
    const m = JSON.parse(data);
    return cams[m.camera].find(m.found);
  }
  const size = new DataView(data).getUint16(0), head = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 2, size)));
  await cams[head.camera].show(new Blob([new Uint8Array(data, 2 + size)], { type: "image/jpeg" }), head.delay);
  video.send({ ack: head.camera });                 // 다 그린 뒤에 답해야 느린 기기에 장면이 쌓이지 않는다
}, watch);

const view = () => document.body.dataset.view;
const shown = () => document.hidden ? [] : view() === "both" ? ["front", "rear"] : [view()];
function watch() {
  for (const c of Object.values(cams)) c.watch(shown().includes(c.name));
  video.send({ view: shown() });
}
function look(to) {
  document.body.dataset.view = to;
  $$("#tabs button").forEach((b) => { b.classList.toggle("on", b.dataset.to === to); b.setAttribute("aria-pressed", b.dataset.to === to); });
  watch();
}
const phone = matchMedia("(max-width: 760px) and (orientation: portrait), (max-height: 500px) and (orientation: landscape)");
$$("#tabs button").forEach((b) => { b.onclick = () => look(b.dataset.to); });
$$(".cam").forEach((el) => { el.onclick = () => { if (!phone.matches) look(view() === "both" ? el.dataset.cam : "both"); }; });
document.addEventListener("visibilitychange", watch);
if (phone.matches) $("#info").open = innerWidth < innerHeight;
look(phone.matches ? "front" : "both");

$("#boxes").onclick = (e) => {
  const on = e.currentTarget.getAttribute("aria-pressed") !== "true";
  e.currentTarget.setAttribute("aria-pressed", on);
  for (const c of Object.values(cams)) c.boxesOn = on, c.paint();
};
function full(on) {                                 // 아이폰에는 전체 화면 기능이 없어, 그때는 정보만 숨긴다
  document.body.classList.toggle("full", on);
  $("#full").setAttribute("aria-pressed", on);
}
$("#full").onclick = async () => {
  const on = !document.body.classList.contains("full");
  full(on);
  try { await (on ? document.documentElement.requestFullscreen?.() : document.fullscreenElement && document.exitFullscreen()); } catch { /* 허용하지 않음 */ }
};
document.addEventListener("fullscreenchange", () => { if (!document.fullscreenElement) full(false); });

// ---- STOP: 닿자마자 보낸다 ----
let pressed = -9;
function stop() {
  if (clock() - pressed < 0.4) return;              // 닿을 때와 뗄 때 두 번 불리지 않게
  pressed = clock();
  stopWait = { at: clock() };
  control.send({ type: "stop" });
  render();
}
$("#stop").addEventListener("pointerdown", (e) => { if (e.button === 0) stop(); });
$("#stop").addEventListener("click", (e) => { if (e.detail === 0 || clock() - pressed > 1) stop(); });   // 키보드

// ---- 긴급 정지: 닿자마자 보낸다. 해제는 1초 길게 (급해서 두 번 눌러도 풀리지 않게) ----
const estop = $("#estop");
let releasing = null;
const stopped = () => Boolean(alive() && state.control.estop?.on);
function keep() { clearTimeout(releasing); releasing = null; estop.classList.remove("hold"); }
function pushEstop() {
  if (!stopped()) {
    estopWait ??= { at: clock() };
    control.send({ type: "estop" });
    return render();
  }
  if (releasing) return;
  estop.classList.add("hold");
  releasing = setTimeout(() => {
    keep();
    if (!control.send({ type: "release" })) say("연결이 끊겨 해제하지 않았습니다", true);
  }, (hello?.hold ?? 1) * 1000);
}
estop.addEventListener("pointerdown", (e) => { if (e.button === 0) pushEstop(); });
estop.addEventListener("keydown", (e) => { if ((e.key === " " || e.key === "Enter") && !e.repeat) e.preventDefault(), pushEstop(); });
for (const name of ["pointerup", "pointercancel", "pointerleave", "blur", "keyup"]) estop.addEventListener(name, keep);

// ---- 모드: 1초 길게 ----
let hold = null;
function letGo() {
  if (hold) clearTimeout(hold.timer), hold.button.classList.remove("hold"), hold = null;
}
function press(button) {
  if (hold || button.disabled || !hello) return;
  button.classList.add("hold");
  hold = { button, timer: setTimeout(() => {
    letGo();
    if (!alive() || !control.send({ type: "start", mode: button.dataset.mode, n: state.n })) say("연결이 끊겨 시작하지 않았습니다", true);
  }, hello.hold * 1000) };
}
for (const b of $$(".go")) {
  b.addEventListener("pointerdown", (e) => { if (e.button === 0) press(b); });
  b.addEventListener("pointermove", (e) => {
    const r = b.getBoundingClientRect();
    if (hold && (e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom)) letGo();
  });
  for (const name of ["pointerup", "pointercancel", "pointerleave", "blur", "keyup"]) b.addEventListener(name, letGo);
  b.addEventListener("keydown", (e) => { if ((e.key === " " || e.key === "Enter") && !e.repeat) press(b); });
  b.addEventListener("click", (e) => e.preventDefault());
}
document.addEventListener("contextmenu", (e) => { if (e.target.closest("#bar, #stage")) e.preventDefault(); });
addEventListener("blur", letGo);

// ---- 조종 로그인 (창이 떠 있어도 STOP을 누를 수 있게 modal로 열지 않는다) ----
const ask = $("#ask");
$("#login").onclick = () => {
  if (state?.control.mine) return control.send({ type: "logout" });
  if (state?.control.open) return control.send({ type: "login" });       // 비밀번호 없이 조종
  setText($("#askerr"), "");
  ask.show();
  $("#pw").focus();
};
$("#cancel").onclick = () => ask.close();
ask.addEventListener("close", () => { $("#pw").value = ""; });
ask.addEventListener("keydown", (e) => { if (e.key === "Escape") ask.close(); });
ask.querySelector("form").onsubmit = (e) => {
  e.preventDefault();
  if (!control.send({ type: "login", password: $("#pw").value })) setText($("#askerr"), "서버와 연결이 끊겼습니다");
  $("#pw").value = "";
};

// ---- 표시 ----
const alive = () => state !== null && clock() - stateAt <= STATE_LOST;

function alertText(s, c, running) {
  if (estopWait && clock() - estopWait.at > (hello?.confirm ?? 1) || c?.estop?.late === "on") return ["긴급 정지가 로봇에 전달되지 않았습니다. 로봇 화면의 EMERGENCY STOP을 누르거나 전원을 끄세요"];
  if (c?.estop?.late) return ["긴급 정지가 해제되지 않았습니다. 다시 누르세요"];
  if (c?.estop?.on) return ["긴급 정지 중입니다. 해제하고 모드를 다시 시작해야 움직입니다"];
  if (stopWait && clock() - stopWait.at > (hello?.confirm ?? 1)) return ["STOP이 로봇에 전달되지 않았습니다. 로봇 화면의 STOP을 누르세요"];
  if (!s) return [state ? "웹 서버와 연결이 끊겼습니다. 지금 로봇 상태를 알 수 없습니다" : "웹 서버에 연결하는 중입니다"];
  const r = c.request;
  if (r?.mode === "STOP" && r.result === "timeout") return ["정지가 확인되지 않았습니다. 로봇 화면의 STOP을 누르거나 전원을 끄세요"];
  if (c.linked && !c.main) return ["main과 연결이 끊겼습니다. 로봇이 멈췄는지 알 수 없습니다"];
  if (r?.by === "lost" && r.age < 10) return ["조종자 연결이 끊겨 STOP을 보냈습니다", true];
  const dead = shown().filter((n) => cams[n].dead).map((n) => cams[n].label);
  if (running && dead.length) return [`${dead.join(", ")} 영상이 끊겼습니다. ${MODE[running]}은 계속 동작 중입니다`, true];
  return [];
}

function result(c) {
  if (note && clock() < note.until) return [note.text, note.bad ? "bad" : ""];
  const r = c?.request;
  if (!r) return ["", ""];
  const name = MODE[r.mode];
  if (r.mode === "STOP") return { ok: ["정지 확인", "good"], pending: ["STOP 보냄, 확인 중", ""], timeout: ["정지 확인 안 됨", "bad"] }[r.result] ?? ["", ""];
  if (r.age > 8) return ["", ""];
  return { ok: [`${name} 시작됨`, "good"], pending: [`${name} 요청 중`, ""], rejected: [`${name} 거절됨`, "bad"], timeout: [`${name} 응답 없음`, "bad"] }[r.result] ?? ["", ""];
}

function render() {
  const s = alive() ? state : null, c = s?.control;
  const mode = s ? s.status?.mode ?? s.mode : null;
  showTop(s, mode, state !== null);
  const level = s?.risk?.level ?? 0;
  cams.rear.el.classList.toggle("r2", level === 2);
  cams.rear.el.classList.toggle("r3", level >= 3);

  const locked = stopped();
  estop.classList.toggle("on", locked);
  setText(estop.querySelector("b"), locked ? "긴급 정지 해제" : "긴급 정지");
  setText(estop.querySelector("small"), locked ? "1초 동안 누르기" : "");
  if (!locked) keep();
  const able = Boolean(c?.mine && c.linked && c.main && s.status?.ready && !locked);
  for (const b of $$(".go")) {
    b.disabled = !able;
    b.classList.toggle("on", mode === b.dataset.mode);
  }
  if (!able) letGo();
  const login = $("#login");
  login.disabled = !c || !c.mine && (!c.linked || !c.password || c.taken);
  setText(login, !c ? "연결 중" : c.mine ? "조종 끝내기" : !c.linked ? "제어 미연결 (main 수정 전)" : !c.password ? "비밀번호 미설정 (보기만)"
    : c.taken ? "다른 사람이 조종 중" : c.open ? "조종 시작" : "조종 로그인");
  if (login.disabled && ask.open) ask.close();

  let [text, kind] = result(c);
  if (!text && c?.mine && c.main && !s.status.ready) text = "전방 각도 보정 중이라 아직 시작할 수 없습니다";
  if (!text && able) text = "모드 버튼을 1초 동안 누르세요";
  setText($("#say"), text);
  $("#say").className = kind ?? "";

  const [warning, soft] = alertText(s, c, mode === "MANUAL" || mode === "AUTO" ? mode : null), box = $("#alert");
  box.hidden = !warning;
  setText(box, warning ?? "");
  box.classList.toggle("soft", Boolean(soft));
  for (const cam of Object.values(cams)) {          // 그리기가 잘못돼도 위의 버튼과 알림은 이미 표시된 뒤다
    cam.state(s?.boxes[cam.name] ?? null, s?.status?.[`${cam.name}_error`], s !== null, hello?.video_timeout ?? 1);
  }
  if ($("#info").open) showInfo(s, hello);
}

setInterval(() => {                                 // 메시지가 안 와도 끊김을 알아채게
  if (!alive()) render();
  if (control.ready && clock() - control.at > RECONNECT) control.restart();
  const stuck = alive() && shown().some((n) => cams[n].dead && state.video[n].hz > 0);     // 서버에는 오는데 여기만 안 옴
  if (video.ready && stuck && clock() - video.at > RECONNECT) video.restart();
  if (stopWait && alive() && clock() - stopWait.at > STOP_RETRY) stopWait = null;
}, 200);
