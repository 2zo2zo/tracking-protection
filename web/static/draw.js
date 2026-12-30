// 카메라 한 칸: 영상, 검출 박스, 끊김 표시
const KIND = { person: ["사람", "#3ddc97"], car: ["승용차", "#ff9f43"], truck: ["트럭", "#ff9f43"], bus: ["버스", "#ff9f43"], motorcycle: ["오토바이", "#ff9f43"], cone: ["라바콘", "#c792ff"] };
const clock = () => performance.now() / 1000;

export class Camera {
  constructor(el) {
    this.el = el;
    this.name = el.dataset.cam;
    this.label = el.querySelector("figcaption").textContent;
    this.canvas = el.querySelector("canvas");
    this.ctx = this.canvas.getContext("2d");
    this.meter = el.querySelector(".meter");
    this.message = el.querySelector(".lostmsg");
    this.ref = [this.canvas.width, this.canvas.height];     // bbox가 기준으로 삼는 화면 크기. 서버가 알려 준다
    this.image = null;
    this.boxes = null;
    this.boxesOn = true;
    this.times = [];
    this.watching = false;
    this.dead = false;
  }

  watch(on) {
    if (on && !this.watching) {                     // 다시 보기 시작: 전에 보던 장면을 지금 것처럼 두지 않는다
      this.since = clock();
      this.last = null;
      this.times = [];
      this.image?.close();
      this.image = null;
      this.paint();
    }
    this.watching = on;
  }

  async show(blob, delay) {
    let image;
    try { image = await createImageBitmap(blob); } catch { return; }
    if (!this.watching) return image.close();
    this.image?.close();
    this.image = image;
    this.delay = delay;
    this.last = clock() - delay;
    this.times.push(clock());
    this.paint();
  }

  /** 검출 결과 {t, boxes}. 두 연결로 오므로 더 새것만 쓴다 (t는 둘 다 로봇의 시각) */
  find(found) {
    if (this.boxes && found && found.t < this.boxes.t) return;
    this.boxes = found;
    this.paint();
  }

  /** found = null이면 검출이 끊긴 것. online = 상태 연결이 살아 있는지 */
  state(found, error, online, timeout) {
    this.find(found);
    const now = clock(), age = now - (this.last ?? this.since ?? now);
    this.dead = this.watching && (age > timeout || !online && this.last === null);
    this.el.classList.toggle("dead", this.dead);
    if (this.dead) {
      const text = [this.last === null ? "영상 없음" : "영상 끊김", `${age.toFixed(0)}초째 새 장면이 없습니다`, error ?? ""].join("\n");
      if (this.said !== text) {
        this.said = text;
        const [title, ...rest] = text.split("\n");
        this.message.replaceChildren(title, ...rest.filter(Boolean).map((t) => Object.assign(document.createElement("small"), { textContent: t })));
      }
    }
    this.times = this.times.filter((t) => now - t <= 2);
    const text = this.dead || this.last === null ? "--" : `${(this.times.length / 2).toFixed(0)}장/초  지연 ${(this.delay * 1000).toFixed(0)} ms${found ? "" : "  검출 끊김"}`;
    if (this.meter.textContent !== text) this.meter.textContent = text;
    this.paint();
  }

  paint() {
    const { ctx, canvas, image } = this;
    if (!image) return ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (canvas.width !== image.width || canvas.height !== image.height) [canvas.width, canvas.height] = [image.width, image.height];
    ctx.drawImage(image, 0, 0);
    if (!this.boxesOn || this.dead) return;
    const kx = canvas.width / this.ref[0], ky = canvas.height / this.ref[1];
    ctx.font = "700 16px sans-serif";
    ctx.textBaseline = "top";
    for (const { label, score, bbox } of this.boxes?.boxes ?? []) {
      const [name, color] = KIND[label] ?? [label ?? "?", "#cfd7dc"];
      const x = bbox[0] * kx, y = bbox[1] * ky, w = (bbox[2] - bbox[0]) * kx, h = (bbox[3] - bbox[1]) * ky;
      const text = score === null ? name : `${name} ${Math.round(score * 100)}%`, tw = ctx.measureText(text).width + 8;
      ctx.strokeStyle = ctx.fillStyle = color;
      ctx.lineWidth = 3;
      ctx.strokeRect(x, y, w, h);
      const tx = Math.max(0, Math.min(x - 1.5, canvas.width - tw)), ty = Math.max(0, y - 21);
      ctx.fillRect(tx, ty, tw, 21);
      ctx.fillStyle = "#101214";
      ctx.fillText(text, tx + 4, ty + 3);
    }
  }
}

/** 로봇 중심 지도. 가로 = 차선 안 위치(왼쪽이 라인), 세로 = 로봇 기준 앞뒤. 화면에 보일 안내를 돌려준다. */
export function drawMap(canvas, s, hello, noTracks) {
  const ctx = canvas.getContext("2d"), W = canvas.width, H = canvas.height, K = 125, OX = W / 2, OY = H * 0.6;
  const px = (x, y) => [OX - y * K, OY - x * K];
  ctx.clearRect(0, 0, W, H);
  if (!s || !hello) return "연결 끊김";
  const half = hello.lane_width / 2, [length, width] = hello.robot;
  const line = (y, color, w) => { ctx.strokeStyle = color; ctx.lineWidth = w; ctx.beginPath(); ctx.moveTo(OX - y * K, 0); ctx.lineTo(OX - y * K, H); ctx.stroke(); };
  line(half, "#ff4d4d", 5);
  line(-half, "#8a3a3a", 2);
  ctx.fillStyle = "#a3adb5";
  ctx.font = "12px sans-serif";
  ctx.textAlign = "center";
  ctx.fillText("라인", OX - half * K - 20, 14);
  ctx.fillText("앞 ↑", OX, 14);
  const order = s.status?.direction === -1 ? ["rear", "front"] : ["front", "rear"];
  const pose = order.map((c) => s.pose[c]).find((p) => p?.ok && p.y !== null), notes = [];
  if (pose) {
    ctx.save();
    ctx.translate(...px(0, pose.y));
    ctx.rotate(-(pose.psi_deg ?? 0) * Math.PI / 180);
    ctx.fillStyle = "#7cc4ff";
    ctx.fillRect(-width * K / 2, -length * K / 2, width * K, length * K);
    ctx.fillStyle = "#14171a";
    ctx.beginPath(); ctx.moveTo(0, -length * K / 2 + 3); ctx.lineTo(-6, -2); ctx.lineTo(6, -2); ctx.fill();
    ctx.restore();
  } else {
    ctx.setLineDash([3, 5]);
    ctx.strokeStyle = "#7cc4ff";
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(0, OY); ctx.lineTo(W, OY); ctx.stroke();
    ctx.setLineDash([]);
    notes.push("차선을 못 봐 로봇의 좌우 위치를 모름 (파란 점선이 로봇 높이)");
  }
  if (!s.tracks) return [noTracks, ...notes].join(". ");
  let out = 0;
  for (const w of s.tracks) {
    if (w.x === null || w.y === null) continue;
    const [x, y] = px(w.x, w.y);
    if (x < 0 || x > W || y < 0 || y > H) { out++; continue; }
    ctx.setLineDash(w.visible === false ? [4, 4] : []);
    ctx.strokeStyle = "#3ddc97";
    ctx.lineWidth = 3;
    ctx.beginPath(); ctx.arc(x, y, 9, 0, 7); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#eef1f3";
    ctx.fillText(`#${w.id}`, x, y - 14);
  }
  if (out) notes.push(`지도 밖 작업자 ${out}명`);
  if (s.tracks.some((w) => w.visible === false)) notes.push("점선 = 안 보여서 예측한 위치");
  return notes.join(". ");
}
