"""시뮬레이터 화면과 마우스 조작 (pygame)."""
import math

import pygame

from sim.sound import Buzzer
from sim.traffic import kmh
from sim.world import Vehicle, line_strips, work_strip

PANEL_H = 120
WHITE, BLACK, GRAY = (250, 250, 250), (30, 30, 30), (130, 130, 130)
RED, BLUE, ORANGE, GREEN = (210, 30, 30), (40, 90, 200), (240, 140, 20), (30, 150, 70)
BODY = (250, 235, 180)
ZONE_COLOR, CONE_COLOR = (232, 240, 250), (90, 140, 220, 38)


class View:
    def __init__(self, sim):
        self.sim, self.cfg = sim, sim.cfg
        self.scale = 1 / self.cfg["SIM"]["M_PER_PX"]
        self.w = round(self.cfg["TRACK_LENGTH"] * self.scale)
        self.h = round(self.cfg["TRACK_WIDTH"] * self.scale)
        pygame.init()
        pygame.display.set_caption("도로공사 안전 로봇 시뮬레이터")
        self.screen = pygame.display.set_mode((self.w, self.h + PANEL_H))
        self.overlay = pygame.Surface((self.w, self.h), pygame.SRCALPHA)
        self.font = pygame.font.SysFont("malgungothic,nanumgothic,notosanscjkkr", 16)
        self.buzzer = Buzzer(sim.board is not None and self.cfg["SIM"]["PARTS"]["BUZZER_SOUND"])
        self.drag = None    # (작업자, 잡은 위치 차이 x, y)

    def px(self, x, y):
        """트랙 좌표 -> 화면. 1차로(y > 0)가 위쪽."""
        return round(x * self.scale), round(self.h / 2 - y * self.scale)

    def track(self, pos):
        return pos[0] / self.scale, (self.h / 2 - pos[1]) / self.scale

    def _pick(self, x, y):
        w = self.sim.world
        for o in w.workers:
            if math.hypot(o.x - x, o.y - y) <= self.cfg["SIM"]["WORKER_RADIUS"] * 1.3:
                return o
        for v in w.vehicles:
            x1, x2, y1, y2 = v.box
            if x1 <= x <= x2 and y1 <= y <= y2:
                return v
        half = self.cfg["SIM"]["CONE"]["BASE"] / 2
        for o in reversed(w.cones):
            if abs(o.x - x) <= half and abs(o.y - y) <= half:
                return o
        return None

    def handle_events(self):
        """창을 닫거나 Esc를 누르면 False."""
        for e in pygame.event.get():
            if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE):
                return False
            if e.type == pygame.KEYDOWN and self.sim.risk_test and pygame.K_0 <= e.key <= pygame.K_3:
                self.sim.risk_level = e.key - pygame.K_0
            if e.type == pygame.KEYDOWN and e.key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                self.sim.crowd.add()
            if e.type == pygame.KEYDOWN and e.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                self.sim.crowd.remove()
            if e.type == pygame.KEYDOWN and e.key == pygame.K_o:
                self.sim.cones.add()
            if e.type == pygame.KEYDOWN and e.key == pygame.K_p:
                self.sim.cones.remove()
            if e.type == pygame.KEYDOWN and e.key == pygame.K_v:
                self.sim.traffic.add()
            if e.type == pygame.KEYDOWN and e.key == pygame.K_n:
                self.sim.traffic.toggle_auto()
            if e.type == pygame.KEYDOWN and e.key == pygame.K_b:
                self.sim.traffic.toggle_moving()
            if e.type == pygame.KEYDOWN and e.key in (pygame.K_LEFTBRACKET, pygame.K_RIGHTBRACKET):
                self.sim.traffic.change_speed(1 if e.key == pygame.K_RIGHTBRACKET else -1)
            if e.type == pygame.KEYDOWN and e.key == pygame.K_m:
                self.sim.traffic.random_speed()
            if e.type == pygame.MOUSEWHEEL and e.y and self.drag and isinstance(self.drag[0], Vehicle):
                self.sim.traffic.change_car(self.drag[0], 1 if e.y > 0 else -1)
            if e.type == pygame.KEYDOWN and e.key == pygame.K_SPACE:
                self.sim.crowd.moving = not self.sim.crowd.moving
            if e.type == pygame.MOUSEBUTTONDOWN and e.button == 1:
                x, y = self.track(e.pos)
                o = self._pick(x, y)
                self.drag = (o, o.x - x, o.y - y) if o else None
                if o:
                    o.held = True
            elif e.type == pygame.MOUSEBUTTONUP and e.button == 1:
                if self.drag:
                    self.drag[0].held = False
                self.drag = None
            elif e.type == pygame.MOUSEMOTION and self.drag:
                x, y = self.track(e.pos)
                o, dx, dy = self.drag
                o.x, o.y = x + dx, y + dy
        return True

    def _rect(self, x1, y1, x2, y2):
        left, top = self.px(x1, y2)
        right, bottom = self.px(x2, y1)
        return pygame.Rect(left, top, right - left, bottom - top)

    def _text(self, text, x, y, color=BLACK):
        self.screen.blit(self.font.render(text, True, color), (x, y))

    def draw(self):
        c, w, scr = self.cfg, self.sim.world, self.screen
        scr.fill(WHITE)
        x1, x2 = c["WORK_ZONE_X"]
        strips, (low, high) = line_strips(c), work_strip(c)
        line = [round(v * 255) for v in c["SIM"]["LINE_COLORS"][c["SIM"]["LINE_COLOR"]]]
        pygame.draw.rect(scr, ZONE_COLOR, self._rect(x1, low, x2, high))
        for y1, y2 in strips:
            pygame.draw.rect(scr, line, self._rect(0, y1, c["TRACK_LENGTH"], y2))
        for lane, y in ((1, 12), (2, self.h - 34)):
            self._text(f"{lane}차로" + (" (파란 바탕 = 로봇 작업 구간)" if lane == c["WORK_LANE"] else ""), 8, y, GRAY)

        # 카메라 화각
        self.overlay.fill((0, 0, 0, 0))
        for name, (_, _, half) in w.cameras.items():
            cam_x, cam_y, _, heading, _ = w.camera_pose(name)
            reach = c["TRACK_LENGTH"]
            pts = [w.to_track(cam_x, cam_y)]
            for i in range(-6, 7):
                a = heading + half * i / 6
                pts.append(w.to_track(cam_x + reach * math.cos(a), cam_y + reach * math.sin(a)))
            pygame.draw.polygon(self.overlay, CONE_COLOR, [self.px(*p) for p in pts])
        scr.blit(self.overlay, (0, 0))

        cone = c["SIM"]["CONE"]     # 라바콘: 판, 흰 띠, 꼭대기
        half, paint = cone["BASE"] / 2, [round(v * 255) for v in cone["COLOR"]]
        for o in w.cones:
            pygame.draw.rect(scr, paint, self._rect(o.x - half, o.y - half, o.x + half, o.y + half))
            pygame.draw.circle(scr, WHITE, self.px(o.x, o.y), round(cone["BOTTOM_DIAMETER"] / 2 * self.scale))
            pygame.draw.circle(scr, paint, self.px(o.x, o.y), round(cone["TOP_DIAMETER"] * self.scale))

        # 테두리: 초록 = 카메라에 보임, 주황 = 앞사람에게 가려짐, 회색 = 화각 밖
        colors = {"seen": GREEN, "hidden": ORANGE, "out": GRAY}
        radius = round(c["SIM"]["WORKER_RADIUS"] * self.scale)
        for o, mark in zip(w.workers, w.worker_marks()):
            pygame.draw.circle(scr, BODY, self.px(o.x, o.y), radius)
            pygame.draw.circle(scr, colors[mark], self.px(o.x, o.y), radius, 4)
            reach = c["SIM"]["WORKER_RADIUS"] * 0.8     # 바라보는 방향
            pygame.draw.line(scr, BLACK, self.px(o.x, o.y),
                             self.px(o.x + reach * math.cos(o.heading), o.y + reach * math.sin(o.heading)), 2)

        for v in w.vehicles:        # 차량 (밝은 쪽 = 앞 유리)
            x1, x2, y1, y2 = v.box
            pygame.draw.rect(scr, (70, 90, 140), self._rect(x1, y1, x2, y2), border_radius=12)
            pygame.draw.rect(scr, (170, 200, 230), self._rect(x2 - (x2 - x1) * .4, y1 + .03, x2 - (x2 - x1) * .25, y2 - .03))
            self._text("차속 " + kmh(c, v.speed) if v.held else kmh(c, v.now), *self.px(x1 + .03, v.y + .02), WHITE)

        # 로봇 (노란 삼각형 = 앞)
        hl, hw = c["ROBOT_LENGTH"] / 2, c["ROBOT_WIDTH"] / 2
        body = [w.to_track(*p) for p in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]
        pygame.draw.polygon(scr, BLUE, [self.px(*p) for p in body])
        nose = [w.to_track(*p) for p in ((hl * .8, 0), (hl * .3, hw * .5), (hl * .3, -hw * .5))]
        pygame.draw.polygon(scr, (255, 225, 80), [self.px(*p) for p in nose])

        if self.sim.board:      # 후면 LED 바
            leds = self.sim.board.leds
            for i, rgb in enumerate(leds):
                y = hw * 0.9 - 1.8 * hw * (i + 0.5) / len(leds)
                pygame.draw.circle(scr, rgb if any(rgb) else (90, 90, 95), self.px(*w.to_track(-hl, y)), 4)
            self.buzzer.set(self.sim.board.beep)

        self._draw_panel()
        pygame.display.flip()

    def _draw_panel(self):
        sim, w, top = self.sim, self.sim.world, self.h
        pygame.draw.rect(self.screen, (238, 238, 238), (0, top, self.w, PANEL_H))
        line = w.line_state(sim.direction, 0)
        us = w.ultrasonic(0)
        num = lambda v: "없음" if v is None else f"{v:.3f}"
        alive = sim.cmd_alive
        self._text("cmd  vx {:+.2f}  vy {:+.2f}  wz {:+.2f}".format(*sim.cmd) if alive
                   else "cmd  없음 (정지)", 12, top + 8, BLACK if alive else RED)
        self._text(f"위치  x {w.x:.3f}  y {w.y:+.3f}  yaw {w.yaw:+.3f}", 12, top + 34)
        self._text(f"라인 offset {num(line['offset'])} ({line['camera']})   "
                   f"초음파 앞 {num(us['front'])}  우측 {num(us['right'])}", 12, top + 60)
        if sim.board:
            self._text(f"부저 {'켜짐' if sim.board.beep else '꺼짐'}"
                       + (" (0~3 키)" if sim.risk_test else ""), 480, top + 8)
            self._text(sim.risk_text(), 480, top + 34)
        speed = "무작위" if sim.traffic.speed is None else kmh(self.cfg, sim.traffic.speed)
        self._text(f"O/P: 라바콘 추가/빼기 ({len(w.cones)}개)", 670, top + 60, GRAY)
        self._text(f"스페이스: 작업자 움직임 {'끄기' if sim.crowd.moving else '켜기'} / +/-: 인원 / V/N/B: 차량 추가/연속/멈춤 / [ ]: 차속, M: 무작위 (지금 {speed})", 12, top + 88, GRAY)

    def close(self):
        self.buzzer.close()
        pygame.quit()
