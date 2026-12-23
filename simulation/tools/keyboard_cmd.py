"""키보드로 cmd·state를 보내는 시험 도구. behavior_manager가 나오기 전까지만 쓴다.

behavior_manager와 같은 포트를 쓰므로 둘을 동시에 켤 수 없다.
실행: python tools/keyboard_cmd.py  (창을 클릭해 선택한 뒤 키를 누른다)
"""
import sys
import time
from pathlib import Path

import pygame

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from config import load_config  # noqa: E402
from sim.teleop import Teleop, drive  # noqa: E402

HELP = ("이 창을 클릭한 뒤 키를 누르세요",
        "→ 앞    ← 뒤    ↑ 왼쪽(라인 쪽)    ↓ 오른쪽",
        "Q 반시계 회전    E 시계 회전    Esc 종료")


def keys_to_cmd(pressed, k):
    """눌린 키 -> (vx, vy, wz). 방향키는 sim 2D 화면에 보이는 방향이다."""
    return drive(pressed[pygame.K_RIGHT] - pressed[pygame.K_LEFT], pressed[pygame.K_UP] - pressed[pygame.K_DOWN],
                 pressed[pygame.K_q] - pressed[pygame.K_e], k)


def draw(screen, font, cmd, focused):
    screen.fill((250, 250, 250))
    for i, line in enumerate(HELP):
        screen.blit(font.render(line, True, (30, 30, 30)), (16, 14 + 28 * i))
    text = "vx {:+.2f}   vy {:+.2f}   wz {:+.2f}".format(*cmd) if focused else "창이 선택되지 않음 (정지)"
    screen.blit(font.render(text, True, (40, 90, 200) if focused else (210, 30, 30)), (16, 112))
    pygame.display.flip()


def main():
    cfg = load_config()
    k = cfg["KEYBOARD_CMD"]
    try:
        teleop = Teleop(cfg)
    except RuntimeError as e:
        sys.exit(str(e))
    try:
        pygame.init()
        pygame.key.stop_text_input()    # 한글 입력 상태에서도 Q, E가 눌리게
        pygame.display.set_caption("키보드 cmd")
        screen = pygame.display.set_mode((420, 150))
        font = pygame.font.SysFont("malgungothic,nanumgothic,notosanscjkkr", 16)
        due = time.perf_counter()
        while not any(e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE)
                      for e in pygame.event.get()):
            focused = pygame.key.get_focused()
            cmd = keys_to_cmd(pygame.key.get_pressed(), k) if focused else (0.0, 0.0, 0.0)
            teleop.tick(cmd)
            draw(screen, font, cmd, focused)
            now = time.perf_counter()
            due = max(due + 1 / k["CMD_HZ"], now)
            time.sleep(due - now)
    except KeyboardInterrupt:
        pass
    finally:
        teleop.close()
        pygame.quit()


if __name__ == "__main__":
    main()
