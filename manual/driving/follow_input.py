"""workers, line_state 두 dict를 받는 추종 제어기. 카메라와 보정 파일에 의존하지 않는다."""
from math import degrees
from time import time
if __package__:
    from .PPC import finite
else:
    from PPC import finite


class FollowInput:
    def __init__(self, trial, yaw_zero=0., wall=time):
        self.trial = trial
        self.wall = wall
        self.yaw_zero = yaw_zero
        self.last_t = float("-inf")
        self.target_id = None

    def update(self, workers, line_state, *, captured_at=None):
        # 팀 메시지 t는 Unix 시각. 개인 영상은 읽기 시작한 monotonic 시각을 보존한다.
        now = self.trial.clock()
        wall = self.wall()
        t = workers.get("t")
        lt = line_state.get("t")
        fresh = finite(t, wall) and self.last_t < t <= wall and wall - t < .25
        if fresh:
            self.last_t = t
        stamp = now - (wall - t) if fresh else now
        if captured_at is not None:
            stamp = captured_at
        yaw = None
        if (line_state.get("valid") is True and finite(lt, line_state.get("angle"))
                and 0 <= wall - lt < .25):
            yaw = degrees(line_state["angle"]) - self.yaw_zero

        visible = {}
        for w in workers.get("workers", []) if fresh else []:
            if (w.get("visible") is True and type(w.get("id")) is int
                    and finite(w.get("x"), w.get("y"))
                    and self.trial.in_follow_range(w["x"], w["y"])):
                visible[w["id"]] = (w["x"], w["y"])
        old = self.target_id
        # 재확인 중에도 최후방을 다시 고른다. X가 같을 때만 기존 ID를 우선한다.
        chosen = min(visible, default=None,
                     key=lambda i: (visible[i][0], i != old, abs(visible[i][1]), i))
        pos = visible.get(chosen)
        switched = old is not None and chosen is not None and chosen != old
        state, cmd = self.trial.update(pos, stamp, missed=pos is None,
                                       switched=switched, yaw_error=yaw)
        if self.trial.armed and self.trial.count and pos is not None:
            self.target_id = chosen
        elif chosen is None or not self.trial.started:
            self.target_id = None
        return chosen, pos, state, cmd
