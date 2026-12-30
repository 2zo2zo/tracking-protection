"""팀의 main/main.py를 가상 로봇에서 그대로 실행한다. tools/integration.py("통합 검증.bat")가 켠다.

모드2 방호(auto/avoidance_side)는 팀 설정에 실물을 재고 확인해야 채우는 칸이 비어 있으면 움직이지 않는다.
그 빈 칸에만 config.yaml의 시험용 임시값을 넣는다. 프로그램이 켜져 있는 동안만이고, 팀의 config.py 파일은 바꾸지 않는다.
--no-temp = 임시값 없이, 팀 설정 그대로 켠다. 실물 로봇에서는 어느 쪽이든 실행을 거부한다.
"""
import os
import runpy
import sys

from features.team import CFG, DEFAULT_PATH, load, on_virtual_robot


def temp_values(cfg):
    """{팀 설정의 이름: 시험용 임시값}"""
    return {**cfg["FEATURES"]["GUARD"]["TEAM_CONFIG"], **cfg["FEATURES"]["INTEGRATION"]["TEAM_CONFIG_REAR"],
            "REAR_CAMERA_OFFSET_X": cfg["REAR_CAM_X"]}


def is_blank(value):
    return value is None or value is False      # 0은 정해 둔 값이다


def fill_blanks(team, values):
    """비어 있는 칸(None, False)만 채운다. (채운 것, 팀이 이미 정해 둔 것)"""
    missing = [n for n in values if not hasattr(team, n)]
    if missing:
        raise SystemExit(f"auto/avoidance_side/config.py에 없는 이름입니다: {', '.join(missing)}. config.yaml의 FEATURES를 확인하세요.")
    filled, kept = {}, {}
    for name, value in values.items():
        now = getattr(team, name)
        if is_blank(now):
            setattr(team, name, value)
            filled[name] = value
        else:
            kept[name] = now
    return filled, kept


def keep_one_copy(folder, names):
    """main도 보조 프로그램을 켜므로(main/programs.py), 통합 검증이 이미 켠 것을 두 번 켜지 않게 한다. 팀 파일은 그대로."""
    sys.path.insert(0, str(folder))
    try:
        import programs     # main.py도 이 모듈을 그대로 쓴다
    finally:
        sys.path.remove(str(folder))
    started = [m.split(".")[0] for m in programs.MODULES]
    if set(started) != set(names):
        raise SystemExit(f"main이 켜는 프로그램({', '.join(started)})과 config.yaml의 INTEGRATION: PROGRAMS({', '.join(names)})가 다릅니다. 맞춘 뒤 다시 실행하세요.")
    programs.start = lambda **_: None
    print(f"{', '.join(started)}: 통합 검증이 켠 것을 씁니다 (main은 켜지 않음)", flush=True)


def main():
    if not on_virtual_robot():
        sys.exit("실물 로봇에서는 실행하지 않습니다. 시뮬레이터 전용입니다. 로봇에서는 main/main.py를 켜세요.")
    team = load(".", "auto.avoidance_side.guard")[0].cfg      # main이 부르는 것과 같은 모듈
    values = temp_values(CFG)
    if "--no-temp" in sys.argv[1:]:
        blank = [n for n in values if is_blank(getattr(team, n, None))]
        print("임시값 없음: 팀 설정(auto/avoidance_side/config.py) 그대로 켭니다."
              + (f" 비어 있는 칸 {len(blank)}개: {', '.join(blank)}" if blank else ""), flush=True)
    else:
        filled, kept = fill_blanks(team, values)
        print(f"!!! 시험용 임시값 {len(filled)}개를 넣었습니다. 실물에서 잰 값이 아닙니다 (팀의 config.py 파일은 그대로)", flush=True)
        for name, value in filled.items():
            print(f"      {name} = {value}", flush=True)
        for name, value in kept.items():
            print(f"      {name}은(는) 팀이 정한 {value}을(를) 씁니다", flush=True)
    if os.environ.get("INTEGRATION_CHECK"):      # tools/integration_check.py가 켰을 때만
        from features import check_hook
        check_hook.install()
    path = (DEFAULT_PATH.parent / CFG["FEATURES"]["INTEGRATION"]["MAIN"]).resolve()
    keep_one_copy(path.parent, CFG["FEATURES"]["INTEGRATION"]["PROGRAMS"])
    sys.argv = ["sim.run_code", str(path)]
    runpy.run_module("sim.run_code", run_name="__main__")


if __name__ == "__main__":
    main()
