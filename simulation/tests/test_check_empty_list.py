"""13e의 판정과 확인 방법 (tools/check_empty_list.py). 팀 코드가 통과하는지는 여기서 정하지 않는다."""
from config import load_config
from tools.check_empty_list import check, result_of
from tools.integration_check import NAMES


def modes(empty, seen=0.0, off=0.0):
    return {m: {"작업자": seen, "끊김": off, "빈 목록": empty} for m in ("모드1", "모드2")}


def test_pass_fail_and_not_tested():
    assert result_of(modes(0.1), 0.5)["ok"] is True
    assert result_of(modes(0.9), 0.5)["ok"] is False and len(result_of(modes(None), 0.5)["fails"]) == 2
    for broken in (modes(None, off=None), modes(0.1, seen="부르지 못함: views")):      # 확인 방법이 맞는지 볼 수 없다
        assert result_of(broken, 0.5)["ok"] is None and "모드1" in result_of(broken, 0.5)["untested"]


def test_one_mode_failing_is_a_failure():
    got = modes(0.0) | {"모드2": {"작업자": 0.0, "끊김": 0.0, "빈 목록": None}}
    assert result_of(got, 0.5)["ok"] is False


def test_real_team_code_can_be_called():
    """실제 팀 코드에서 추적기가 보낸 작업자와, 추적기가 꺼졌을 때의 카메라 작업자가 모드1 방호로 간다."""
    v = check(load_config())["values"]
    assert isinstance(v["모드1 작업자"], float) and isinstance(v["모드1 끊김"], float) and "모드2 빈 목록" in v
    assert "13e" in NAMES
