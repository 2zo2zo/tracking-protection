"""파이썬 파일을 가상 부품과 함께 실행한다. tools/launch.py --code가 쓴다.

실물에서 프로젝트 맨 위 폴더에 서서 `python 폴더/파일.py 옵션`을 친 것과 같게 만든다.
같은 폴더에 제조사 Raspbot_Lib.py가 있어도 가상 부품이 먼저 쓰이게 순서를 정한다.
첫 옵션이 -m이면 `python -m 폴더.파일 옵션`을 친 것과 같게 한다 (같은 폴더의 파일을 .으로 부르는 코드).
반대로 mecanum.py는 실행하는 코드 쪽에 있으면 그것을 쓰고, 없을 때만 가상 mecanum을 쓴다.
"""
import ast
import os
import runpy
import signal
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MAX_UP = 4      # 프로젝트 맨 위 폴더를 찾아 올라가는 단계 수


def project_of(path):
    """파일이 든 프로젝트의 맨 위 폴더. .git이나 README.md로 찾고, 없으면 파일이 있는 폴더."""
    if ROOT in path.parents:
        return ROOT
    near = path.parents[:MAX_UP]
    for mark in (".git", "README.md"):      # ZIP으로 받으면 .git이 없다
        for folder in near:
            if (folder / mark).exists():
                return folder
    return path.parent


def _imports(path):
    """파일이 부르는 모듈들: (파일의 폴더, 상대 경로 단계, 이름)"""
    try:
        tree = ast.parse(path.read_text(encoding="utf-8-sig", errors="replace"))
    except (SyntaxError, ValueError):
        return
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                yield path.parent, 0, a.name
        elif isinstance(node, ast.ImportFrom):
            yield path.parent, node.level, node.module or ""
            for a in node.names:            # from 폴더 import 파일
                yield path.parent, node.level, f"{node.module}.{a.name}" if node.module else a.name


def modules_of(path):
    """파일과, 그 파일이 불러 쓰는 같은 프로젝트의 파일들이 부르는 모듈 이름 (맨 앞 이름만)."""
    return {name.split(".")[0] for f in files_of(path) for _, level, name in _imports(f) if not level}


def files_of(path):
    """파일과, 그 파일이 불러 쓰는 같은 프로젝트의 파일들. 시뮬레이터 폴더의 파일은 따라가지 않는다."""
    top, found, todo = project_of(path), [], [path]
    while todo:
        f = todo.pop()
        if f in found:
            continue
        found.append(f)
        for here, level, name in _imports(f):
            bases = [here.joinpath(*[".."] * (level - 1))] if level else [path.parent, top]
            for base in bases:
                m = base.joinpath(*name.split(".")) if name else base
                hit = next((p.resolve() for p in (m.with_name(m.name + ".py"), m / "__init__.py") if p.is_file()), None)
                if hit:
                    if ROOT not in hit.parents:
                        todo.append(hit)
                    break
    return found


if __name__ == "__main__":
    as_module = sys.argv[1] == "-m"
    if as_module:
        del sys.argv[1]
    path = Path(sys.argv[1]).resolve()
    top = project_of(path)
    sys.argv = [str(path), *sys.argv[2:]]
    parts, here = str(ROOT / "sim" / "parts"), str(ROOT / "sim")
    rest = [p for p in sys.path if p not in (here, "", str(ROOT), parts)]
    sys.path = [str(ROOT), *rest]
    import sim.board  # noqa: E402,F401  가상 부품이 쓸 설정을 먼저 읽는다
    import sim.calib  # noqa: E402
    sim.calib.install()
    if top != ROOT:     # 실행할 코드에 같은 이름의 파일(config.py 등)이 있으면 그쪽을 쓰게
        sys.modules.pop("config", None)
    sys.path = [parts, *dict.fromkeys([*([] if as_module else [str(path.parent)]), str(top), str(ROOT)]), *rest,
                str(ROOT / "sim" / "parts_extra")]
    os.chdir(top)
    if not hasattr(signal, "SIGHUP"):      # 윈도우에 없는 신호. 창을 닫을 때 오는 비슷한 신호로 대신한다
        signal.SIGHUP = signal.SIGBREAK
    if as_module:
        runpy.run_module(".".join(path.relative_to(top).with_suffix("").parts), run_name="__main__", alter_sys=True)
    else:
        runpy.run_path(str(path), run_name="__main__")
