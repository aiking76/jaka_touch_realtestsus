"""Read-only validation of an already completed A pass. No controller code."""
import csv
from dataclasses import dataclass
import hashlib
import io
import json
import math
from pathlib import Path

import nlf_trial as trial

_INVALID = (OSError, ValueError, TypeError, IndexError, OverflowError, csv.Error, RecursionError)


@dataclass(frozen=True)
class Reference:
    name: str
    sha: str
    tcp: tuple
    q: tuple
    events: list[list[str]]


def _check(ok, reason):
    if not ok:
        raise ValueError(reason)


def _values(fields, size):
    values = tuple(map(float, fields))
    _check(len(values) == size and all(map(math.isfinite, values)), "数值缺失或无效")
    return values


def _read(raw):
    rows = list(csv.reader(io.StringIO(raw.decode("utf-8-sig")), strict=True))
    _check(rows and all(len(r) >= 4 for r in rows), "日志为空或不完整")
    return rows


def _cleanup(tail, nlf):
    """Never offer a retry after unconfirmed filter restoration or shutdown."""
    changed = [r for r in tail if r[1].startswith("servo_move_use_")]
    if changed:
        last = changed[-1]
        _check(last[1] == "servo_move_use_carte_NLF" and last[3] == "0" and
               (nlf is None or _values(last[4:],6) == tuple(nlf)), "后续实验未确认恢复 NLF")
    _check(len(tail) >= 2 and tail[-2][1] == "disabled_verified" and
           tail[-2][3] in ("(0, 1, 0)","(0, 0, 0)") and tail[-1][1] == "logout" and
           tail[-1][3] == "0", "未确认下使能和注销")


def _validate(path, raw, nlf, expected_sha):
    sha = hashlib.sha256(raw).hexdigest()
    _check(expected_sha is None or expected_sha == sha, "A 来源文件校验失败")
    rows = _read(raw)

    def unique(tag):
        matches = [i for i,r in enumerate(rows) if r[1] == tag and r[3] == "A"]
        _check(len(matches) == 1, f"A 组 {tag} 缺失或重复")
        return matches[0]

    plan, start, end = map(unique, ("ab_plan", "ab_start", "ab_complete"))
    _check(plan < start < end and rows[plan][4] == rows[start][4] == trial.DIGEST and
           rows[end][4:] == [str(trial.N),trial.DIGEST], "A 轨迹版本或点数不符")
    first = rows[start]
    _check(first[17:] == ["0","0"], "A 坐标系不符")
    tcp, q = _values(first[5:11],6), _values(first[11:17],6)
    block = rows[plan:end+1]
    filters = [i for i,r in enumerate(block) if r[1].startswith("servo_move_use_") or
               r[1] == "servo_speed_foresight"]
    _check(len(filters) == 1 and filters[0]+plan < start, "A 滤波配置不唯一")
    selected = block[filters[0]]
    _check(selected[1] == "servo_move_use_carte_NLF" and selected[3] == "0", "A 未成功选择 NLF")
    params = _values(selected[4:],6)
    _check(all(v > 0 for v in params) and (nlf is None or params == tuple(nlf)), "NLF 参数不符")
    _check([r[3:] for r in block if r[1] == "servo_move_enable"] ==
           [["0","True","True"],["0","False","True"]], "A 伺服进入或退出失败")
    edg = [r[3:] for r in block if r[1] == "edg_init_extend"]
    _check(len(edg) == 2 and edg[0][:2] == ["0","True"] and edg[0][3:] == ["10020","0"] and
           edg[1] == ["0","False",*edg[0][2:]], "A EDG 模式或退出不符")
    _check([r[3:] for r in block if r[1] == "ab_servo"] ==
           [["A",str(trial.BASELINE//2),"1"]], "A 伺服状态未确认")
    sequence = [r[1] for r in block if r[1] in ("edg_init_extend", "servo_move_enable",
                "servo_move_use_carte_NLF", "ab_start", "ab_servo", "ab_complete")]
    _check(sequence == ["edg_init_extend","servo_move_use_carte_NLF","servo_move_enable",
                        "ab_start","ab_servo","servo_move_enable","edg_init_extend","ab_complete"],
           "A 伺服切换顺序不符")
    _check(not any(r[1] in ("motion_abort","ab_fault") or
                   (r[1] == "ab_timing" and r[6] != "slow") for r in block), "A 已中止")

    # Associate each SDK command with its own sample, never with a later B attempt.
    events = [r for r in block[filters[0]:] if r[1].startswith(("ab_","servo_move_use_"))]
    targets = trial.targets(tcp)
    index = 0
    pending = False
    last_frame = -1
    feedback = []
    for row in rows[start+1:end]:
        if row[1] == "ab_servo":
            _check(index == trial.BASELINE//2 and not pending, "A 静止段状态时间不符")
        elif row[1] == "servo_move_enable":
            _check(index == trial.N and not pending, "A 提前退出伺服")
        elif row[1] == "edg_servo_p":
            _check(not pending and index < trial.N and row[3] == "0" and
                   row[5:] == ["0","1","0"] and tuple(json.loads(row[4])) == targets[index],
                   f"A 第 {index+1} 条 SDK 指令不符")
            pending = True
        elif row[1] == "ab_point":
            _check(pending and row[3:6] == ["A",str(index),trial.POINTS[index][0]], "A 指令与反馈错位")
            sec, ns, count = map(int,row[6:9])
            _check(sec >= 0 and 0 <= ns < 10**9 and 0 <= count < 256, "A 时间戳无效")
            stamp = sec*10**9 + ns
            if index == 0:
                zero, base = stamp, count
            frame = round((stamp-zero)/8_000_000)
            _check(frame > last_frame and (count-base-frame)%256 == 0, "A EDG 帧顺序不符")
            last_frame = frame
            data = _values(row[9:35],26)
            _check(data[:6] == targets[index] and (index or data[6:18] == tcp+q),
                   "A 目标或实测起点不符")
            dt = float(row[2])
            _check((dt == 0 if not index else 0 < dt < math.inf) and
                   max(map(abs,data[18:24])) <= trial.JOINT_RATE, "A 时序或关节速度无效")
            feedback.append(data[6:18])
            pending = False
            index += 1
    _check(not pending and index == trial.N, "A 轨迹不完整")
    spans = [max(axis)-min(axis) for axis in zip(*feedback)]
    _check(all(v >= need for v,need in zip((spans[2],spans[1],math.degrees(spans[4])),trial.EXTENTS))
           and max(spans[6:]) >= .01, "A 实测运动不足")

    _cleanup(rows[end+1:], params)
    return Reference(path.name,sha,tcp,q,events)


def load(path, nlf, expected_sha=None):
    """Read one source snapshot and check its identity, commands and feedback."""
    try:
        path = Path(path)
        return _validate(path,path.read_bytes(),nlf,expected_sha)
    except _INVALID as exc:
        raise ValueError(f"不能复用 A · {exc}") from exc


def latest(folder, nlf):
    """Bound the search before login. A completed B consumes all prior references."""
    try:
        files = sorted(Path(folder).glob("*_align_*.csv"), reverse=True)
        expected = None
        for path in files[:24]:
            raw = path.read_bytes()
            if b",ab_complete,0,B," in raw:
                return None
            if b",ab_complete,0,A," in raw:
                if expected is not None and expected[0] != path.name:
                    return None
                return _validate(path,raw,nlf,expected[1] if expected else None)
            if b",ab_reference," in raw:
                # A failed B-only session pins the source. Never open a path
                # supplied by a log or fall back to an unrelated reference.
                rows = _read(raw)
                ref, = [r for r in rows if r[1] == "ab_reference"]
                if ref[3] != "B" or ref[6:] != [trial.DIGEST] or (expected and expected != ref[4:6]):
                    return None
                expected = ref[4:6]
                _cleanup(rows,nlf)
    except _INVALID:
        return None
    return None
