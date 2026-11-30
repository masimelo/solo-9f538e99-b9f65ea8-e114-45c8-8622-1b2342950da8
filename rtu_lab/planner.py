"""FC03 读请求合并规划。

规则：
- 清零命令（FC06）把读请求分成两侧，帧不允许跨越清零点；
- 同一侧的完整读请求可以合并为一帧，允许顺带读取请求之间的中间地址；
- 一帧最多读 16 个寄存器（合并后的地址跨度 ≤ 16）；
- 枚举每侧所有合法分区，组合后按“帧数最少、其次字节最少”选方案，
  再校验请求帧数上限与收发总字节上限；无解时给出最优尝试值与原因。
"""
from __future__ import annotations

from dataclasses import dataclass, field

from . import modbus

READ_TX = 8                       # FC03 请求固定 8 字节
WRITE_TX = WRITE_RX = 8           # FC06 请求/回执各 8 字节


@dataclass
class ReadRequest:
    index: int          # 网页上的原始序号（0 起）
    start: int
    qty: int


@dataclass
class ReadFrame:
    start: int
    qty: int
    covers: list[int] = field(default_factory=list)
    tx_bytes: int = READ_TX

    @property
    def rx_bytes(self) -> int:
        return 3 + 2 * self.qty + 2  # 站号+功能码+字节数 + 数据 + CRC


def validate_requests(rows: list[dict]) -> tuple[list[ReadRequest] | None, str | None]:
    """校验网页输入，返回规范化请求列表（最多 12 条，地址 0..63，数量 1..16）。"""
    if not rows:
        return None, "至少需要一条 FC03 读请求"
    if len(rows) > modbus.MAX_REQUESTS:
        return None, f"读请求最多 {modbus.MAX_REQUESTS} 条，当前 {len(rows)} 条"

    reqs: list[ReadRequest] = []
    for i, row in enumerate(rows):
        if not isinstance(row, dict):
            return None, f"第 {i + 1} 条请求格式错误"
        try:
            start = int(row.get("start"))
            qty = int(row.get("qty"))
        except (TypeError, ValueError):
            return None, f"第 {i + 1} 条请求的起始地址或数量缺失/不是整数"
        if not 0 <= start < modbus.REGISTER_COUNT:
            return None, f"第 {i + 1} 条请求起始地址 {start} 越界（0..{modbus.REGISTER_COUNT - 1}）"
        if not 1 <= qty <= modbus.MAX_READ_QTY:
            return None, f"第 {i + 1} 条请求数量 {qty} 越界（1..{modbus.MAX_READ_QTY}）"
        if start + qty > modbus.REGISTER_COUNT:
            return None, f"第 {i + 1} 条请求结束地址 {start + qty} 超出读数区（共 {modbus.REGISTER_COUNT} 个寄存器）"
        reqs.append(ReadRequest(index=i, start=start, qty=qty))
    return reqs, None


def _enumerate_partitions(reqs: list[ReadRequest]) -> list[list[ReadFrame]]:
    """枚举一组请求的全部合法合并分区（按地址排序后切分）。"""
    if not reqs:
        return [[]]
    ordered = sorted(reqs, key=lambda r: (r.start, r.qty, r.index))
    results: list[list[ReadFrame]] = []

    def build(pos: int, frames: list[ReadFrame]) -> None:
        if pos == len(ordered):
            results.append(list(frames))
            return
        first = ordered[pos]
        for end in range(pos + 1, len(ordered) + 1):
            group = ordered[pos:end]
            last = group[-1]
            span = last.start + last.qty - first.start
            if span > modbus.MAX_READ_QTY:
                break  # 继续扩大只会让跨度更大
            frames.append(ReadFrame(
                start=first.start,
                qty=span,
                covers=[r.index for r in group],
            ))
            build(end, frames)
            frames.pop()

    build(0, [])
    return results


def _option_key(frames: list[ReadFrame]):
    rx = sum(f.rx_bytes for f in frames)
    tx = sum(f.tx_bytes for f in frames)
    return len(frames), tx + rx, tx, rx


def _best_partition(reqs: list[ReadRequest]) -> list[ReadFrame]:
    return min(_enumerate_partitions(reqs), key=_option_key)


def plan_batch(
    rows: list[dict],
    clear_position: int,
    include_clear: bool,
    max_frames: int,
    max_bytes: int,
) -> dict:
    """规划整批报文，返回可行方案或无解原因。"""
    try:
        clear_position = int(clear_position)
        max_frames = int(max_frames)
        max_bytes = int(max_bytes)
    except (TypeError, ValueError):
        return {"feasible": False,
                "reason": "清零位置、帧数上限、字节上限必须为整数",
                "frames": []}
    reqs, error = validate_requests(rows)
    if error:
        return {"feasible": False, "reason": error, "frames": []}

    n = len(reqs)
    if include_clear and not 0 <= clear_position <= n:
        return {"feasible": False,
                "reason": f"清零位置 {clear_position} 非法，应在 0..{n} 之间",
                "frames": []}
    if max_frames < 1 or max_bytes < 1:
        return {"feasible": False, "reason": "帧数上限和字节上限必须为正整数", "frames": []}

    pre = [r for r in reqs if r.index < clear_position] if include_clear else list(reqs)
    post = [r for r in reqs if r.index >= clear_position] if include_clear else []

    pre_options = _enumerate_partitions(pre)
    post_options = _enumerate_partitions(post)

    candidates = []
    for pre_frames in pre_options:
        for post_frames in post_options:
            frames: list[dict] = []
            for f in pre_frames:
                frames.append({"kind": "read", "start": f.start, "qty": f.qty,
                               "covers": list(f.covers),
                               "tx_bytes": f.tx_bytes, "rx_bytes": f.rx_bytes})
            if include_clear:
                frames.append({"kind": "clear",
                               "address": modbus.CLEAR_REGISTER, "value": 0,
                               "covers": [],
                               "tx_bytes": WRITE_TX, "rx_bytes": WRITE_RX})
            for f in post_frames:
                frames.append({"kind": "read", "start": f.start, "qty": f.qty,
                               "covers": list(f.covers),
                               "tx_bytes": f.tx_bytes, "rx_bytes": f.rx_bytes})

            tx = sum(f["tx_bytes"] for f in frames)
            rx = sum(f["rx_bytes"] for f in frames)
            candidates.append({
                "frames": frames,
                "request_frame_count": len(frames),
                "tx_bytes": tx,
                "rx_bytes": rx,
                "total_bytes": tx + rx,
                "pre_frame_count": len(pre_frames),
                "post_frame_count": len(post_frames),
            })

    candidates.sort(key=lambda c: (c["request_frame_count"], c["total_bytes"],
                                   c["tx_bytes"]))
    best = candidates[0]

    frame_overflow = best["request_frame_count"] > max_frames
    byte_overflow = best["total_bytes"] > max_bytes
    if frame_overflow or byte_overflow:
        reasons = []
        if frame_overflow:
            reasons.append(
                f"最少也需要 {best['request_frame_count']} 个请求帧"
                f"（上限 {max_frames}）")
        if byte_overflow:
            reasons.append(
                f"最少方案仍需收发 {best['total_bytes']} 字节"
                f"（上限 {max_bytes}）")
        return {
            "feasible": False,
            "reason": "；".join(reasons) + "，整批不发",
            "best_effort": {
                "request_frame_count": best["request_frame_count"],
                "tx_bytes": best["tx_bytes"],
                "rx_bytes": best["rx_bytes"],
                "total_bytes": best["total_bytes"],
            },
            "frames": [],
        }

    chosen = next(c for c in candidates
                  if c["request_frame_count"] <= max_frames
                  and c["total_bytes"] <= max_bytes)
    chosen["feasible"] = True
    chosen["reason"] = None
    chosen["max_frames"] = max_frames
    chosen["max_bytes"] = max_bytes
    return chosen
