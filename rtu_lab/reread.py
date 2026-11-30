"""超时续读执行服务。

场景：调试员在串口联调页填两笔 FC03（起址/数量），并给“续读”配置时限与
收发字节上限。样例表经伪终端模拟首包迟到或丢失，主站只预先知道迟到包的
最晚到达时刻（late_deadline，自首读发出起算）。

执行规则（对应需求）：
- 首读在应答超时内未取齐即记失败，续读时限从首读超时这一刻起算；
- 风险窗（首包仍可能到达的时刻，即 late_deadline）之内，只能发“应答长度
  与首读不同”的续读，靠长度在字节流中区分迟到首包与续读应答；
- 没有不同长度的合法续读时，先等过风险窗、清空迟到首包再发等长续读；
- 续读最多发一帧，允许顺带读相邻寄存器，但必须覆盖两笔请求的并集区间；
- 等待占用续读时限；字节上限只计这笔续读自身的收发（首读不计入）；
- 两项限额内取齐指定区间则按两笔请求分别切片返回实收值，否则给出原因；
- 所有实际收发时刻、迟到/丢弃包、续读用量逐事件记录。
"""
from __future__ import annotations

import time
from dataclasses import dataclass

from . import modbus
from .meter import SampleMeter

# 续读帧 TX 固定 8 字节（FC03 请求）
_REREAD_TX = 8
# 两次读取动作之间的软件静默，给从站线程留处理时间
_GAP = 0.02
# 本地伪终端上一收一发的最小时间预算（保守值，实测远小于此）
_MIN_EXCHANGE_SECONDS = 0.05
# 帧间静默判定：两次读到数据之间空这么久，视为两帧的边界
# （从站每帧发出后固定静默 50ms，取其一半以下）
_FRAME_IDLE = 0.02


@dataclass
class _Event:
    t: float                 # 相对 t0 的秒数
    name: str
    detail: str = ""
    wall: str = ""
    tx_hex: str = ""
    rx_hex: str = ""
    tx_bytes: int = 0
    rx_bytes: int = 0

    def as_dict(self) -> dict:
        return {k: v for k, v in self.__dict__.items()}


class RereadService:
    def __init__(self, meter: SampleMeter):
        self.meter = meter
        self.port = meter.port

    # ------------------------------------------------------------------
    # 入口
    # ------------------------------------------------------------------
    def run(self, payload: dict) -> dict:
        try:
            req1, req2, cfg = self._parse_payload(payload)
        except ValueError as exc:
            return {"status": "error", "reason": str(exc),
                    "readings": [], "events": [], "late_frames": [],
                    "usage": None}

        # 重填读数、武装一次性首包故障、清空串口残留
        self.meter.reset_readings()
        self.meter.configure_fault(cfg["fault_mode"], cfg["fault_delay"])
        self.port.reset_input_buffer()

        t0 = time.monotonic()
        events: list[_Event] = []

        def log(name: str, detail: str = "", **kw) -> _Event:
            ev = _Event(t=round(time.monotonic() - t0, 4), name=name,
                        detail=detail,
                        wall=time.strftime("%H:%M:%S") +
                             f".{int((time.time() % 1) * 1000):03d}", **kw)
            events.append(ev)
            return ev

        # ---- 阶段 1：首读（第一笔 FC03），带应答超时 ----------------
        first_frame = modbus.build_read_request(
            self.meter.slave_id, req1["start"], req1["qty"])
        first_resp_len = modbus.read_response_length(first_frame)
        self.port.write(first_frame)
        log("first_tx", f"首读 FC03 起址{req1['start']} 数量{req1['qty']}",
            tx_hex=first_frame.hex(" ").upper(), tx_bytes=len(first_frame))

        t_first_sent = time.monotonic()
        raw1, _ = self._read_until_len(first_resp_len,
                                       t_first_sent + cfg["first_timeout"])
        if raw1 is not None:
            parsed1 = modbus.parse_response(raw1)
            log("first_rx", "首读按时到达", rx_hex=raw1.hex(" ").upper(),
                rx_bytes=len(raw1))
            # 首读成功：不走续读，第二笔按普通读取实发（各认各的应答）
            time.sleep(_GAP)
            second = self._plain_read(req2, t0, events, cfg["first_timeout"])
            first_values = (list(parsed1.values)
                            if isinstance(parsed1, modbus.ReadResponse)
                            and len(parsed1.values) == req1["qty"] else [])
            readings = [
                {"request_index": 1, "start": req1["start"], "qty": req1["qty"],
                 "values": first_values, "source": "first",
                 "status": "ok" if first_values else "bad_frame"},
                {"request_index": 2, "start": req2["start"], "qty": req2["qty"],
                 "values": second["values"], "source": "second",
                 "status": second["status"]},
            ]
            return self._result("first_ok", readings, events, cfg,
                                detail="首读按时应答，未触发续读")

        t_to = time.monotonic()  # 首读超时时刻：续读时限从这里起算
        log("first_timeout",
            f"首读 {cfg['first_timeout']:.2f}s 内无完整应答，记失败；"
            f"续读时限从此刻起算")

        # ---- 阶段 2：选择续读帧 --------------------------------------
        union_start = min(req1["start"], req2["start"])
        union_end = max(req1["start"] + req1["qty"],
                        req2["start"] + req2["qty"])
        min_qty = union_end - union_start
        if min_qty > modbus.MAX_READ_QTY:
            return self._fail(
                events, cfg,
                f"两笔请求并集跨度 {min_qty} 个寄存器，超出单帧 16 个上限，"
                "而续读最多只能发一帧，无法取齐指定区间", t0)

        diff_candidate = self._find_different_length_candidate(
            union_start, min_qty, req1["qty"])
        equal_candidate = (union_start, min_qty)
        # 等长续读的应答长度与首读相同，风险窗内禁止发送
        equal_resp_len = 5 + 2 * min_qty
        diff_resp_len = (5 + 2 * diff_candidate[1]
                         if diff_candidate else None)

        reread_start = reread_qty = None
        late_before: list[dict] = []
        # ---- 阶段 3：风险窗内的续读决策 ------------------------------
        risk_end = t_first_sent + cfg["late_deadline"]
        if diff_candidate is not None:
            need = _REREAD_TX + diff_resp_len
            if need > cfg["reread_bytes"]:
                return self._fail(
                    events, cfg,
                    f"风险窗内只允许不同应答长度的续读，最小也要收发 {need} 字节"
                    f"（续读字节上限 {cfg['reread_bytes']}），放弃发送", t0)
            # 等待也占用续读时限：此刻距超时点已耗时长，再预留一收一发的预算
            already = time.monotonic() - t_to
            if already + _MIN_EXCHANGE_SECONDS > cfg["reread_seconds"]:
                return self._fail(
                    events, cfg,
                    f"续读时限仅剩 {max(0, cfg['reread_seconds'] - already):.3f}s，"
                    "不足以完成不同长度续读的一收一发（等待也占用时限）", t0)
            # 风险仍在但应答长度不同：可立即发，靠长度区分迟到首包
            reread_start, reread_qty = diff_candidate
            log("reread_decision",
                f"首包最晚 {cfg['late_deadline']:.2f}s 仍可能到达，"
                f"改发不同应答长度续读：起址{reread_start} 数量{reread_qty}"
                f"（应答 {diff_resp_len} 字节 ≠ 首读 {first_resp_len} 字节）")
        else:
            # 无不同长度合法续读：必须等过风险窗，先清空迟到首包
            log("reread_wait",
                f"不存在应答长度不同的合法续读，等待至首包最晚到达时刻 "
                f"{cfg['late_deadline']:.2f}s 后再发等长续读")
            wait_budget_end = t_to + cfg["reread_seconds"]
            drained, reached_risk_end = self._drain_until(
                risk_end, wait_budget_end, t0, events,
                first_resp_len=first_resp_len)
            for f in drained:
                log("late_dropped",
                    "迟到的首读应答已丢弃（不与续读应答混用）",
                    rx_hex=f["hex"], rx_bytes=f["len"])
                late_before.append(f)
            if not reached_risk_end:
                return self._fail(
                    events, cfg,
                    "等待首包最晚到达时刻已用尽续读时限，未发续读", t0)
            need = _REREAD_TX + equal_resp_len
            if need > cfg["reread_bytes"]:
                return self._fail(
                    events, cfg,
                    f"等长续读需收发 {need} 字节（续读字节上限 "
                    f"{cfg['reread_bytes']}），放弃发送", t0)
            if time.monotonic() - t_to > cfg["reread_seconds"]:
                return self._fail(events, cfg,
                                  "等待首包最晚到达已用尽续读时限，未发续读", t0)
            reread_start, reread_qty = equal_candidate
            log("reread_decision",
                f"风险已解除，发等长续读：起址{reread_start} 数量{reread_qty}")

        # ---- 阶段 4：发续读（最多一帧）并收应答 ----------------------
        reread_frame = modbus.build_read_request(
            self.meter.slave_id, reread_start, reread_qty)
        reread_resp_len = modbus.read_response_length(reread_frame)
        self.port.write(reread_frame)
        t_reread_sent = time.monotonic()
        log("reread_tx",
            f"续读 FC03 起址{reread_start} 数量{reread_qty}（覆盖两笔请求并集）",
            tx_hex=reread_frame.hex(" ").upper(), tx_bytes=len(reread_frame))

        # 续读收包截止：只受续读时限约束，从首读超时点 t_to 起算
        # （等待也占用该时限）；不再叠加首读超时长度，避免过早放弃。
        deadline = t_to + cfg["reread_seconds"]
        # 按帧间静默 + 已知帧长把字节流切成帧，再用应答长度甄别迟到首包与续读应答
        known_lens = tuple(sorted({first_resp_len, reread_resp_len}))
        chunks = self._collect_idle_frames(
            deadline, known_lens, target_len=reread_resp_len)
        raw = None
        for chunk in chunks:
            if len(chunk) == first_resp_len and first_resp_len != reread_resp_len:
                log("late_dropped",
                    "迟到的首读应答已丢弃（帧间静默分帧 + 长度甄别，不与续读混用）",
                    rx_hex=chunk.hex(" ").upper(), rx_bytes=len(chunk))
                late_before.append({"hex": chunk.hex(" ").upper(),
                                    "len": len(chunk),
                                    "valid": modbus.parse_response(chunk) is not None})
            elif len(chunk) == reread_resp_len and raw is None:
                raw = chunk
            else:
                # 既不是首读长度也不是续读长度（或等长路径里的多余帧）：
                # 等长路径在风险窗后理论上不会再有迟到包，这里防御性丢弃
                log("late_dropped",
                    f"收到 {len(chunk)} 字节的非预期帧，按迟到/杂散帧丢弃",
                    rx_hex=chunk.hex(" ").upper(), rx_bytes=len(chunk))
                late_before.append({"hex": chunk.hex(" ").upper(),
                                    "len": len(chunk),
                                    "valid": modbus.parse_response(chunk) is not None})

        if raw is None:
            return self._fail(
                events, cfg,
                "续读已发但在续读时限内未收齐应答（等待占用时限）", t0,
                reread_frame=reread_frame)

        parsed = modbus.parse_response(raw)
        if not isinstance(parsed, modbus.ReadResponse) \
                or len(parsed.values) != reread_qty:
            log("reread_bad", "续读应答 CRC/结构非法或与请求不匹配",
                rx_hex=raw.hex(" ").upper(), rx_bytes=len(raw))
            return self._fail(events, cfg, "续读应答非法，无法取齐指定区间", t0,
                              reread_frame=reread_frame)
        log("reread_rx", f"续读实收 {reread_qty} 个寄存器",
            rx_hex=raw.hex(" ").upper(), rx_bytes=len(raw))

        # 续读应答已到手，但迟到首包最晚可能在 late_deadline 才到：继续守到
        # 该时刻（同样受续读时限约束），把后到的迟到包抓出来丢弃并标明。
        tail_end = min(t_first_sent + cfg["late_deadline"],
                       t_to + cfg["reread_seconds"])
        if time.monotonic() < tail_end:
            for chunk in self._collect_idle_frames(
                    tail_end, (first_resp_len, reread_resp_len),
                    target_len=first_resp_len):
                if len(chunk) == first_resp_len:
                    log("late_dropped",
                        "迟到的首读应答在续读完成后到达，按长度甄别后丢弃",
                        rx_hex=chunk.hex(" ").upper(), rx_bytes=len(chunk))
                    late_before.append(
                        {"hex": chunk.hex(" ").upper(), "len": len(chunk),
                         "valid": modbus.parse_response(chunk) is not None})

        reread_values = list(parsed.values)

        def slice_of(req: dict) -> list[int]:
            offset = req["start"] - reread_start
            return list(reread_values[offset:offset + req["qty"]])

        readings = [
            {"request_index": 1, "start": req1["start"], "qty": req1["qty"],
             "values": slice_of(req1), "source": "reread", "status": "ok"},
            {"request_index": 2, "start": req2["start"], "qty": req2["qty"],
             "values": slice_of(req2), "source": "reread", "status": "ok"},
        ]
        reread_bytes = len(reread_frame) + len(raw)
        reread_elapsed = round(time.monotonic() - t_to, 4)
        usage = {
            "reread_sent": True,
            "reread_start": reread_start,
            "reread_qty": reread_qty,
            "reread_tx_bytes": len(reread_frame),
            "reread_rx_bytes": len(raw),
            "reread_bytes": reread_bytes,
            "reread_bytes_limit": cfg["reread_bytes"],
            "reread_elapsed_seconds": reread_elapsed,
            "reread_seconds_limit": cfg["reread_seconds"],
            "late_frames_dropped": len(late_before),
            "within_limits": (reread_bytes <= cfg["reread_bytes"]
                              and reread_elapsed <= cfg["reread_seconds"]),
        }
        return self._result(
            "reread_ok", readings, events, cfg,
            detail="续读在两项限额内取齐两笔请求的指定区间",
            usage=usage, late_frames=late_before)

    # ------------------------------------------------------------------
    # 普通 FC03（首读成功路径的第二笔）
    # ------------------------------------------------------------------
    def _plain_read(self, req: dict, t0: float, events: list[_Event],
                    read_timeout: float) -> dict:
        frame = modbus.build_read_request(
            self.meter.slave_id, req["start"], req["qty"])
        expected = modbus.read_response_length(frame)
        self.port.write(frame)
        events.append(_Event(
            t=round(time.monotonic() - t0, 4), name="second_tx",
            detail=f"第二笔 FC03 起址{req['start']} 数量{req['qty']}",
            wall=time.strftime("%H:%M:%S") +
                 f".{int((time.time() % 1) * 1000):03d}",
            tx_hex=frame.hex(" ").upper(), tx_bytes=len(frame)))
        # 同样按静默/长度分帧，只认自己这笔长度的应答，其余帧丢弃
        chunks = self._collect_idle_frames(
            time.monotonic() + read_timeout, (expected,),
            target_len=expected)
        raw = next((c for c in chunks if len(c) == expected), None)
        if raw is None:
            events.append(_Event(
                t=round(time.monotonic() - t0, 4), name="second_timeout",
                detail="第二笔读取超时或未收到长度匹配的应答"))
            return {"status": "timeout", "values": []}
        parsed = modbus.parse_response(raw)
        events.append(_Event(
            t=round(time.monotonic() - t0, 4), name="second_rx",
            detail="第二笔应答到达", rx_hex=raw.hex(" ").upper(),
            rx_bytes=len(raw),
            wall=time.strftime("%H:%M:%S") +
                 f".{int((time.time() % 1) * 1000):03d}"))
        values = list(parsed.values) if isinstance(parsed, modbus.ReadResponse) \
            and len(parsed.values) == req["qty"] else []
        return {"status": "ok" if values else "bad_frame", "values": values}

    # ------------------------------------------------------------------
    # 串口原语
    # ------------------------------------------------------------------
    def _read_until_len(self, n: int, deadline: float
                        ) -> tuple[bytes | None, float | None]:
        """读到恰好 n 字节或超时；返回 (数据, 收齐时刻)。超时不完整返 None。

        专用于“线路上只可能有一帧”的首读；多帧并存场景用
        _collect_idle_frames 按帧间静默分帧。
        """
        buf = bytearray()
        while len(buf) < n:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None, None
            self.port.timeout = min(remaining, 0.2)
            try:
                chunk = self.port.read(n - len(buf))
            except OSError:
                return None, None
            if chunk:
                buf.extend(chunk)
        return bytes(buf), time.monotonic()

    def _collect_idle_frames(self, deadline: float,
                             expected_lens: tuple[int, ...] = (),
                             target_len: int | None = None
                             ) -> list[bytes]:
        """把字节流重组为帧，直到 deadline 立即返回，或目标帧已收齐提前返回。

        组合使用两道判据：
        1. 已知帧长（Modbus FC03 应答长度由请求数量唯一确定）——用完整缓冲做
           长度匹配，能正确处理背靠背到达的多帧，不会把一帧按别帧长度切碎；
        2. 帧间静默——两帧间从站固定静默 50ms，空闲超过 _FRAME_IDLE 时把
           无法匹配任何已知长度的残余字节单独封口（迟到包的碎片/杂散字节）。
        给出 target_len 时，一旦重组出该长度且 CRC 合法的帧就立即返回，
        不空等到 deadline（等待也占用时限，能早走就早走）。
        """
        ordered = sorted(expected_lens)
        frames: list[bytes] = []
        buf = bytearray()
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            self.port.timeout = min(_FRAME_IDLE, max(0.0, remaining))
            try:
                chunk = self.port.read(4096)
            except OSError:
                break
            if chunk:
                buf.extend(chunk)
                buf = self._reassemble(bytes(buf), ordered, frames)
                if target_len is not None and any(
                        len(f) == target_len
                        and modbus.parse_response(f) is not None
                        for f in frames):
                    return frames
                continue
            # 空闲：到 deadline 立即退出；否则把无法成帧的残余按碎片封口
            if time.monotonic() >= deadline:
                break
            if buf:
                frames.append(bytes(buf))
                buf = bytearray()
        if buf:
            frames.append(bytes(buf))
        return frames

    @staticmethod
    def _reassemble(buf: bytes, ordered_lens: list[int],
                    out: list) -> bytearray:
        """用完整缓冲做长度匹配，切出所有已知长度的帧，返回残余字节。

        从缓冲起点尝试各已知长度：取“缓冲能容纳的最短已知长度”，但仅当它
        真的是一帧（CRC/结构合法，或恰好等于缓冲长度）时才切出，避免把更长
        的帧按短长度误切。无法判定的前缀保留到下次 read 或静默封口。
        """
        pos = 0
        n = len(buf)
        while pos < n:
            remaining = n - pos
            candidates = [L for L in ordered_lens if L <= remaining]
            if not candidates:
                break  # 字节还不够任何已知帧，等后续字节
            # 优先匹配能整除/贴合的长度：若某长度恰好等于剩余，直接成帧
            exact = next((L for L in candidates if L == remaining), None)
            if exact is not None:
                out.append(buf[pos:pos + exact])
                pos += exact
                continue
            # 多个已知长度都能容纳：用 CRC 合法性决定哪个才是真正的帧边界
            chosen = next((L for L in candidates
                           if modbus.parse_response(buf[pos:pos + L]) is not None),
                          None)
            if chosen is None:
                break  # 现有字节无法确认边界，等待更多字节或静默封口
            out.append(buf[pos:pos + chosen])
            pos += chosen
        return bytearray(buf[pos:])

    def _drain_until(self, risk_end: float, budget_end: float, t0: float,
                     events: list[_Event],
                     first_resp_len: int) -> tuple[list[dict], bool]:
        """阻塞等到风险窗结束，按静默分帧收集迟到首包；等待同样占用续读时限。

        返回 (迟到帧列表, 是否成功等到风险窗结束)。续读时限先耗尽则 False，
        调用方按“等待占用时限”记失败。
        """
        end = min(risk_end, budget_end)
        chunks = self._collect_idle_frames(end, (first_resp_len,))
        frames: list[dict] = []
        for chunk in chunks:
            if len(chunk) != first_resp_len:
                events.append(_Event(
                    t=round(time.monotonic() - t0, 4), name="late_partial",
                    detail=f"等待期收到 {len(chunk)} 字节的非完整/非预期数据，"
                           "按丢弃处理",
                    rx_hex=chunk.hex(" ").upper(), rx_bytes=len(chunk)))
                continue
            frames.append({"hex": chunk.hex(" ").upper(), "len": len(chunk),
                           "valid": modbus.parse_response(chunk) is not None})
        return frames, time.monotonic() >= risk_end

    # ------------------------------------------------------------------
    # 规划辅助
    # ------------------------------------------------------------------
    def _find_different_length_candidate(
            self, union_start: int, min_qty: int,
            first_qty: int) -> tuple[int, int] | None:
        """找应答长度与首读不同的合法续读（覆盖并集，跨度 ≤16，顺带相邻寄存器）。

        优先最小跨度；同跨度优先右侧扩展（不动并集首址），再考虑左侧扩展。
        """
        candidates: list[tuple[int, int, int]] = []
        for qty in range(min_qty, modbus.MAX_READ_QTY + 1):
            if qty == first_qty:
                continue  # 应答长度与首读相同，风险窗内禁用
            # 起点可在 [union_start-(qty-min_qty), union_start] 间滑动
            min_start = max(0, union_start - (qty - min_qty))
            for start in range(union_start, min_start - 1, -1):
                if start + qty <= modbus.REGISTER_COUNT:
                    # 排序键：跨度最小 -> 扩展量最小 -> 尽量右扩（起点大）
                    candidates.append((qty, qty - min_qty, -start, start))
                    break  # 每个 qty 只取最靠右的合法起点
        if not candidates:
            return None
        qty, _, _, start = min(candidates)
        return start, qty

    # ------------------------------------------------------------------
    # 结果组装
    # ------------------------------------------------------------------
    def _result(self, status: str, readings: list[dict], events: list[_Event],
                cfg: dict, detail: str, usage: dict | None = None,
                late_frames: list[dict] | None = None) -> dict:
        return {
            "status": status,
            "reason": detail,
            "readings": readings,
            "events": [e.as_dict() for e in events],
            "late_frames": late_frames or [],
            "usage": usage,
            "config": {k: v for k, v in cfg.items()},
            "meter": self.meter.snapshot(),
        }

    def _fail(self, events: list[_Event], cfg: dict, reason: str,
              t0: float, reread_frame: bytes | None = None) -> dict:
        log = _Event(t=round(time.monotonic() - t0, 4), name="reread_failed",
                     detail=reason,
                     wall=time.strftime("%H:%M:%S") +
                          f".{int((time.time() % 1) * 1000):03d}",
                     tx_hex=(reread_frame or b"").hex(" ").upper(),
                     tx_bytes=len(reread_frame) if reread_frame else 0)
        events.append(log)
        # 统计本次续读实际用量（可能未发或发了但没收齐）
        sent = reread_frame is not None
        return {
            "status": "reread_failed",
            "reason": reason,
            "readings": [],
            "events": [e.as_dict() for e in events],
            "late_frames": [],
            "usage": {
                "reread_sent": sent,
                "reread_tx_bytes": len(reread_frame) if sent else 0,
                "reread_rx_bytes": 0,
                "reread_bytes": len(reread_frame) if sent else 0,
                "reread_bytes_limit": cfg["reread_bytes"],
                "reread_elapsed_seconds": None,
                "reread_seconds_limit": cfg["reread_seconds"],
                "late_frames_dropped": sum(
                    1 for e in events if e.name == "late_dropped"),
                "within_limits": False,
            },
            "config": {k: v for k, v in cfg.items()},
            "meter": self.meter.snapshot(),
        }

    # ------------------------------------------------------------------
    def _parse_payload(self, payload: dict) -> tuple[dict, dict, dict]:
        rows = payload.get("requests", [])
        if not isinstance(rows, list) or len(rows) != 2:
            raise ValueError("超时续读需要恰好两笔 FC03 请求")
        reqs: list[dict] = []
        for i, row in enumerate(rows, start=1):
            if not isinstance(row, dict):
                raise ValueError(f"第 {i} 笔请求格式错误")
            try:
                start = int(row.get("start"))
                qty = int(row.get("qty"))
            except (TypeError, ValueError):
                raise ValueError(f"第 {i} 笔请求的起址或数量不是整数")
            if not 0 <= start < modbus.REGISTER_COUNT:
                raise ValueError(f"第 {i} 笔请求起址 {start} 越界（0..63）")
            if not 1 <= qty <= modbus.MAX_READ_QTY:
                raise ValueError(f"第 {i} 笔请求数量 {qty} 越界（1..16）")
            if start + qty > modbus.REGISTER_COUNT:
                raise ValueError(f"第 {i} 笔请求超出 64 个读数寄存器")
            reqs.append({"start": start, "qty": qty})

        def num(key, lo=None, positive=False):
            try:
                v = float(payload[key])
            except (KeyError, TypeError, ValueError):
                raise ValueError(f"参数 {key} 缺失或不是数字")
            if positive and v <= 0:
                raise ValueError(f"参数 {key} 必须为正数")
            if lo is not None and v < lo:
                raise ValueError(f"参数 {key} 不能小于 {lo}")
            return v

        first_timeout = num("first_timeout", positive=True)
        reread_seconds = num("reread_seconds", positive=True)
        reread_bytes = int(num("reread_bytes", positive=True))
        late_deadline = num("late_deadline", positive=True)
        if late_deadline < first_timeout:
            raise ValueError("迟到包最晚到达时刻不能早于首读应答超时"
                             "（否则首包不可能在首读超时后到达）")
        fault_mode = str(payload.get("fault_mode", "off"))
        if fault_mode not in ("off", "late", "lost"):
            raise ValueError("fault_mode 只能是 off/late/lost")
        fault_delay = num("fault_delay", lo=0.0)
        if fault_mode == "late" and fault_delay <= 0:
            raise ValueError("首包迟到模式需要给出大于 0 的故障延迟")
        return reqs[0], reqs[1], {
            "first_timeout": first_timeout,
            "reread_seconds": reread_seconds,
            "reread_bytes": reread_bytes,
            "late_deadline": late_deadline,
            "fault_mode": fault_mode,
            "fault_delay": fault_delay,
        }
