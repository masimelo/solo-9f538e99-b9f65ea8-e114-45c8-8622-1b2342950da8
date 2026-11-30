"""批次执行服务：按可行方案经串口实发 Modbus RTU 报文并逐帧记录。"""
from __future__ import annotations

import time

from . import modbus
from .meter import SampleMeter
from .planner import plan_batch

_INTER_FRAME_DELAY = 0.02  # 帧间静默，给从站留出处理时间


class BatchService:
    def __init__(self, meter: SampleMeter):
        self.meter = meter
        self.port = meter.port

    def run(self, payload: dict) -> dict:
        rows = payload.get("requests", [])
        include_clear = bool(payload.get("include_clear", True))
        clear_position = int(payload.get("clear_position", 0))
        max_frames = int(payload.get("max_frames", 0))
        max_bytes = int(payload.get("max_bytes", 0))
        timeout = float(payload.get("timeout", 0.6))
        self.port.timeout = max(0.1, timeout)

        # 先规划，无解则整批不发（不触碰串口、不重置表内读数）
        try:
            plan = plan_batch(rows, clear_position, include_clear,
                              max_frames, max_bytes)
        except (TypeError, ValueError) as exc:
            return {"status": "error", "reason": f"参数格式错误：{exc}",
                    "plan": None, "frames": [], "readings": [], "summary": None}
        if not plan["feasible"]:
            return {"status": "infeasible", "plan": plan,
                    "frames": [], "readings": [], "summary": None}

        # 可行：每批开始重填非零读数，并应用无回执开关
        self.meter.set_no_reply(bool(payload.get("no_reply", False)))
        # 解除可能尚未触发的首包故障武装：普通批次只认自己的应答，
        # 不允许续读专窗遗留的故障注入影响本批
        self.meter.disarm_fault()
        self.meter.reset_readings()
        self.port.reset_input_buffer()

        records: list[dict] = []
        readings: list[dict] = []
        tx_total = rx_total = 0
        seq = 0
        clear_unconfirmed = False
        stopped_early = False

        for step in plan["frames"]:
            seq += 1
            if clear_unconfirmed:
                # 清零未确认：后续读取停发
                stopped_early = True
                records.append({
                    "seq": seq, "kind": step["kind"],
                    "start": step.get("start"), "qty": step.get("qty"),
                    "covers": step.get("covers", []),
                    "status": "skipped",
                    "detail": "清零命令未确认，后续读取停止下发",
                    "tx_hex": "", "rx_hex": "",
                    "tx_bytes": 0, "rx_bytes": 0, "values": None,
                })
                continue

            if step["kind"] == "clear":
                rec, unconfirmed = self._do_clear(seq, step)
                clear_unconfirmed = unconfirmed
            else:
                rec = self._do_read(seq, step)
                for req_index in step["covers"]:
                    row = rows[req_index]
                    offset = int(row["start"]) - step["start"]
                    values = rec["values"] or []
                    readings.append({
                        "request_index": req_index + 1,
                        "start": int(row["start"]),
                        "qty": int(row["qty"]),
                        "frame_seq": seq,
                        "values": list(values[offset:offset + int(row["qty"])]),
                        "status": rec["status"],
                    })
            records.append(rec)
            tx_total += rec["tx_bytes"]
            rx_total += rec["rx_bytes"]
            time.sleep(_INTER_FRAME_DELAY)

        meter_snapshot = self.meter.snapshot()
        summary = {
            "request_frame_count": plan["request_frame_count"],
            "frames_sent": sum(1 for r in records if r["tx_bytes"] > 0),
            "frames_skipped": sum(1 for r in records if r["status"] == "skipped"),
            "tx_bytes": tx_total,
            "rx_bytes": rx_total,
            "total_bytes": tx_total + rx_total,
            "max_frames": max_frames,
            "max_bytes": max_bytes,
            "clear_unconfirmed": clear_unconfirmed,
            "stopped_early": stopped_early,
            "meter_cleared": meter_snapshot["cleared"],
            "within_limits": (
                tx_total + rx_total <= max_bytes
                and sum(1 for r in records if r["tx_bytes"] > 0) <= max_frames
            ),
        }
        status = "clear_unconfirmed" if clear_unconfirmed else "completed"
        return {
            "status": status,
            "plan": plan,
            "frames": records,
            "readings": readings,
            "summary": summary,
            "meter": meter_snapshot,
        }

    # ------------------------------------------------------------------
    def _do_read(self, seq: int, step: dict) -> dict:
        frame = modbus.build_read_request(
            self.meter.slave_id, step["start"], step["qty"])
        self.port.write(frame)
        expected = modbus.read_response_length(frame)
        raw = self.port.read(expected)
        return self._record_response(seq, "read", step, frame, raw)

    def _do_clear(self, seq: int, step: dict) -> tuple[dict, bool]:
        frame = modbus.build_write_request(
            self.meter.slave_id, step["address"], step["value"])
        self.port.write(frame)
        raw = self.port.read(8)  # FC06 应答固定 8 字节
        rec = self._record_response(seq, "clear", step, frame, raw)
        return rec, rec["status"] == "timeout"

    def _record_response(self, seq: int, kind: str, step: dict,
                         frame: bytes, raw: bytes) -> dict:
        base = {
            "seq": seq, "kind": kind,
            "start": step.get("start"), "qty": step.get("qty"),
            "covers": step.get("covers", []),
            "tx_hex": frame.hex(" ").upper(),
            "tx_bytes": len(frame),
        }
        if not raw:
            return {**base, "rx_hex": "", "rx_bytes": 0,
                    "status": "timeout",
                    "detail": "等待应答超时（从站无回执）", "values": None}

        parsed = modbus.parse_response(raw)
        if parsed is None:
            return {**base, "rx_hex": raw.hex(" ").upper(), "rx_bytes": len(raw),
                    "status": "bad_frame",
                    "detail": "应答 CRC 错误或报文结构非法", "values": None}

        if isinstance(parsed, modbus.ExceptionResponse):
            return {**base, "rx_hex": raw.hex(" ").upper(), "rx_bytes": len(raw),
                    "status": "exception",
                    "detail": f"从站异常应答，异常码 0x{parsed.code:02X}",
                    "values": None}

        if kind == "read":
            if not isinstance(parsed, modbus.ReadResponse) or \
                    len(parsed.values) != step["qty"]:
                return {**base, "rx_hex": raw.hex(" ").upper(),
                        "rx_bytes": len(raw), "status": "bad_frame",
                        "detail": "应答与请求不匹配", "values": None}
            return {**base, "rx_hex": raw.hex(" ").upper(),
                    "rx_bytes": len(raw), "status": "ok",
                    "detail": f"实收 {len(parsed.values)} 个寄存器",
                    "values": list(parsed.values)}

        # FC06 回执
        if not isinstance(parsed, modbus.WriteResponse):
            return {**base, "rx_hex": raw.hex(" ").upper(),
                    "rx_bytes": len(raw), "status": "bad_frame",
                    "detail": "FC06 应答类型不匹配", "values": None}
        return {**base, "rx_hex": raw.hex(" ").upper(),
                "rx_bytes": len(raw), "status": "ok",
                "detail": "清零命令已确认，读数区已置零", "values": None}
