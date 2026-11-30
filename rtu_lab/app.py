"""Flask 联调页：Modbus RTU 批次规划与实发入口。"""
from __future__ import annotations

import threading

from flask import Flask, jsonify, render_template, request

from .batch import BatchService
from .meter import SampleMeter
from .reread import RereadService


def create_app() -> Flask:
    app = Flask(__name__)
    meter = SampleMeter()
    service = BatchService(meter)
    reread_service = RereadService(meter)
    batch_lock = threading.Lock()

    @app.get("/")
    def index():
        return render_template("index.html")

    @app.get("/api/meter")
    def get_meter():
        return jsonify(meter.snapshot())

    @app.post("/api/meter/reset")
    def reset_meter():
        meter.reset_readings()
        return jsonify({"ok": True, "meter": meter.snapshot()})

    @app.post("/api/meter/no_reply")
    def set_no_reply():
        data = request.get_json(silent=True) or {}
        meter.set_no_reply(bool(data.get("no_reply", False)))
        return jsonify({"ok": True, "meter": meter.snapshot()})

    @app.post("/api/meter/fault")
    def set_fault():
        # 武装一次性首包故障：off/late/lost，仅对下一笔 FC03 生效
        data = request.get_json(silent=True) or {}
        try:
            meter.configure_fault(
                str(data.get("fault_mode", "off")),
                float(data.get("fault_delay", 0.0)),
            )
        except ValueError as exc:
            return jsonify({"ok": False, "reason": str(exc)}), 400
        return jsonify({"ok": True, "meter": meter.snapshot()})

    @app.post("/api/batch/plan")
    def plan_only():
        from .planner import plan_batch
        data = request.get_json(silent=True) or {}
        try:
            result = plan_batch(
                data.get("requests", []),
                int(data.get("clear_position", 0)),
                bool(data.get("include_clear", True)),
                int(data.get("max_frames", 0)),
                int(data.get("max_bytes", 0)),
            )
        except (TypeError, ValueError) as exc:
            return jsonify({"feasible": False,
                            "reason": f"参数格式错误：{exc}", "frames": []}), 400
        return jsonify(result)

    @app.post("/api/batch/run")
    def run_batch():
        data = request.get_json(silent=True) or {}
        with batch_lock:
            try:
                result = service.run(data)
            except ValueError as exc:
                return jsonify({"status": "error", "reason": str(exc)}), 400
        return jsonify(result)

    @app.post("/api/stop")
    def stop():
        # 预留：当前批次为同步执行，无独立任务句柄
        return jsonify({"ok": False, "reason": "当前为同步批次，无需停止"})

    @app.post("/api/reread/run")
    def run_reread():
        # 超时续读专窗：两笔 FC03 + 续读时限/字节上限 + 首包故障注入
        data = request.get_json(silent=True) or {}
        with batch_lock:
            result = reread_service.run(data)
        if result.get("status") == "error":
            return jsonify(result), 400
        return jsonify(result)

    return app
