"""超时续读测试：首包迟到/丢失、长度甄别、等长等待、两项限额与批次隔离。

全部经伪终端真实收发 RTU 报文，不使用 mock 串口。
"""
import time
import unittest

from rtu_lab.app import create_app
from rtu_lab.batch import BatchService
from rtu_lab.meter import SampleMeter
from rtu_lab.reread import RereadService


def payload(**over):
    p = {
        "requests": [{"start": 0, "qty": 4}, {"start": 10, "qty": 2}],
        "first_timeout": 0.4,
        "reread_seconds": 2.0,
        "reread_bytes": 80,
        "late_deadline": 1.2,
        "fault_mode": "off",
        "fault_delay": 0.0,
    }
    p.update(over)
    return p


class RereadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.meter = SampleMeter()
        cls.svc = RereadService(cls.meter)

    @classmethod
    def tearDownClass(cls):
        cls.meter.close()

    def setUp(self):
        self.meter.set_no_reply(False)
        self.meter.reset_readings()
        time.sleep(0.03)

    # ------------------------------------------------------------------
    def test_01_first_packet_lost_then_reread_covers_union(self):
        """首包丢失：续读一帧覆盖两笔并集，按偏移切片返回各自实收值。"""
        res = self.svc.run(payload(fault_mode="lost"))
        self.assertEqual(res["status"], "reread_ok")
        self.assertEqual(len(res["readings"]), 2)
        r1, r2 = res["readings"]
        # 读数(i) = (i+1)*100
        self.assertEqual(r1["values"], [100, 200, 300, 400])
        self.assertEqual(r2["values"], [1100, 1200])
        self.assertTrue(all(r["source"] == "reread" for r in res["readings"]))
        # 续读最多一帧
        tx = [e for e in res["events"] if e["name"] == "reread_tx"]
        self.assertEqual(len(tx), 1)
        # 字节上限只算续读自身：TX 8 + 应答（5+2*12=29）= 37
        usage = res["usage"]
        self.assertEqual(usage["reread_tx_bytes"], 8)
        self.assertEqual(usage["reread_bytes"], 37)
        self.assertTrue(usage["within_limits"])
        self.assertEqual(usage["late_frames_dropped"], 0)
        # 从站侧确认首包故障已一次性消费
        self.assertEqual(self.meter.snapshot()["lost_injected"], 1)
        self.assertEqual(self.meter.snapshot()["fault_mode"], "off")

    def test_02_late_packet_after_reread_is_dropped_and_marked(self):
        """迟到包在续读应答之后到达：续读成功，迟到包被丢弃并标明。"""
        res = self.svc.run(payload(fault_mode="late", fault_delay=1.1))
        self.assertEqual(res["status"], "reread_ok")
        # 续读应答先收齐
        rx_events = [e for e in res["events"] if e["name"] == "reread_rx"]
        self.assertEqual(len(rx_events), 1)
        # 存在被标记丢弃的迟到包
        dropped = [e for e in res["events"] if e["name"] == "late_dropped"]
        self.assertEqual(len(dropped), 1)
        self.assertEqual(dropped[0]["rx_bytes"], 13)  # 首读 qty4 -> 13 字节
        self.assertEqual(res["usage"]["late_frames_dropped"], 1)
        # 迟到包长度（13）与续读应答长度（29）不同，靠长度甄别
        self.assertEqual(self.meter.snapshot()["late_injected"], 1)

    def test_03_late_packet_before_reread_is_separated_by_length(self):
        """迟到包先于续读应答到达：静默+长度分帧，不把两帧混淆。"""
        res = self.svc.run(payload(fault_mode="late", fault_delay=0.55))
        self.assertEqual(res["status"], "reread_ok")
        dropped = [e for e in res["events"] if e["name"] == "late_dropped"]
        self.assertEqual(len(dropped), 1)
        rx = next(e for e in res["events"] if e["name"] == "reread_rx")
        self.assertEqual(rx["rx_bytes"], 29)  # 续读 qty12 应答完整 29 字节
        # 实收值仍正确，未被 13 字节迟到包污染
        self.assertEqual(res["readings"][0]["values"], [100, 200, 300, 400])

    def test_04_different_length_required_within_risk_window(self):
        """风险窗内只能发应答长度与首读不同的续读（本用例选 qty12 ≠ 首读 qty4）。"""
        res = self.svc.run(payload(fault_mode="lost"))
        decision = next(e for e in res["events"]
                        if e["name"] == "reread_decision")
        self.assertIn("不同应答长度", decision["detail"])
        self.assertEqual(res["usage"]["reread_qty"], 12)
        self.assertNotEqual(12, 4)

    def test_05_equal_length_waits_until_risk_window_ends(self):
        """无不同长度候选（跨度 16 封顶）：等过最晚到达时刻再发等长续读。"""
        p = payload(requests=[{"start": 0, "qty": 16},
                              {"start": 4, "qty": 4}],
                    fault_mode="lost")
        res = self.svc.run(p)
        self.assertEqual(res["status"], "reread_ok")
        names = [e["name"] for e in res["events"]]
        self.assertIn("reread_wait", names)
        # 续读数量与首读相同（16），即等长
        self.assertEqual(res["usage"]["reread_qty"], 16)
        # 等待发生在续读发送之前
        self.assertLess(names.index("reread_wait"), names.index("reread_tx"))

    def test_06_equal_length_path_captures_late_packet(self):
        """等长等待路径中，风险窗内到达的迟到包被清空并计数。"""
        p = payload(requests=[{"start": 0, "qty": 16},
                              {"start": 4, "qty": 4}],
                    fault_mode="late", fault_delay=0.9)
        res = self.svc.run(p)
        self.assertEqual(res["status"], "reread_ok")
        self.assertEqual(res["usage"]["late_frames_dropped"], 1)
        dropped = next(e for e in res["events"]
                       if e["name"] == "late_dropped")
        self.assertEqual(dropped["rx_bytes"], 37)  # qty16 应答 37 字节

    def test_07_byte_budget_exceeded_blocks_reread(self):
        """续读字节上限不足：不发续读并说明原因，串口零续读写入。"""
        res = self.svc.run(payload(fault_mode="lost", reread_bytes=30))
        self.assertEqual(res["status"], "reread_failed")
        self.assertIn("字节", res["reason"])
        self.assertFalse(res["usage"]["reread_sent"])
        self.assertEqual(res["usage"]["reread_bytes"], 0)

    def test_08_time_budget_exceeded_blocks_reread(self):
        """续读时限过短：等待占用时限，判定无法完成，不发续读。"""
        res = self.svc.run(payload(fault_mode="lost", reread_seconds=0.01))
        self.assertEqual(res["status"], "reread_failed")
        self.assertIn("时限", res["reason"])
        self.assertFalse(res["usage"]["reread_sent"])

    def test_09_union_span_over_16_single_reread_cannot_cover(self):
        """两笔并集跨度超 16：续读最多一帧，无法取齐并给出原因。"""
        res = self.svc.run(payload(
            fault_mode="lost",
            requests=[{"start": 0, "qty": 16}, {"start": 16, "qty": 1}]))
        self.assertEqual(res["status"], "reread_failed")
        self.assertIn("16", res["reason"])

    def test_10_no_fault_first_read_succeeds_no_reread(self):
        """无故障：首读按时应答，不触发续读，第二笔普通读取各认各的应答。"""
        res = self.svc.run(payload(fault_mode="off"))
        self.assertEqual(res["status"], "first_ok")
        self.assertIsNone(res["usage"])
        self.assertEqual(res["readings"][0]["source"], "first")
        self.assertEqual(res["readings"][1]["source"], "second")
        self.assertEqual(res["readings"][0]["values"], [100, 200, 300, 400])
        self.assertEqual(res["readings"][1]["values"], [1100, 1200])
        self.assertNotIn("reread_tx", [e["name"] for e in res["events"]])

    def test_11_fault_is_one_shot_and_normal_batch_is_isolated(self):
        """故障一次性消费；之后普通批次只认自己的应答，不受故障影响。"""
        # 先跑一笔丢失，故障被消费
        self.svc.run(payload(fault_mode="lost"))
        self.assertEqual(self.meter.snapshot()["fault_mode"], "off")
        # 普通批次入口会解除武装 + 清空输入缓冲，读数正常
        batch = BatchService(self.meter)
        bres = batch.run({
            "requests": [{"start": 0, "qty": 2}],
            "include_clear": False, "clear_position": 0,
            "max_frames": 5, "max_bytes": 1000, "timeout": 0.6,
            "no_reply": False,
        })
        self.assertEqual(bres["status"], "completed")
        self.assertEqual(bres["frames"][0]["status"], "ok")
        self.assertEqual(bres["readings"][0]["values"], [100, 200])

    def test_12_payload_validation(self):
        # 迟到最晚时刻早于首读超时
        r = self.svc.run(payload(late_deadline=0.1))
        self.assertEqual(r["status"], "error")
        # 必须恰好两笔请求
        r = self.svc.run(payload(requests=[{"start": 0, "qty": 4}]))
        self.assertEqual(r["status"], "error")
        # 非法故障模式
        r = self.svc.run(payload(fault_mode="bogus"))
        self.assertEqual(r["status"], "error")
        # 迟到模式缺延迟
        r = self.svc.run(payload(fault_mode="late", fault_delay=0))
        self.assertEqual(r["status"], "error")

    def test_13_flask_reread_route(self):
        app = create_app()
        client = app.test_client()
        r = client.post("/api/reread/run", json=payload(fault_mode="lost"))
        self.assertEqual(r.status_code, 200)
        body = r.get_json()
        self.assertEqual(body["status"], "reread_ok")
        self.assertEqual(len(body["events"]) > 0, True)
        # 错误参数返回 400
        r = client.post("/api/reread/run",
                        json=payload(requests=[{"start": 0, "qty": 1}]))
        self.assertEqual(r.status_code, 400)
        # 故障武装接口
        r = client.post("/api/meter/fault",
                        json={"fault_mode": "late", "fault_delay": 0.5})
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.get_json()["meter"]["fault_mode"], "late")
        r = client.post("/api/meter/fault", json={"fault_mode": "nope"})
        self.assertEqual(r.status_code, 400)


if __name__ == "__main__":
    unittest.main()
