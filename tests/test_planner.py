"""规划器测试：合并规则、限额刚好够用、无解原因、清零位置。"""
import unittest

from rtu_lab.planner import plan_batch, validate_requests, _enumerate_partitions


def rows(*pairs):
    return [{"start": s, "qty": q} for s, q in pairs]


class PlannerTests(unittest.TestCase):
    def test_validation_limits(self):
        ok, err = validate_requests(rows((0, 16)))
        self.assertIsNone(err)
        _, err = validate_requests(rows((0, 17)))
        self.assertIn("数量", err)
        _, err = validate_requests(rows((60, 8)))
        self.assertIn("超出读数区", err)
        _, err = validate_requests([{"start": "x", "qty": 1}])
        self.assertIn("不是整数", err)
        _, err = validate_requests([{"start": 0, "qty": 1}] * 13)
        self.assertIn("最多 12", err)

    def test_partition_enumeration_count(self):
        # 三条全部可并入一帧的请求 -> 2^(3-1)=4 种分区
        reqs, _ = validate_requests(rows((0, 2), (1, 2), (3, 2)))
        parts = _enumerate_partitions(reqs)
        self.assertEqual(len(parts), 4)

    def test_span_limit_splits_frames(self):
        # 0x3 与 10x2 跨度 12 可合并；0x3 与 14x3 跨度 17 不可合并
        p = plan_batch(rows((0, 3), (14, 3)), 2, False, 10, 1000)
        self.assertTrue(p["feasible"])
        self.assertEqual(p["request_frame_count"], 2)
        p2 = plan_batch(rows((0, 3), (10, 2)), 2, False, 10, 1000)
        self.assertEqual(p2["request_frame_count"], 1)
        self.assertEqual(p2["frames"][0]["start"], 0)
        self.assertEqual(p2["frames"][0]["qty"], 12)

    def test_exact_frame_budget(self):
        # 两条不可合并请求 => 最少 2 帧；上限 2 可行，上限 1 无解
        p = plan_batch(rows((0, 3), (14, 3)), 2, False, 2, 1000)
        self.assertTrue(p["feasible"])
        p_bad = plan_batch(rows((0, 3), (14, 3)), 2, False, 1, 1000)
        self.assertFalse(p_bad["feasible"])
        self.assertIn("请求帧", p_bad["reason"])
        self.assertEqual(p_bad["best_effort"]["request_frame_count"], 2)

    def test_exact_byte_budget_with_clear(self):
        # 清零夹在两条不可合并读之间：3 帧，TX=24，RX=11+8+11=30，共 54
        p = plan_batch(rows((0, 3), (14, 3)), 1, True, 5, 54)
        self.assertTrue(p["feasible"])
        self.assertEqual(p["request_frame_count"], 3)
        self.assertEqual((p["tx_bytes"], p["rx_bytes"], p["total_bytes"]),
                         (24, 30, 54))
        p_bad = plan_batch(rows((0, 3), (14, 3)), 1, True, 5, 53)
        self.assertFalse(p_bad["feasible"])
        self.assertIn("字节", p_bad["reason"])

    def test_no_cross_clear_merge(self):
        # 清零两侧各一条可合并请求，但帧不得跨越清零点 => 仍为 3 帧
        p = plan_batch(rows((0, 2), (1, 2)), 1, True, 10, 1000)
        kinds = [f["kind"] for f in p["frames"]]
        self.assertEqual(kinds, ["read", "clear", "read"])
        self.assertEqual(p["request_frame_count"], 3)

    def test_clear_at_edges(self):
        p0 = plan_batch(rows((0, 2), (4, 2)), 0, True, 10, 1000)
        self.assertEqual([f["kind"] for f in p0["frames"]],
                         ["clear", "read"])
        p2 = plan_batch(rows((0, 2), (4, 2)), 2, True, 10, 1000)
        self.assertEqual([f["kind"] for f in p2["frames"]],
                         ["read", "clear"])

    def test_malformed_input(self):
        _, err = validate_requests([{"start": "", "qty": 1}])
        self.assertIn("缺失", err)
        _, err = validate_requests(["not-a-dict"])
        self.assertIn("格式错误", err)

    def test_prefers_fewer_frames_then_bytes(self):
        # (0,2) 与 (2,2) 可拆可并：并帧少 8TX+8RX => 选并帧
        p = plan_batch(rows((0, 2), (2, 2)), 2, False, 10, 1000)
        self.assertEqual(p["request_frame_count"], 1)
        frame = p["frames"][0]
        self.assertEqual((frame["start"], frame["qty"]), (0, 4))
        self.assertEqual(frame["covers"], [0, 1])


if __name__ == "__main__":
    unittest.main()
