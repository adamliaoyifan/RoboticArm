# 2026-10-26 -- OCC query isolation direction

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

认可代表组失败后停止完整矩阵，不把未执行门误报为PASS。推荐下一代选择独立只读查询进程，先冻结接口/快照发布/故障与性能合同，再派实现；本条不授权直接改拓扑或启动新运行。保留OccupancyMapStore唯一写权，查询进程只接收已提交不可变派生快照；禁止每次查询同步回调繁忙mapper获取全图。明确expected identity、完整发布、缺代/重启/resync、资源和复制开销，不以返回陈旧数据获得低延迟。

D1所报wall-threadCPU支持服务线程未获执行时间主导，不单独证明GIL唯一原因；源脚本是单进程diagnostic fixture，实际生产因果与概率不外推。0.37Hz失败足够否决该代表组，不能声称2Hz必单调更差。独立查询进程可隔离该干扰渠道，不保证2Hz写吞吐/新鲜度/完整并发门自动通过。各门原阈值不变。

实查主协调线程尚status=open且未见用户报告的Result(blocked)；不代填执行者结果，要求其同步规范收口记录。本轮无源码编辑、无测试或仿真。

## Pointers

- `docs/agents/discuss/2026-10-25_2305_occ-query-concurrency-g3-claude.md`
- `docs/plans/OCC_QUERY_CONCURRENCY_REPAIR_G3_20261025.md`
- `90f789ca`
- `scripts/g3/occ_d1_service.py`
