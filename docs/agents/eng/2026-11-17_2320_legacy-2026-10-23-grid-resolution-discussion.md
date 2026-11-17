# 2026-10-23 -- 地图分辨率建议（讨论）

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户指出箱体约20cm、目标间隙2cm，5cm网格过粗。建议首选1cm高程图XY，浮点连续高度；若仅依赖网格分辨2cm缝，候选验证0.5cm更合适但不提供物理精度保证，间距仍用测量几何和误差界。3D OCC可评估2cm粗层+精确几何/局部细层，所有层同mapper同revision；不可从5cm或2cm既有体素上采样宣称1cm真实信息。

## Source findings

当前cargo mapper只有一个resolution（node默认0.05），共用于XYZ体素和surface_map_2d。height由(top_occ+1)*resolution形成，XY分辨率与Z量化耦合。数据结构包含多个每体素Python列表；全局5mm不宜只改参数上线。候选枚举步长与网格耦合，细化后需优化局部统计/候选生成，独立评估耗时和内存。

## Estimated cardinality, not runtime measurements

[
  {
    "resolution_m": 0.05,
    "box_20cm_cells": 4.0,
    "gap_2cm_cells": 0.39999999999999997,
    "dimensions": [
      30,
      40,
      30
    ],
    "voxel_count": 36000,
    "height_cells": 1200
  },
  {
    "resolution_m": 0.02,
    "box_20cm_cells": 10.0,
    "gap_2cm_cells": 1.0,
    "dimensions": [
      75,
      99,
      74
    ],
    "voxel_count": 549450,
    "height_cells": 7425
  },
  {
    "resolution_m": 0.01,
    "box_20cm_cells": 20.0,
    "gap_2cm_cells": 2.0,
    "dimensions": [
      149,
      197,
      148
    ],
    "voxel_count": 4344244,
    "height_cells": 29353
  },
  {
    "resolution_m": 0.005,
    "box_20cm_cells": 40.0,
    "gap_2cm_cells": 4.0,
    "dimensions": [
      298,
      394,
      296
    ],
    "voxel_count": 34753952,
    "height_cells": 117412
  }
]

## Scope

以上为工程起点，不是已验证最优值。用现有箱体/地图证据对比2cm/1cm/5mm，覆盖栅格相位和yaw变化、2cm间隙、支撑边界、保守未知判定、延时/内存；将精确几何/原始测量作为离线对照。细网格不修复保守碰撞包络与支撑范围混用。未修改配置或启动仿真。

## Pointers

- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/cargo_volume_mapper.py:126
- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/cargo_volume_mapper.py:978
- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/cargo_volume_mapper_node.py:125
- https://octomap.github.io/octomap/doc/index (multi-resolution design background only; numeric recommendation is task-specific inference)

## Historical provenance

Imported from `docs/agents/eng/2026-10-23_grid-resolution-discussion.md`; original SHA-256 `083f844b99672f203e55e03fdd67ac0d8c99715f7c94abc3c82810d8f233f1e1`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
