# 2026-11-21 -- g11-candidate-coverage-claude

- status: done
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: PACKING-SEARCH-20261119
- subtask: G11-COVERAGE-DIAG
- depends_on: none
- revision: e038ab546a0b876fc855a5bcb1172b61dadc67ce
- generation: 1
- plan_revision: b8eed8f484a0002b621a7bf3f9eebc0db6d7c310
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-21 18:31 -- codex/gpt-6

执行 D0-D4 离线只读调查：资格化并复现352分支，冻结搜索域后扫描原11中心之外的真实包络准入见证，定位枚举/续搜遗漏；4h/200万调用/4GiB。只写本任务证据适配器与协调文件，禁止产品修改、ROS/仿真/计分、修改余量及unknown语义；无回波独立不纳入。提交三件套及完整失败/缺件记录，按合同claim和收口。

## Pointers

- `docs/plans/G11_CANDIDATE_COVERAGE_DIAGNOSIS_20261121.md`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/inputs.json`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/commands.json`
- `docs/status/evidence/g11_observation_review/20261121/REPORT.md`

## Open

- 执行 D0-D4 离线只读调查：资格化并复现352分支，冻结搜索域后扫描原11中心之外的真实包络准入见证，定位枚举/续搜遗漏；4h/200万调用/4GiB。只写本任务证据适配器与协调文件，禁止产品修改、ROS/仿真/计分、修改余量及unknown语义；无回波独立不纳入。提交三件套及完整失败/缺件记录，按合同claim和收口。
## Claim -- test/claude -- 2026-11-21 18:37 -- claude-code/glm-5.3

- started_at: 2026-11-21T18:37:39+08:00
- claimed_generation: 1
- claimed_plan_revision: b8eed8f484a0002b621a7bf3f9eebc0db6d7c310
- claimed_dependencies: none

## Result -- test/claude -- 2026-11-21 18:53 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-11-21T18:53:15+08:00
- revision: e038ab546a0b876fc855a5bcb1172b61dadc67ce
- tests: D0 dual hash gates 7525/7525 + input_manifest; D1 controls 3/3 via official replay_record + parity 384/384 exact; D2 domain frozen+hashed before sweep (G=64, 4 phase families); D3 full sweep 1,194,112 calls 0 accepted, coverage complete; attribution: production enumerated 17.4% of container x but full domain also empty
- summary: D0-D4 complete: original parity 384/384 matched (dual-layer census 384 archive vs 352 accounting honestly reported); domain coverage complete over 4 phase families x 64 binding groups = 1,194,112 calls; unoffered admissible witness NOT_FOUND (within tested domain only — no observation-insufficiency or physical-infeasibility claim); dominant refusals outside_hull 62% + volume_unknown 30%; production enumeration region was only 17.4% of container x but the full domain is also empty this snapshot; recommendations: widen observation, audit z/height joint assumption, record enumeration region
- evidence: docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag

