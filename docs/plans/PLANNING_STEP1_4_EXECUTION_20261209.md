# Planning STEP 1–4 execution contract

User-authorized ordered implementation of STEP 1–4 supplied in chat, with acceptance clarifications in docs/agents/reviews/2026-12-09_planning-step1-4-contract-review.md. Base 7a76c450 includes accepted f34aae9e and b057e729. Isolated build-plan-opt/install-plan-opt only; no main install, Gazebo or production promotion.

S1: independent freshness/generation budget fix; vector broad phase preserving exact original SAT and record ordering. 1024 captured bindings and 150-prefix replay, alternating A/B three rounds; baseline 4c0af191, >=80% median CPU reduction and no peak RSS increase. Complete 17636-input replay is required, missing original inputs means not_evaluated. Existing 50 integration tests plus boundary/fake-clock controls. C++ conditional only if complete replay CPU exceeds15s.

S2: installed function profiling before score factoring, proven dominance pruning separately, deduplicated-only comparison. Three seed pairs0/1/2 alternating order, final certified layout nonregression, segment CPU target50% reduction, unchanged timing/dependency diagnostics.

S3: accounting equivalence before separate compact-buffer representation; unchanged1GiB and ownership/eviction protection, >=80% accounting reduction and index share<20%. Resource trigger equality applies only to unchanged representation.

S4: full529-request native matrices; EIT/RRT two seeds(2116calls), direct-check separately same two seeds/EIT, fixed checks and certification, no known-success regression and RSS nonincrease. Profile before conditional FCL/state cache experiments; atlas and topology experiments remain separate.

Every gate retains failed attempts, commit/dirty/input hashes and actual capture/replay flags. Nonoverlapping fixed-work accounting only for Amdahl. No claim of50x. G3/G4 require observation fix and new multibox inputs. Stop promotion on any failed or unmeasured prerequisite.
