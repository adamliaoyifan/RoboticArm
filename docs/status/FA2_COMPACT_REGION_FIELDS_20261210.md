# Compact proposal membership uses region fields

The compact generator previously called complete topology/layout scoring while reading only its first three region fields. It now uses the existing exact `region_key` contract and computes the frozen geometry digest and nominal XY half-size once per source invocation. Final candidate ranking remains unchanged.

Frozen old function at afad7422 versus current source: 96 cases across map patterns, nominal anchors, support rebinding, yaw, height and nextafter X; six A/B alternating rounds produce identical ordered candidate representations and SHA. Three interruption controls match. Local CPU median 0.208724 to 0.162630s (22.08% decrease), diagnostic only. 51 focused source controls pass, including a behavioral guard that full layout evaluation occurs only in final sorting.

Full preparation acceptance remains pending. The contact-part reuse experiment remains frozen in a separate worktree; this change does not alter that experiment.
