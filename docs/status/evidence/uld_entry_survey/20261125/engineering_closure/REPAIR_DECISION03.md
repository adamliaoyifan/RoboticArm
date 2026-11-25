# Survey03 repair decision

Prior frozen decision: REPAIR_DECISION.md.

## Survey02 failure and measured correction

Survey02 ended at ENTRY_SURVEY_INTENT_DEADLINE before native IK/motion, with complete failure capture and zero residuals. Expanding the candidate pool without reducing per-candidate scoring was insufficient under simulator load. Offline reconstruction (scene pre-selector seed; exact callback seed was not archived) finished in5.49s when idle, with own-mesh visibility dominant. New cheap upper-bound ordering plus branch-and-bound scores the same27 proposals, obtains the same selected intent and score, and performs one full mesh score instead of27 in0.506s on this input. This is a finite offline comparison, not a live latency guarantee. Coarse/fine progress and actual measured callback seed are now archived before computation/native IK. No budget increase, assertion weakening, new free authority or hidden retry. Survey03 requires new committed bytes/build/install verification/freeze/fresh rehearsal; earlier incomplete attempts remain.
