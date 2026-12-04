# Mixed O startup rehearsal before whole-operation qualification

Parent LOADING-TOLERANCE-GO-20261113; subtask S5-O-MIXED-REHEARSAL gen1;
base/planb88ea606661d875431396a69c38ba46b7583f300; depends S5-SENSOR-SELECTION.
No product modifications during run. Packagebuild86stable2166inputs,rootrunner
SHA0fd7b066834a9baece8514b685c997277d433aab6c891489f9765627e81c1c96.

## Procedure

CheckexclusiveGazebo/bridges/PIDfile,noforeignstack. Productionrunner domains7,
GUI/RVizoff,onepersistentreadinessprobe,180sstartup andexistingclock/controller
checks. No --start, so noinit/motion/spawn/cycle. Exactcommand:
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py
 --evidence docs/status/evidence/loading_tolerance_go/20261114/o_mixed_startup_01
 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1
 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build86/manifest.json
 --occupancy-backend observer --observation-sources rgbd_lidar

Read-onlyinspectactualSQLitewindow: verifybothd555andlivoxUpdateReceipt samples,
minimum1INTEGRATED withpositivefree_keys+hit_keys permodality. Distinguish noinput,
rejectedinput,acceptednocoverage. CaptureCDrs/topicstamp/frames/hash,sourcearchive/
launch/configandpayloadfields. Recordraw/unmasked/maskedLivoxmessagecounts and
headerframe livox_frame,acquisitionstamps withoutlatestTFsubstitution. Message
presencealone notpass;requireactualpositivekernelreceipts. Minimumsamplemissing
meansnot_evaluated,notfalsezero. Unknownschemas/integritymismatchfailcapture.

## Acceptance and evidence

STARTUP_READYreadiness;actualownerobserver/mixedsources;oneclock;bothmodality
positiveintegration;completecapture/sourcehashes;teardown0/residuals[]. ANDfinite
rehearsal only,notperboxreliability/wholechain/accuracyqualification. No motion
orGTonline. Bounded600srehearsalwallbeforefirstscoredunit,failedstartupnotcharged
asscoredcase. Freshdirectories,preservefailurebeforeretry. Read-onlyauditscripts
andtypedCDRsundertheinputrunevidence. 2GiBtotal/512MiBsensorwindow,matchingreceipts
1MiBtotal;reportactualcountsandbytes,missingpredecessorwindowsexplicit.

Ifactualfusionrecurringfailure,newscopeandcauseevidencebeforefullscore. Ifpass,
freezeaseparatefullfloor/floor/stackqualification plan. Donotstartsecondworld.
Role-noteandlifecycleclose;noappcommitrequired.Parentactive/Gagepending.
