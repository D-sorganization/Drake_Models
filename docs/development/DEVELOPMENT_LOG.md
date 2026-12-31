# Development Log — Drake_Models

State table for every feature in flight in this repository. Update
entries **in place**; never append dated sections. One entry per
feature, from proposal to ship. See the `development-logs` section of
`AGENTS.md` for the binding rules and
`shared_scripts/development_log.py` for the validator.

- **Portfolio:** work
- **WIP limit:** 5
- **Last audited:** 2026-08-28 by bootstrap

## States

`proposed` → `in_progress` → `in_review` → `shipped`, with `parked`
reachable from any live state and `abandoned` from `parked`.
`shipped` never returns to `in_progress`; open a new entry instead.

## Active

### DL-#435 · Replace Stiffness-Margin Gain Hike With Computed-Torque Feedforward in TrackingSimulator

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #435
- **Branch:** fix/435-computed-torque-feedforward
- **PR:** #437
- **Paths:** see #437
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`6ead3523`; collated from changes/435-computed-torque-feedforward.md)
- **Summary:** Replace stiffness-margin gain hike with computed-torque feedforward in TrackingSimulator
- **Next step:** Merge via PR into main

### DL-#429 · Set the Bench-Press Bench Pad Mass to the Cross-Pack 1E-4 kg Ground-Borne Convention and Add Drake-Free Parity Guards for Shoulder Adduct Limits and Bench Mass

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #429
- **Branch:** fix/429-shoulder-limits-bench-mass
- **PR:** #432
- **Paths:** see #432
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`e2ddab08`; collated from changes/429-set-the-bench-press-bench-pad-mass-to-th.md)
- **Summary:** Set the bench-press bench pad mass to the cross-pack 1e-4 kg ground-borne convention and add drake-free parity guards for shoulder adduct limits and bench mass
- **Next step:** Merge the PR; shoulder adduct limits land via #426 (standard v2.1.0 resync).

### DL-#375 · Add Headless Meshcat Rollout Recording (Record_Rollout) to Static HTML

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #375
- **Branch:** feat/375-record
- **PR:** #432
- **Paths:** see #432
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`e2ddab08`; collated from changes/375-add-headless-meshcat-rollout-recording-r.md)
- **Summary:** Add headless Meshcat rollout recording (record_rollout) to static HTML
- **Next step:** Merge the PR; #369 can pass its controller-wired builder to record_rollout.

### DL-#374 · Load the SHA-Pinned Pinocchio_Models URDF With Drake Parser and Compare Fingerprints With the Native SDF Model

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #374
- **Branch:** feat/374-urdf-fingerprint
- **PR:** #422
- **Paths:** see #422
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`961ad3d7`; collated from changes/374-load-the-sha-pinned-pinocchio-models-urd.md)
- **Summary:** Load the SHA-pinned Pinocchio_Models URDF with Drake Parser and compare fingerprints with the native SDF model
- **Next step:** Merge the PR; resolve #421 (bench fixture mass) and delete its ledger entry.

### DL-#371 · Expose Drake Contact Results as Per-Foot and Total GRF With CoP (Standing Test on Real Pydrake)

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #371
- **Branch:** feat/371-grf-cop
- **PR:** #420
- **Paths:** see #420
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`2eeba803`; collated from changes/371-expose-drake-contact-results-as-per-foot.md)
- **Summary:** Expose Drake contact results as per-foot and total GRF with CoP (standing test on real pydrake)
- **Next step:** Merge the PR once CI (real-pydrake standing test) is green.

### DL-#369 · Add TrackingSimulator: Forward-Dynamics Rollouts Tracking a Joint Trajectory (Implicit PD Plus Support Gravity Compensation)

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #369
- **Branch:** feat/369-simulator
- **PR:** #432
- **Paths:** see #432
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`e2ddab08`; collated from changes/369-add-trackingsimulator-forward-dynamics-r.md)
- **Summary:** Add TrackingSimulator: forward-dynamics rollouts tracking a joint trajectory (implicit PD plus support gravity compensation)
- **Next step:** Merge after #416 (self-contact filtering) lands; the real rollout test needs it.

### DL-#381 · Floor-Pull Start Poses: Palm-Centre Grip, Solved Pelvis Pitch in the Start Pose; Snatch Wide-Grip Floor Start Still Unreachable Within Hip Range

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #381
- **Branch:** fix/381-floor-start-grip
- **PR:** #407
- **Paths:** see #407
- **Started:** 2026-10-11
- **Last verified:** 2026-10-11 (`c076fb92`; collated from changes/381-floor-pull-start-poses-palm-centre-grip.md)
- **Summary:** Floor-pull start poses: palm-centre grip, solved pelvis pitch in the start pose; snatch wide-grip floor start still unreachable within hip range
- **Next step:** Decide snatch grip width or torso geometry (kinematic geometry v2.x) so the snatch floor start is reachable.

### DL-#402 · Centre the Barbell on the Hand Midline at the Initial Pose (Static Hold Splits 0.5/0.5)

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #402
- **Branch:** fix/402-bar-centred-grip
- **PR:** #403
- **Paths:** see #403
- **Started:** 2026-10-11
- **Last verified:** 2026-10-11 (`39ff1d01`; collated from changes/402-centre-the-barbell-on-the-hand-midline-a.md)
- **Summary:** Centre the barbell on the hand midline at the initial pose (static hold splits 0.5/0.5)
- **Next step:** Merge the PR.

### DL-#384 · SECURITY: Guard Fork PRs Off the Self-Hosted Fleet (RM#1989); Vendor Fork_Pr_Runner_Guard and Wire It Into CI

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #384
- **Branch:** fix/fork-pr-runner-guard
- **PR:** #385
- **Paths:** see #385
- **Started:** 2026-10-07
- **Last verified:** 2026-10-07 (`d57f0159`; collated from changes/384-security-guard-fork-prs-off-the-self-hos.md)
- **Summary:** SECURITY: guard fork PRs off the self-hosted fleet (RM#1989); vendor fork_pr_runner_guard and wire it into CI
- **Next step:** Merge the PR.

### DL-#373 · Canonical Axes and Sides

- **State:** in_review
- **Owner:** unassigned
- **Issue:** #373
- **Branch:** fix/issue-373-canonical-axes
- **PR:** #380
- **Paths:** see #380
- **Started:** 2026-10-06
- **Last verified:** 2026-10-06 (`4f019ef4`; collated from changes/373-drake-bodies-now-use-the-canonical-frame.md)
- **Summary:** Drake bodies now use the canonical frame: left limbs at +Y, per-coordinate axes from the parity standard, barbell left sleeve at +Y, exercise poses re-signed, feet grounded in the initial pose, and the fingerprint reports measured coordinate axes (Repository_Management#2011).
- **Next step:** Merge the PR.

### DL-#1598 · Adopt Mermaid C4 Architecture Map Contract

- **State:** in_progress
- **Owner:** local
- **Issue:** #1598 (https://github.com/D-sorganization/Repository_Management/issues/1598)
- **Branch:** docs/1598-c4-architecture-map
- **PR:** not created
- **Paths:** `docs/architecture/C4.md`, `scripts/architecture_map_contract.py`, `tests/scripts/test_architecture_map_contract.py`, `.github/workflows/architecture-map-contract.yml`
- **Started:** 2026-09-10
- **Last verified:** 2026-09-10 (`b872fa3`)
- **Next step:** Run linters, open PR, and enable auto-merge.
- **Summary:** Establish canonical Mermaid C4 architecture maps (C4Context, C4Container, Feature Map, Architecture Change Log) with automated CI contract enforcement per Epic #1594.

### DL-0001 · Temp Pr 244

- **State:** parked
- **Owner:** unassigned
- **PR:** not created
- **Paths:** `.` — scope not yet narrowed; set real globs when
  this entry is reactivated.
- **Started:** 2026-08-28
- **Last verified:** 2026-08-28 (`ca934b7`)
- **Summary:** Seeded from local branch `temp-pr-244`, which is
  2 commit(s) ahead of the default branch with no
  development-log entry.
- **Parked:** 2026-08-28 — seeded during fleet rollout. Assign a
  governing issue and set `Paths` before moving this to a live
  state; a live entry without a real issue is orphaned by
  definition.

### DL-0002 · Temp Pr 245

- **State:** parked
- **Owner:** unassigned
- **PR:** not created
- **Paths:** `.` — scope not yet narrowed; set real globs when
  this entry is reactivated.
- **Started:** 2026-08-28
- **Last verified:** 2026-08-28 (`c00febd`)
- **Summary:** Seeded from local branch `temp-pr-245`, which is
  3 commit(s) ahead of the default branch with no
  development-log entry.
- **Parked:** 2026-08-28 — seeded during fleet rollout. Assign a
  governing issue and set `Paths` before moving this to a live
  state; a live entry without a real issue is orphaned by
  definition.

## Shipped (Last 90 Days)

### DL-#466 · CI: Use Provisioned Python Cache (Drop AGENT_TOOLSDIRECTORY Override) and Document Pillow CVE-2026-137940 Pip-Audit Exception

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #466
- **Branch:** merged via #467
- **PR:** #467
- **Paths:** see #467
- **Started:** 2026-12-31
- **Last verified:** 2026-12-31 (`14e1a455`; collated from changes/466-ci-use-provisioned-python-cache-drop-age.md)
- **Summary:** CI: use provisioned Python cache (drop AGENT_TOOLSDIRECTORY override) and document Pillow CVE-2026-137940 pip-audit exception
- **Next step:** Shipped in PR #467.

### DL-#449 · Normalize None Log Location Fields From Drake 1.60.0 in Loader and Pytest Conftest

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #449
- **Branch:** agy-lane-3265-fix-drake-160-logging
- **PR:** #451
- **Paths:** src/drake_models/loader.py,tests/conftest.py,tests/unit/test_loader.py
- **Started:** 2026-12-19
- **Last verified:** 2026-12-19 (`d265c76a`; collated from changes/449-drake-160-log-filter.md)
- **Summary:** Normalize None log location fields from Drake 1.60.0 in loader and pytest conftest
- **Next step:** Shipped in PR #451.

### DL-#391 · Verify Segment Inertia Parity Against Canonical Standard and Set Bench Pad Mass Near-Zero

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #391
- **Branch:** merged via #432
- **PR:** #432
- **Paths:** see #432
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`e2ddab08`; collated from changes/391-segment-inertia-parity.md)
- **Summary:** Verify segment inertia parity against canonical standard and set bench pad mass near-zero
- **Next step:** Shipped in PR #432.

### DL-#367 · Add Task-Space Position Targets, Joint Limits and a Regularising Cost to IK (Solve_Ik_Pose)

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #367
- **Branch:** merged via #423
- **PR:** #423
- **Paths:** see #423
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`c9872afa`; collated from changes/367-add-task-space-position-targets-joint-li.md)
- **Summary:** Add task-space position targets, joint limits and a regularising cost to IK (solve_ik_pose)
- **Next step:** Shipped in PR #423.

### DL-#364 · Derive Pelvis Standing Height From Leg Chain so Feet Rest on Ground

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #364
- **Branch:** merged via #417
- **PR:** #417
- **Paths:** see #417
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`e1951d15`; collated from changes/364-derive-pelvis-standing-height-from-leg-c.md)
- **Summary:** Derive pelvis standing height from leg chain so feet rest on ground
- **Next step:** Shipped in PR #417.

### DL-#363 · Filter All Human Body-Body Collision Pairs to Eliminate Self-Contacts

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #363
- **Branch:** merged via #432
- **PR:** #432
- **Paths:** see #432
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`e2ddab08`; collated from changes/363-filter-all-human-body-body-collision-pai.md)
- **Summary:** Filter all human body-body collision pairs to eliminate self-contacts
- **Next step:** Shipped in PR #432.

### DL-#361 · Re-Sync Vendored Model-Parity Bundle to Repository_Management Main (Standard V2.1, assemble.py Phase_Names From RM#2089)

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #361
- **Branch:** merged via #432
- **PR:** #432
- **Paths:** see #432
- **Started:** 2026-10-15
- **Last verified:** 2026-10-15 (`e2ddab08`; collated from changes/361-parity-bundle-resync.md)
- **Summary:** Re-sync vendored model-parity bundle to Repository_Management main (standard v2.1, assemble.py phase_names from RM#2089)
- **Next step:** Shipped in PR #432.

### DL-#409 · Name Gait and Sit-to-Stand Phases per Standard V2.0

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #409
- **Branch:** merged via #413
- **PR:** #413
- **Paths:** see #413
- **Started:** 2026-10-13
- **Last verified:** 2026-10-13 (`7efb1060`; collated from changes/409-name-gait-and-sit-to-stand-phases-per-st.md)
- **Summary:** Name gait and sit-to-stand phases per standard v2.0
- **Next step:** Shipped in PR #413.

### DL-#366 · Drop Unattached Free Barbell in Gait and Sit-to-Stand Models

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #366
- **Branch:** merged via #415
- **PR:** #415
- **Paths:** see #415
- **Started:** 2026-10-13
- **Last verified:** 2026-10-13 (`5725315a`; collated from changes/366-drop-unattached-free-barbell-in-gait-and.md)
- **Summary:** Drop unattached free barbell in gait and sit-to-stand models
- **Next step:** Shipped in PR #415.

### DL-#390 · Verify All Objective Phase Keys Resolve to Model Coordinates

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #390
- **Branch:** merged via #414
- **PR:** #414
- **Paths:** see #414
- **Started:** 2026-10-13
- **Last verified:** 2026-10-13 (`9fb7be17`; collated from changes/390-verify-all-objective-phase-keys-resolve.md)
- **Summary:** Verify all objective phase keys resolve to model coordinates
- **Next step:** Shipped in PR #414.

### DL-#372 · Lift Objectives Consume the Standard V2.0 Exercise Spec (Phase Names, Timing, Start/Catch/Lockout Via-Poses); Phase Counts Now 5/5/5/6/8 and Bench_Press Weld Root Conforms (LIFT-2, UpstreamDrift#11742)

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #372
- **Branch:** claude/lift-2-standard-v2
- **PR:** #410
- **Paths:** see #410
- **Started:** 2026-10-12
- **Last verified:** 2026-10-12 (`1cc286fc`; collated from changes/372-lift-objectives-consume-the-standard-v2.md)
- **Summary:** Lift objectives consume the standard v2.0 exercise spec (phase names, timing, start/catch/lockout via-poses); phase counts now 5/5/5/6/8 and bench_press weld root conforms (LIFT-2, UpstreamDrift#11742)
- **Next step:** Shipped in PR #410.

### DL-#1917 · Sync the Agent-Identity Managed Block: The Owner's Personal Token Is an Approved Agent Identity

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #1917
- **Branch:** merged via #405
- **PR:** #405
- **Paths:** see #405
- **Started:** 2026-10-11
- **Last verified:** 2026-10-11 (`357b4c85`; collated from changes/1917-sync-the-agent-identity-managed-block-th.md)
- **Summary:** Sync the agent-identity managed block: the owner's personal token is an approved agent identity
- **Next step:** Shipped in PR #405.

### DL-#400 · CI: Drop 640 MB Pip Cache Restore and Keep a Per-Runner Stable Python Tool Cache in Ci-Standard

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #400
- **Branch:** merged via #401
- **PR:** #401
- **Paths:** see #401
- **Started:** 2026-10-11
- **Last verified:** 2026-10-11 (`48cc2c6f`; collated from changes/400-ci-drop-640-mb-pip-cache-restore-and-kee.md)
- **Summary:** CI: drop 640 MB pip cache restore and keep a per-runner stable Python tool cache in ci-standard
- **Next step:** Shipped in PR #401.

### DL-#376 · Remove Stray Root Test Scripts and JSON Files

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #376
- **Branch:** merged via #396
- **PR:** #396
- **Paths:** see #396
- **Started:** 2026-10-10
- **Last verified:** 2026-10-10 (`e82e8b40`; collated from changes/376-remove-stray-root-test-scripts-and-json.md)
- **Summary:** Remove stray root test scripts and JSON files
- **Next step:** Shipped in PR #396.

### DL-#368 · Add Public Forward_Kinematics API With a Real-Pydrake Test

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #368
- **Branch:** merged via #394
- **PR:** #394
- **Paths:** see #394
- **Started:** 2026-10-10
- **Last verified:** 2026-10-10 (`866e606c`; collated from changes/368-add-public-forward-kinematics-api-with-r.md)
- **Summary:** Add public forward_kinematics API with a real-pydrake test
- **Next step:** Shipped in PR #394.

### DL-#370 · Add Standalone CalcInverseDynamics API and Clean up Solver Comments

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #370
- **Branch:** merged via #392
- **PR:** #392
- **Paths:** see #392
- **Started:** 2026-10-10
- **Last verified:** 2026-10-10 (`d60b79a8`; collated from changes/370-add-standalone-calcinversedynamics-api-a.md)
- **Summary:** Add standalone CalcInverseDynamics API and clean up solver comments
- **Next step:** Shipped in PR #392.

### DL-#362 · Silence Pydrake Warning on Biomech:Initial_Pose by Stripping It Before Parsing

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #362
- **Branch:** merged via #397
- **PR:** #397
- **Paths:** see #397
- **Started:** 2026-10-10
- **Last verified:** 2026-10-10 (`d88dde37`; collated from changes/362-silence-pydrake-warning-on-biomech-initi.md)
- **Summary:** Silence pydrake warning on biomech:initial_pose by stripping it before parsing
- **Next step:** Shipped in PR #397.

### DL-#365 · Weld the Right Hand to the Barbell via a Drake Weld Constraint, Verified on Real Pydrake

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #365
- **Branch:** merged via #393
- **PR:** #393
- **Paths:** see #393
- **Started:** 2026-10-10
- **Last verified:** 2026-10-10 (`b54adb79`; collated from changes/365-weld-the-right-hand-to-the-barbell-via-a.md)
- **Summary:** Weld the right hand to the barbell via a Drake weld constraint, verified on real pydrake
- **Next step:** Shipped in PR #393.

### DL-#387 · CI: Isolate RUSTUP_HOME/CARGO_HOME per Workspace in Rust-Ci (RM#2021)

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #387
- **Branch:** merged via #388
- **PR:** #388
- **Paths:** see #388
- **Started:** 2026-10-07
- **Last verified:** 2026-10-07 (`d2c6ed40`; collated from changes/387-ci-isolate-rustup-home-cargo-home-per-wo.md)
- **Summary:** CI: isolate RUSTUP_HOME/CARGO_HOME per workspace in rust-ci (RM#2021)
- **Next step:** Shipped in PR #388.

### DL-#2011 · Fingerprint Reports Test-Pose Origins in the Pelvis Frame

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #2011
- **Branch:** feat/issue-2011-test-pose-origins
- **PR:** #383
- **Paths:** see #383
- **Started:** 2026-10-06
- **Last verified:** 2026-10-06 (`093e36fb`; collated from changes/2011-test-pose-origins.md)
- **Summary:** Re-vendored parity bundle (standard 1.2.0, topology.py, Repository_Management#2011 slice 2). The Drake fingerprint reports the pelvis rotation and segment origins at the standard's three test poses; conformance checks them against the reference forward kinematics with zero origin and pose divergences for every exercise.
- **Next step:** Shipped in PR #383.

### DL-#2019 · Vendor RM-5 Change-Fragment Tooling and Test Suite

- **State:** shipped
- **Owner:** unassigned
- **Issue:** #2019
- **Branch:** feat/2019-vendor-rm-5-change-fragment-tooling
- **PR:** #377, #378
- **Paths:** see #377
- **Started:** 2026-10-05
- **Last verified:** 2026-10-05 (`52ee5b65`; collated from changes/2019-wire-collate-changes-workflow-and-check.md)
- **Summary:** vendor RM-5 change-fragment tooling and test suite
- **Next step:** Shipped in PR #377.

Entries stay here for 90 days after merge, then move to the archive.

## Archive

Older entries live in `DEVELOPMENT_LOG_ARCHIVE_<year>.md`.
