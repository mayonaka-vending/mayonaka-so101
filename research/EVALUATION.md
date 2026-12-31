# Evaluating a stock arm policy

This is a manipulation protocol. The [offline scorer](evaluation.py) validates records. Run the [58 simulated cases](../README.md) separately. No hardware interface is included. Use synthetic studies for testing and keep evidence private.

## What counts as success

The first protocol, `stock-pick-place-v1`, tests one specified washer on an unmarked hard table and a soft mat. Declare the contact mode and use a calibrated view. The plate is a separate control. Generalization to another tray, arbitrary material detection and six-axis operation are separate claims.

1. Before seeing the held-out cases, define the object, legal start distribution, reset checks, target boundary, observer, time limit, retry limit and handling of occlusion. Document units, uncertainty and how the sampler converts a seed to a layout. Keep the observer's ground truth out of the policy.
2. Start each trial from an independently reset, randomized scene. Record the actual initial pose and surface. Start the clock when the policy takes control. The robot must localize the part, plan, lift it clear of the support, retain it through transport and release it into the intended region without manual help.
3. An independent observer must confirm the complete part footprint is inside the preregistered region for two continuous seconds after release, without gripper support. Use simulator ground truth withheld from the controller or a reviewable real observation. Include the settling interval in elapsed time. Exits, jaw readings, a drop command and disappearance at the source cannot prove landing.
4. Count one trial per scene. Each grasp closure counts as an attempt. Autonomous recovery is allowed within the declared time and attempt limits. A miss after the limit, wrong destination, intervention, timeout, in-scope refusal or guard stop earns no success. Keep all attempts. Missing observations earn no credit. Evaluate intentional rejection tests such as stale frames separately.

| Stage | Prespecified sample | Decision |
|---|---|---|
| Development | Saved data, then a matched table and mat pair | Run one local simulation at a time. Stop on missing models or observations. Keep failures and use different seeds for evaluation. |
| Frozen simulation | 100 held-out cases per surface | At least 95 successes on **each** surface before escalation. This is our local target. |
| Frozen physical evaluation | At least 10 consecutive independent trials per surface, declared before testing | At least 90% on **each** surface. At the default size that is 9/10 on the table and 9/10 on the mat. The challenge minimum is 10 total. Our extra trials support two separate claims. |
| Review | All scheduled rows, artifacts and iteration history | Resolve any guard or evidence issue and independently reproduce the results before making a public claim. |

Never replace a failure, select a favorable window or continue an unsafe session to reach the sample size. Preserve partial runs as incomplete. Record missing evidence with `null`. A new policy, criterion, calibration or runtime configuration requires a new freeze. Retain the earlier study. Report the observed fraction, without implying a guaranteed future success rate.

## Document the learning process

Use one journal per policy lineage. In the study's `history.json`, append one object from `change-template.json` for each policy modification, including tested changes later rejected or reverted. Retain this journal across freezes. Include parameter edits and logic inside an environment, SDK or wrapper. Log calibration and hardware adapter changes separately in the setup record. If such a change alters decisions, include it in the policy journal too.

- Record the exact model identifier and public access reference, feedback source (`sim` or `real`), observed failure, hypothesis, code change, rationale, full before/after Git commits and comparable results. For a human change use `human` and `n/a` in the model and URL fields.
- Give the `paired_evidence` file the prompt, agent response, case IDs, identical comparison settings, timestamps, elapsed development time, source diff, before/after metrics with denominators, regressions, and any negative control. Record the disposition as `retained`, `rejected` or `reverted`. Keep the referenced raw artifacts with it. A shorter port or a single final algorithm is insufficient.
- Use a public model for every LLM contribution to a challenge entry. A provider nickname or a URL alone cannot establish public availability. Have a reviewer check the releases, code diffs and causal account. Never invent old prompts or assign an undocumented edit to a model.

For the transfer report, preserve the original sim-only candidate's first preregistered physical block **before** any physical-feedback policy change. Record all prior calibration and real-world knowledge. Report zero-shot successes and denominator per surface, the number of subsequent policy revisions prompted by real feedback, time spent, failure modes, mitigations and change in percentage points for each revision. Count even reverted policy changes once each. If earlier history is incomplete, keep the total and original zero-shot rate unknown. The current stock lineage has prior hardware feedback. Renaming it does not create a first transfer.

## Using the offline evaluator

From the project root, create a uniquely named study. The printed directory is inside `evidence/rd/stock-5/stock-matrix-v1/evaluations/`. A draft alone makes no claims.

```bash
./rd stock-5 eval init washer-v1
```

Complete `plan.json` and `history.json`. Use a positive integer deadline in seconds. The defaults allow three autonomous attempts and ten real trials per surface. Use `history_complete=true` only after checking the entire policy lineage. Set `first_transfer` to `true` only for a documented first transfer with no earlier real-feedback modifications, `false` for a known later version, or `null` if uncertain.

Each of these fields names a nonempty regular file relative to the study's `files/` directory. Keep inputs separate from application source.

| Plan field | Contents |
|---|---|
| `sim_config` and `real_config` | Exact runtime settings for each environment, including both surface modes and policy parameter values |
| `calibration` | Calibration manifest with provenance, hashes, dates and permitted differences |
| `setup_and_sampler` | Hardware and software environment, simulator scenes, contact parameters, reset specification, deterministic sampling code and randomization limits |
| `policy_review` | Recursive dependency review, configuration comparison, source credits and the boundary between policy and low-level infrastructure |

The reviewer traces perception, state estimation, decisions, recovery, motion and every wrapper to source. Check staged assets, build dependencies and runtime processes for neural networks, learned weights, SAM 3 or remote advice. Document any opaque firmware. Reject any policy that depends on neural inference or privileged simulator state. Document and justify hardware interface and calibration differences. Hidden policy behavior in the simulator or SDK also counts.

Commit the exact policy and evaluator first. Freeze prints a digest to preserve separately with the preregistration. It captures the Git commit, native tree, arm profile, plans, file hashes and random case order. It creates seeds only. The named sampler must produce and log the actual scene, and the reviewer must check independence. Keep evaluation seeds away from development.

```bash
./rd stock-5 eval freeze washer-v1
./rd stock-5 eval next washer-v1 sim > trial.json
```

The last command prints a blank form for the next scheduled trial. Use `real` only to index separately authorized physical evidence. Enter `started_utc` with a UTC offset, `actual_start`, attempts, elapsed seconds, notes and stage observations. Use JSON booleans or `null`. Mark `guard_ok` false for a guard stop and `autonomous` false for manual assistance. Leave the generated case identity unchanged.

Supply these files below `files/` for the trial. Use a unique recording per physical trial or losslessly extract and index distinct trial segments while retaining the uncut session.

- `trace` holds raw telemetry, commands, feedback, termination reason and time alignment. `observation` holds the independent outcome measurement and reviewer annotation. `video` is required for real trial credit.
- `receipt` is a separate JSON produced from observed runtime metadata. It must contain `arm`, `revision`, `commit`, `freeze_id`, `phase`, `number`, `surface`, `seed`, `config_sha256` and `calibration_sha256`. Include executable hash, process invocation, timestamp and synchronization marker for manual review. Never manufacture a matching receipt from the plan. The existing native logger does not yet emit this full receipt.
- If a file is missing or inconsistent, retain the original, record the discrepancy in `notes` and use `null` for the unverified field. That row remains in the series and prevents a clean evidence review.

```bash
./rd stock-5 eval record washer-v1 trial.json
./rd stock-5 eval score washer-v1
```

Repeat `next` and `record` in order. The score checks the frozen inputs, consecutive records, nonoverlapping timestamps within each phase, evidence hashes and runtime identities. It reports first-attempt successes, retries, failures, unknowns, rates and the real-minus-simulation gap by surface. Percentages remain null until the declared count is complete. Zero-shot reporting also requires documented first transfer and simulation preceding physical evaluation. Preserve the freeze digest and final record IDs independently. Hashes detect accidental edits, but they cannot establish that a video is authentic or a run was never omitted.
