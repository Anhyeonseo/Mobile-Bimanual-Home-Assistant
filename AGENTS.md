# MiniAloha tracker branch

Treat this branch as a public experiment log. The project Notion holds research goals and decisions. Robot source, configs and development commits belong on their own branches. Do not merge this branch into main or run robot controls from the tracker.

1. Pull the tracker branch with `git pull --ff-only` from its own clean worktree. Check the parent experiment and the relevant open issues. Avoid claiming another person's draft.
2. For a new experimental branch, create one file in `_data/records/` with a unique ID. A child needs only `type`, `id`, `parent` and `title`. Override inherited question, setup, comparison, metrics or protocol only when changed. Use `relation: "derived"` for a child. Older child records without the field default to the same relationship. E00 is the root. One graph node represents one experiment, not every edit.
3. For each tested behavior-changing commit, record the full clean tested SHA from the code worktree, the actual UTC time, method, environment, public config/checkpoint identifier and measured totals. Write JSON directly following tools/check.py. Skip unknown optional fields. Never turn missing extra checks into zero. Local drafts without a SHA must be linked to the actual tested commit before sharing. Keep simulation and hardware batches separate. Require explicit operator confirmation and a public alias for hardware. Unmeasured stays unrun. Never substitute dry runs, invented scores or guessed hardware status.
4. Record failures against the observed revision. Use an issue for a new symptom, an update for retest or resolution. A patch alone warrants retest. Only mark verified after evidence from a matching test. Preserve failed runs. Compare only matching evaluation conditions.
5. One record per file. The filename stem must equal its ID. Prefer a timestamp and random suffix for run, issue and update IDs. Never include raw footage, device identifiers, house maps, credentials or private links. Keep the original evidence private.
6. Validate with `python3 -B tools/check.py`. Review the staged diff and commit only the new records. Push to tracker if authorized. On a concurrent push, fetch, reconcile unique records and validate again. Never force push. Verify the new records appear in the published feed before claiming synchronization.
7. Return the tested SHA, concise result, remaining issues and next trial. Propose a Notion update only when the finding changes the research direction or completes a milestone.


## Experiment numbers

Use `lane` set to `main` for the one continuation of a main experiment (E00 → E01 → E02), or `side` for alternatives (E01a, E01b, …). Descendants of a side branch stay on that branch (E01aa, E01ab, …). Use the first unused suggestion based on the parent's display number unless the user specifies a number. Keep `relation` set to `derived`.

The display number defaults to `id`. When renumbering, edit only the optional `number` field. Keep the original ID, filename and all references. Preserve existing child numbers. Check uniqueness across display numbers ignoring case.

## E01 · 3DGS / DovSG

E01 is an initialization goal. Leave its body empty until there are actual notes. Do not inherit the E00 remote-search protocol, add a checklist, or imply that integration or simulation has succeeded.

- For freeform notes, read the latest `_data/records/E01.json` first. Edit the `body` string as ordinary text, keeping the user's existing content. Reconcile an exported browser copy before replacing the shared file. The Notes panel loads this field from the shared feed. Optional lines starting with `변경:` and `결과:` appear on the card. Use the latest run's `change` and `result` fields for measured work. The latest run takes priority.
- For a run use `type`, `id`, `experiment`, `at`, `commit`, `env`, `operator` and a brief `result` string. Omit protocol and counts. Simulation may use an empty operator. Do not enter results without evidence.
- For offline handoff, return the updated E01.json so the user can import the body. A browser's local notes are available to agents only if exported. The tracker never launches robot code.
