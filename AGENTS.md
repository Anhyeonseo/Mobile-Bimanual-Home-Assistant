# MiniAloha tracker branch

Treat this branch as a public experiment log. The project Notion holds research goals and decisions. Robot source, configs and development commits belong on their own branches. Do not merge this branch into main or run robot controls from the tracker.

## AlohaMini experiment reporting

Every coding agent must check for reportable results before finishing an AlohaMini task. Include failed runs, regressions, retests and meaningful changes that could not be tested. If several agents collaborate, the lead collects their evidence and asks once per experiment. Skip routine edits that produce no experimental finding.

1. Find the separate `tracker` checkout for `Anhyeonseo/Mobile-Bimanual-Home-Assistant`. Check `git worktree list` and `~/Documents/ChatGPT/AlohaMini/aloha-tracker`. Verify the repository and branch. Read its `AGENTS.md`, current `_data/records/*.json` and relevant issues. If the checkout is unavailable, consult the [published records](https://anhyeonseo.github.io/Mobile-Bimanual-Home-Assistant/records.json). Keep the code worktree on its current branch.
2. Match the result to the experiment's goal, setup, baseline and lineage. Prefer a page named by the user. A repeat, fix or new commit under the same question belongs on the existing page. Local scenario numbers can differ from tracker IDs.
3. **Ask before writing.** Summarize the finding and proposed evidence, then ask whether to append it to the matching page by number and title. If no page fits, ask whether to create a new child under the experiment whose method or baseline the work builds on most directly. Give the proposed number, title, parent number and title, main or side lane, and one reason for the choice. If the match is ambiguous, offer the best candidates. Use E00 for an independent direction when no closer parent fits.
4. Wait for approval unless the user already explicitly authorized that update or creation. Permission to change code alone does not authorize a tracker edit. On refusal or no reply, leave the tracker untouched and report the result in chat. If the tracker is inaccessible, provide the proposed Markdown and identify the missing access.
5. After approval, reread the target and recheck IDs. Append a dated Markdown entry to the experiment's `body` in `_data/records/<id>.json`, creating the approved child first if needed. Preserve prior findings and media. Include what changed, test conditions, measured results or failure, limitations and next trial. Embed reviewed evidence inline. Label untested work and dirty working trees explicitly. Only attach run records to the actual clean revision tested.
6. Follow the tracker guide for validation and snapshot refresh. Report the page ID, validation result and whether the change is local or published. Respect the code worktree's Git instructions. Page approval alone does not authorize staging, committing, pushing or publishing.

## Recording approved results

1. Work in the dedicated tracker checkout. Before a write, check its status and refresh with `git pull --ff-only` when clean and online. If offline, identify the edit as local and reconcile it before publication. If the approved target, parent or lane has changed, confirm the new destination. Preserve other contributors' drafts.
2. For an approved new experiment, create one file in `_data/records/` with a unique stable `id`, `type` set to `experiment`, the parent’s stable ID in `parent`, and the approved `title`, `lane` and Markdown `body`. Use `layout` set to `freeform` for a freeform follow-up. Override inherited question, setup, comparison, metrics or protocol only when changed. Use `relation: "derived"` for a child. Older child records without the field default to the same relationship. E00 is the root. One graph node represents one experiment, not every edit.
3. In addition to the page entry, record each tested behavior-changing commit using the full clean tested SHA from the code worktree, the actual UTC time, method, environment, public config/checkpoint identifier and measured totals. Write JSON directly following tools/check.py. Skip unknown optional fields. Never turn missing extra checks into zero. Local drafts without a SHA must be linked to the actual tested commit before sharing. Keep simulation and hardware batches separate. Require explicit operator confirmation and a public alias for hardware. Unmeasured stays unrun. Never substitute dry runs, invented scores or guessed hardware status.
4. Record failures against the observed revision. Use an issue for a new symptom, an update for retest or resolution. A patch alone warrants retest. Only mark verified after evidence from a matching test. Preserve failed runs. Compare only matching evaluation conditions.
5. One record per file. The filename stem must equal its ID. Prefer a timestamp and random suffix for run, issue and update IDs. Never include raw footage, device identifiers, house maps, credentials or private links. Keep the original evidence private.
6. Refresh the snapshot and run the checks below. Review the diff. Only stage or commit the approved records, evidence and associated snapshot changes when authorized. Push to `tracker` only with explicit authorization. On a concurrent push, fetch, reconcile unique records and validate again. Never force push. Verify the new records appear in the published feed before claiming synchronization.
7. Return the tested SHA when available, concise result, remaining issues and next trial. Propose a Notion update only when the finding changes the research direction or completes a milestone.


## Experiment numbers

For example, a rerun of the DovSG integration belongs on E01. Changes to room layouts or camera viewpoints for the environment study belong on E02. A new object identity recovery method based on the E01 baseline could branch from E01 as E01a if that number is available. Check current records before proposing any ID.

Use `lane` set to `main` for the one continuation of a main experiment (E00 → E01 → E02), or `side` for alternatives (E01a, E01b, …). Descendants of a side branch stay on that branch (E01aa, E01ab, …). Use the first unused suggestion based on the parent's display number unless the user specifies a number. Keep `relation` set to `derived`.

The display number defaults to `id`. When renumbering, edit only the optional `number` field. Keep the original ID, filename and all references. Preserve existing child numbers. Check uniqueness across display numbers ignoring case.

## Markdown experiment pages

Read the latest record before editing its `body` Markdown. Preserve existing observations and reconcile any exported browser copy before replacing a shared page. The browser stores local text and attachments separately. Export Markdown or JSON to hand off local changes. Avoid publishing private files, `attachment:` tokens or base64 media. Put reviewed simulation media in `evidence/<id>/` and use `![caption](evidence/<id>/file.mp4)` or the equivalent image syntax. List new public assets in `tools/publish.py` for the offline bundle. Raw HTML is disabled.

Lines starting with `변경:` and `결과:` supply card summaries. The latest run's `change` and `result` take priority. Markdown is available for both structured and freeform experiments. Preserve the existing protocol, scoring and history independently of page edits.

E01 contains the recorded Isaac Sim 6.0.1 RC7 DovSG baseline. Its seven scenario numbers are local test IDs. Tracker E02 is a separate follow-up. Keep the original evidence URL for existing bookmarks. For E01 runs use `type`, `id`, `experiment`, `at`, `commit`, `env`, `operator` and a brief `result` string. Omit protocol and counts. Simulation may use an empty operator. Do not enter results without evidence.

After changing records, refresh the offline snapshot with `python3 -B tools/standalone.py --update-seed`. Validate with `python3 -B tools/check.py`, `python3 -B -m unittest discover -s tests`, `node tests/smoke.cjs` and `node tests/pages.cjs`.
