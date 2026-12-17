# MiniAloha experiment map

E00 asks which box the robot should check first after a remote disappears into a moving box. The two containers and remote are an illustration. No trials or hardware outcomes are preloaded.

## Deploy when Pages is already enabled

The target is [Anhyeonseo/Mobile-Bimanual-Home-Assistant](https://github.com/Anhyeonseo/Mobile-Bimanual-Home-Assistant). The tracker lives on a separate branch with its own history. Preparing it leaves the current website and all robot branches unchanged.

1. Extract the ZIP and open the folder containing this README. Use Python 3.10 or newer and GitHub CLI signed into a GitHub account with write access to the repository.
2. Run the commands below. The first checks the exact list of files locally. The second creates the public `tracker` branch, including E00 and E01. It stops if the branch already exists.

```sh
python3 tools/publish.py
python3 tools/publish.py --prepare-branch
```

3. Review [the tracker branch](https://github.com/Anhyeonseo/Mobile-Bimanual-Home-Assistant/tree/tracker). Switching the source will replace the current documentation site at the project URL. The original files remain on `main`. To keep the documentation live, leave the source unchanged until you decide where to host the map.
4. To make the tracker the public site, an administrator selects **Deploy from a branch → tracker → / (root) → Save** in [Settings → Pages](https://github.com/Anhyeonseo/Mobile-Bimanual-Home-Assistant/settings/pages). Leave Jekyll enabled. To restore the documentation, select **main → / (root)** and save.
5. Wait for a successful Pages deployment from `tracker`. Open the [project site](https://anhyeonseo.github.io/Mobile-Bimanual-Home-Assistant/) and check that E00 and E01 appear in the [published JSON](https://anhyeonseo.github.io/Mobile-Bimanual-Home-Assistant/records.json). The JSON check confirms the shared data is available even if the embedded map looks correct. Jekyll builds this feed from `_data/records` on each push.

For a separate public repository with Pages disabled, an administrator can use `python3 tools/publish.py --repo OWNER/REPO --publish` to create the branch and enable a new site. All committed records are public.

## E01 · DovSG simulation integration

The map opens on E01. The goal is to integrate the public DovSG code into MiniAloha and run it in simulation. The notes start empty.

Type directly in Notes. Text is saved locally in your browser. Download E01.json to hand it to your coding agent, or use the upload icon to import the agent's edited body. An import changes the notes only. If an updated shared note conflicts with your local copy you can compare both. To share changes on Pages, reconcile and commit the updated `_data/records/E01.json`. The standalone HTML contains the initial snapshot.

For E01, lines starting with `변경:` and `결과:` in Notes can supply the card summary. The latest run takes priority. Log runs with a short free-text outcome. The scoring instructions below apply to E00. New branches off E01 also start with an empty note.

## Experiment numbers

Use the plus inside a card. Choose **메인** to continue the main line (E00 → E01 → E02) or **옆 분기** to branch from that card (E01a, E01b, …). Once a card has a main successor, new children default to side branches. You can also create a side branch first. The suggested number is editable.

Click the pencil beside an existing number in the details panel to change it. Numbers must be unique, ignoring case. Changing a number leaves its children, links, notes, runs and issues intact. The browser saves the change locally. To share it, download the experiment JSON and commit it under the original filename in `_data/records/`.

## Use the map

A solid blue arrow connects a parent experiment to a derived experiment. This is the only relationship in the legend. It says nothing about shared checkpoints or Git ancestry. New child records use `"relation": "derived"`.

- Only E00 has an illustration. Each child card shows a title, a change or goal, and the latest result. The Runs tab retains the full log and environment filters. Click Log run to add a record. Hardware tested means a confirmed batch exists, regardless of outcome.
- Enter a title to create an experiment. Structured experiments inherit the parent’s setup. A new commit under the same hypothesis only needs a run. Search with /, drag the board, and use Fit all to see the entire tree.
- The default protocol scores correct first-box choices divided by all trials, counting abstentions as misses. Extra checks are all additional inspections after the first, divided by the number of trials. Record one method, revision, protocol, configuration and environment per batch.
- For a run, enter the correct choices and total trials together, e.g. `7/10`. Hardware also requires operator confirmation. Omit extra checks if unmeasured. For an issue, type a single sentence. Use **Link commit** on a draft to add its tested Git SHA before sharing. Add a separate update after a change or retest. History remains visible.
- Drafts are local to this browser. Click the draft count to review them. Download each JSON record, or on the standard github.io site use **Open in GitHub** to review it in the new-file editor. Confirm the contents before committing. A writer can commit to the tracker branch, other users can propose a change. Publish parent records first.
- Pages checks for updates every minute while visible. An exact matching draft clears when its committed data appears. If two people chose the same experimental ID, export the local records before discarding the conflicting drafts, assign a new ID and correct the references. An unavailable feed is flagged in the map.
- The standalone HTML opens offline with the initial setup. It can save drafts and download individual files or a combined snapshot from Run history. It does not publish or pull records. Use the hosted site for shared results.

## Agent workflow

Agent instructions live in AGENTS.md. A coding agent working in another checkout needs to be directed to read this file. The HTML itself never starts an agent or commits to GitHub. Keep the data branch in its own Git worktree, separate from rapid development and the hardware checkout.

```sh
git fetch origin
git worktree add -b tracker --track ../aloha-tracker origin/tracker
cd ../aloha-tracker
python3 -B tools/check.py
python3 -B -m unittest discover -s tests
node tests/smoke.cjs
```

Use the worktree command once per clone. If the branch is already local use `git worktree add ../aloha-tracker tracker`. Node 20+ is only needed for the UI logic tests. No server, secrets or browser tokens belong on this branch.
