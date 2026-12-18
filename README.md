# MiniAloha experiment map

The map opens on E01 with the DovSG replay, relocation graphs, point cloud, seven benchmark outcomes and data downloads. These are simulation results. E00 describes the remote-search protocol. E02 includes three rendered room videos covering nine staged scenarios. Its perception metrics are still unmeasured.

## Experiment pages

- Select a card to open its page on the right. It uses 56% of the desktop map and the full viewport on narrow screens. Collapse it with the double chevron or Escape. Select **Open page** or a card to return. Each Markdown heading also folds independently.
- Click **Edit** for the Markdown source and live preview. Select text for the formatting toolbar. Use Ctrl/Cmd+B, I or K for bold, italics or links. Click **Done** or press Ctrl/Cmd+Enter to return. Checklists are interactive in the rendered page.
- Use **Media**, drop files on the page body or paste files into the editor. The globe inserts a direct media URL or relative path. Images, video and audio use Markdown image syntax. Put two images on adjacent lines to compare them. The video title can specify a poster. HTML and script embeds are disabled.
- Open **⋯** to import Markdown or a matching experiment JSON, export either format, or copy a link. Imports replace only the page body after confirmation. The experiment ID, protocol, branch and run history stay intact. The structured protocol in E00 and its descendants remains available in **Experimental setup**.
- Edits are browser-local. Text uses local storage and uploaded files use IndexedDB. The app does not upload them. Export before changing browser, clearing site data or moving a standalone file. An export includes uploaded files as data URLs, but existing repository paths and external URLs remain references. A copied link shows the shared version to other people.
- The shared record is the Markdown `body` in `_data/records/<id>.json`. A line starting with `변경:` or `결과:` supplies a card summary. The latest run takes priority. For shared media, commit reviewed files under `evidence/<id>/` and use relative paths. Avoid committing base64 data or private media. The separate legacy E01 URL remains available for old bookmarks.

```md
## Relocation

![Annotated replay](evidence/E01/relocation-replay.mp4 "evidence/E01/replay-poster.jpg")

![Before](evidence/E01/graph-before.png)
![After](evidence/E01/graph-after.png)
```

### Offline copy

Open `index.html` with its adjacent `assets/` and `evidence/` folders. To refresh the snapshot and build a single HTML file, run the following command from this checkout.

```sh
python3 -B tools/standalone.py --update-seed --output ../MiniAloha-Experiments.html
```

The bundle inlines the files listed in `tools/publish.py`. Add new public media there after review. Markdown rendering uses the bundled markdown-it 15.0.3 under the MIT license.

## Deploy when Pages is already enabled

The target is [Anhyeonseo/Mobile-Bimanual-Home-Assistant](https://github.com/Anhyeonseo/Mobile-Bimanual-Home-Assistant). The tracker lives on a separate branch with its own history. Preparing it leaves the current website and all robot branches unchanged.

1. Extract the ZIP and open the folder containing this README. Use Python 3.10 or newer and GitHub CLI signed into a GitHub account with write access to the repository.
2. Run the commands below. The first checks the exact list of files locally. The second creates the public `tracker` branch, including E00, E01 and E02. It stops if the branch already exists.

```sh
python3 tools/publish.py
python3 tools/publish.py --prepare-branch
```

3. Review [the tracker branch](https://github.com/Anhyeonseo/Mobile-Bimanual-Home-Assistant/tree/tracker). Switching the source will replace the current documentation site at the project URL. The original files remain on `main`. To keep the documentation live, leave the source unchanged until you decide where to host the map.
4. To make the tracker the public site, an administrator selects **Deploy from a branch → tracker → / (root) → Save** in [Settings → Pages](https://github.com/Anhyeonseo/Mobile-Bimanual-Home-Assistant/settings/pages). Leave Jekyll enabled. To restore the documentation, select **main → / (root)** and save.
5. Wait for a successful Pages deployment from `tracker`. Open the [project site](https://anhyeonseo.github.io/Mobile-Bimanual-Home-Assistant/) and check that E00, E01 and E02 appear in the [published JSON](https://anhyeonseo.github.io/Mobile-Bimanual-Home-Assistant/records.json). The JSON check confirms the shared data is available even if the embedded map looks correct. Jekyll builds this feed from `_data/records` on each push.

For a separate public repository with Pages disabled, an administrator can use `python3 tools/publish.py --repo OWNER/REPO --publish` to create the branch and enable a new site. All committed records are public.

## Experiment numbers

Use the plus inside a card. Choose **메인** to continue the main line (E00 → E01 → E02) or **옆 분기** to branch from that card (E01a, E01b, …). Once a card has a main successor, new children default to side branches. You can also create a side branch first. The suggested number is editable.

Click the pencil beside an existing number in the details panel to change it. Numbers must be unique, ignoring case. Changing a number leaves its children, links, notes, runs and issues intact. The browser saves the change locally. To share it, download the experiment JSON and commit it under the original filename in `_data/records/`.

## Use the map

A solid blue arrow connects a parent experiment to a derived experiment. This is the only relationship in the legend. It says nothing about shared checkpoints or Git ancestry. New child records use `"relation": "derived"`.

- Only E00 has an illustration. Each child card shows a title, a change or goal, and the latest result. The Runs tab retains the full log and environment filters. Click Log run to add a record. Hardware tested means a confirmed batch exists, regardless of outcome.
- Enter a title to create an experiment. Structured experiments inherit the parent’s setup. A new commit under the same hypothesis only needs a run. Search with /, drag the board, and use Fit all to see the entire tree.
- The default protocol scores correct first-box choices divided by all trials, counting abstentions as misses. Extra checks are all additional inspections after the first, divided by the number of trials. Record one method, revision, protocol, configuration and environment per batch.
- For a run, enter the correct choices and total trials together, e.g. `7/10`. Hardware also requires operator confirmation. Omit extra checks if unmeasured. For an issue, type a single sentence. Use **Link commit** on a draft to add its tested Git SHA before sharing. Add a separate update after a change or retest. History remains visible.
- Drafts are local to this browser. Click the draft count to review them. Download each JSON record, or on the standard github.io site use **Open in GitHub** to review it in the new-file editor. Confirm the contents before committing. A writer can commit to the tracker branch. Other users can propose a change. Local attachments require export and review before publishing. Publish parent records first.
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
node tests/pages.cjs
```

Use the worktree command once per clone. If the branch is already local use `git worktree add ../aloha-tracker tracker`. Node 20+ is only needed for the UI logic tests. No server, secrets or browser tokens belong on this branch.
