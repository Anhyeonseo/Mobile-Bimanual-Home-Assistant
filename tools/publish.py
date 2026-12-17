"""Create a new tracker branch, optionally enabling Pages. Never replace existing refs."""
import argparse
import json
import re
import shutil
import subprocess
from pathlib import Path
import sys
import check

ROOT = Path(__file__).resolve().parents[1]
REPO = 'Anhyeonseo/Mobile-Bimanual-Home-Assistant'
BRANCH = 'tracker'

def github(path, payload=None):
    cmd = ['gh', 'api', '--hostname', 'github.com', path]
    if payload is not None:
        cmd.extend(['--method', 'POST', '--input', '-'])
    result = subprocess.run(cmd, input=json.dumps(payload) if payload is not None else None,
                            capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or 'GitHub request failed')
    return json.loads(result.stdout or '{}')

def files():
    errors = check.validate()
    if errors:
        raise ValueError('\n'.join(errors))
    paths = [ROOT / f for f in ['index.html', 'records.json', '_config.yml', 'README.md',
             'AGENTS.md', 'tools/check.py', 'tools/publish.py', 'tests/test_check.py',
             'tests/smoke.cjs', 'tests/test_publish.py']]
    paths += sorted(check.RECORDS.glob('*.json'))
    result = []
    for path in paths:
        if not path.is_file() or path.is_symlink() or ROOT not in path.resolve().parents:
            raise ValueError(f'Expected a regular package file: {path.name}')
        result.append(dict(path=path.relative_to(ROOT).as_posix(), mode='100644', type='blob',
                           content=path.read_text(encoding='utf-8')))
    return result

def publish(repo, tree, *, prepare_branch=False):
    base = 'repos/' + repo
    meta = github(base)
    permissions = meta.get('permissions', {})
    if meta.get('visibility') != 'public':
        raise ValueError('This installer targets public repositories only.')
    if prepare_branch:
        if not (permissions.get('push') or permissions.get('admin')):
            raise ValueError('Use a GitHub CLI account with write access to create the tracker branch.')
        if meta.get('has_pages') is not True:
            raise ValueError('--prepare-branch requires an existing Pages site. No changes made.')
    else:
        if not permissions.get('admin'):
            raise ValueError('Use the repository administrator’s GitHub CLI account to enable Pages.')
        if meta.get('has_pages') is not False:
            raise ValueError('A Pages site exists or its status is unknown. No changes made.')
    refs = github(base + '/git/matching-refs/heads/' + BRANCH)
    if any(r['ref'] == 'refs/heads/' + BRANCH for r in refs):
        raise ValueError('The tracker branch already exists. Check Settings → Pages. No changes made.')
    tree_sha = github(base + '/git/trees', {'tree': tree})['sha']
    sha = github(base + '/git/commits', {'message':'Set up the MiniAloha experiment map with E00 and E01',
                                        'parents': [], 'tree': tree_sha})['sha']
    github(base + '/git/refs', {'ref': 'refs/heads/' + BRANCH, 'sha': sha})
    print('Created tracker at', sha)
    if prepare_branch:
        print('Pages settings are unchanged. To switch the site, a repository administrator can open')
        print(f'https://github.com/{repo}/settings/pages')
        print('and select Settings → Pages → Deploy from a branch → tracker → / (root) → Save.')
        return
    try:
        pages = github(base + '/pages', {'source': {'branch': BRANCH, 'path': '/'}})
    except (RuntimeError, ValueError):
        print('Branch created. To finish, select Deploy from a branch → tracker → / (root) in Settings → Pages.', file=sys.stderr)
        raise
    print('Pages build requested. Check deployment at', pages.get('html_url') or 'https://github.com/'+repo+'/settings/pages')

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--repo', default=REPO, help='Public GitHub owner/repo')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--publish', action='store_true', help='Create tracker and enable a new Pages site')
    mode.add_argument('--prepare-branch', action='store_true',
                      help='Create only the public tracker branch for an existing Pages site')
    a = p.parse_args()
    if not re.fullmatch(r'[a-zA-Z0-9_-]+/[a-zA-Z0-9_.-]+', a.repo):
        p.error('expected OWNER/REPO')
    tree = files()
    print('Destination:', a.repo, 'on branch', BRANCH)
    print('Public files:', ', '.join(x['path'] for x in tree))
    if not (a.publish or a.prepare_branch):
        print('Dry run only. No GitHub requests were made.')
        return
    if not shutil.which('gh'):
        raise RuntimeError('Install GitHub CLI, then sign in with gh auth login.')
    publish(a.repo, tree, prepare_branch=a.prepare_branch)

if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, OSError) as exc:
        sys.exit(str(exc))
