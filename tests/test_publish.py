"""Use an in-memory stub. No credentials or network required."""
import base64
import shutil
import tempfile
import unittest
from unittest.mock import patch
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import publish

class Publication(unittest.TestCase):
    def setUp(self):
        self.meta = {'has_pages':False,'visibility':'public','permissions':{'admin':True}}

    def test_public_bundle(self):
        tree = {item['path']: item for item in publish.files()}
        self.assertIn('_data/records/E01.json', tree)
        self.assertIn('tests/pages.cjs', tree)
        for filename in ('markdown-it.min.js', 'markdown-it.LICENSE.txt', 'page.css', 'page.js'):
            self.assertIn('assets/' + filename, tree)
        for filename in ('graph-before.json', 'graph-after.json', 'graph-delta.json', 'relocation-metrics.csv'):
            self.assertIn('evidence/E01/' + filename, tree)
        for filename in ('relocation-replay.mp4', 'replay-poster.jpg', 'graph-before.png',
                         'graph-after.png', 'single-view-graph.png', 'tabletop-centroids.png'):
            path = 'evidence/E01/' + filename
            self.assertEqual(tree[path]['encoding'], 'base64')
            self.assertEqual(base64.b64decode(tree[path]['content'], validate=True),
                             (publish.ROOT / path).read_bytes())

    def test_e02_room_videos(self):
        files = {item['path']: item for item in publish.files()}
        for room in ('living-room', 'workshop', 'break-room'):
            path = f'evidence/E02/{room}.mp4'
            self.assertEqual(files[path]['encoding'], 'base64')
            self.assertEqual(base64.b64decode(files[path]['content'], validate=True),
                             (publish.ROOT / path).read_bytes())

    def test_allowlist_and_symlink_guard(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            shutil.copytree(publish.ROOT / '_data' / 'records', root / '_data' / 'records')
            for name in publish.PUBLIC_FILES:
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).touch()
            private = ('assets/local.js', 'evidence/E01/raw.mp4', 'evidence/E01/private.json')
            for name in private:
                (root / name).write_text('private')
            with patch.object(publish, 'ROOT', root):
                self.assertTrue(set(private).isdisjoint(entry['path'] for entry in publish.files()))
                (root / 'assets').rename(root / 'unreviewed')
                (root / 'assets').symlink_to(root / 'unreviewed', target_is_directory=True)
                with self.assertRaisesRegex(ValueError, 'regular package file'):
                    publish.files()

    def test_binary_files_uploaded_after_safety_checks(self):
        text = dict(path='index.html', type='blob', mode='100644', content='실험')
        video = dict(path='evidence/E01/relocation-replay.mp4', type='blob', mode='100644',
                     encoding='base64', content='/wA=')
        existing = [{'ref': 'refs/heads/tracker'}]
        with patch.object(publish, 'github', side_effect=[self.meta, existing]) as api:
            with self.assertRaises(ValueError):
                publish.publish('example/demo', [text, video])
            self.assertEqual(api.call_count, 2)
        replies = [self.meta, [], {'sha':'binary'}, {'sha':'tree'}, {'sha':'new'}, {}, {}]
        with patch.object(publish, 'github', side_effect=replies) as api, patch('builtins.print'):
            publish.publish('example/demo', [text, video])
        calls = [call.args for call in api.call_args_list]
        self.assertEqual(calls[2], ('repos/example/demo/git/blobs', {'encoding':'base64', 'content':'/wA='}))
        ref = dict(path=video['path'], type='blob', mode='100644', sha='binary')
        self.assertEqual(calls[3], ('repos/example/demo/git/trees', {'tree':[text, ref]}))
        self.assertEqual(video['content'], '/wA=')

    def test_first_site(self):
        with patch.object(publish, 'github', side_effect=[self.meta, [], {'sha':'tree'}, {'sha':'new'}, {}, {'html_url':'example'}]) as api:
            with patch('builtins.print'):
                publish.publish('example/demo', [])
            body = [c.args for c in api.call_args_list]
            self.assertEqual(body[3][1]['parents'], [])
            self.assertEqual(body[4][1], {'ref':'refs/heads/tracker','sha':'new'})
            self.assertEqual(body[5][1]['source'], {'branch':'tracker','path':'/'})

    def test_refuse_override(self):
        for case in [[dict(self.meta,has_pages=True)], [dict(self.meta,permissions={'admin':False})],
                     [dict(self.meta,visibility='private')], [self.meta, [{'ref':'refs/heads/tracker'}]]]:
            with patch.object(publish, 'github', side_effect=case) as api:
                with self.assertRaises(ValueError):
                    publish.publish('example/demo', [])
                self.assertTrue(all(len(call.args)==1 for call in api.call_args_list))

    def test_prepare_branch_only(self):
        for permissions in ({'admin': True}, {'push': True, 'admin': False}):
            meta = dict(self.meta, has_pages=True, permissions=permissions)
            with self.subTest(permissions=permissions), patch.object(
                    publish, 'github', side_effect=[meta, [], {'sha':'tree'}, {'sha':'new'}, {}]) as api:
                with patch('builtins.print') as output:
                    publish.publish('example/demo', [], prepare_branch=True)
                calls = [c.args for c in api.call_args_list]
                self.assertEqual([c[0] for c in calls], ['repos/example/demo' + suffix for suffix in
                                 ('', '/git/matching-refs/heads/tracker', '/git/trees', '/git/commits', '/git/refs')])
                self.assertEqual(calls[3][1]['parents'], [])
                self.assertEqual(calls[4][1], {'ref':'refs/heads/tracker','sha':'new'})
                output.assert_any_call('https://github.com/example/demo/settings/pages')

    def test_prepare_branch_refuses_unsafe_target(self):
        meta = dict(self.meta, has_pages=True)
        for case in [[self.meta], [dict(meta, has_pages=None)], [dict(meta, permissions={'pull': True})],
                     [dict(meta, visibility='private')], [meta, [{'ref':'refs/heads/tracker'}]]]:
            with self.subTest(case=case), patch.object(publish, 'github', side_effect=case) as api:
                with self.assertRaises(ValueError):
                    publish.publish('example/demo', [], prepare_branch=True)
                self.assertTrue(all(len(call.args)==1 for call in api.call_args_list))

    def test_cli_modes(self):
        with patch.object(publish, 'publish') as send, patch('builtins.print'), patch('shutil.which', return_value='gh'):
            with patch.object(sys, 'argv', ['publish.py']):
                publish.main()
                send.assert_not_called()
            with patch.object(sys, 'argv', ['publish.py', '--prepare-branch']):
                publish.main()
                send.assert_called_once_with(publish.REPO, publish.files(), prepare_branch=True)
            with patch.object(sys, 'argv', ['publish.py', '--publish', '--prepare-branch']), patch('sys.stderr'):
                with self.assertRaises(SystemExit):
                    publish.main()
                send.assert_called_once()

if __name__ == '__main__':
    unittest.main()
