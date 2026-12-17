"""Use an in-memory stub. No credentials or network required."""
import unittest
from unittest.mock import patch
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import publish

class Publication(unittest.TestCase):
    def setUp(self):
        self.meta = {'has_pages':False,'visibility':'public','permissions':{'admin':True}}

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
