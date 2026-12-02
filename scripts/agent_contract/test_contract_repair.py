import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from control_fixtures import NOTE, SOURCE_ROOT, build_fixture, run_gate
from migrate import migrate


class NoteGateTests(unittest.TestCase):
    def test_official_note_controls(self):
        cases = {
            'healthy': None, 'historical-healthy': None,
            'missing-field': "missing '- agent:",
            'invalid-status': "missing '- status: done|open'",
            'forged-import': 'unregistered historical import note',
            'unknown-without-import': 'unknown historical field requires registered import',
            'missing-reason': 'historical unknown is missing a reason',
            'missing-note-reason': 'missing a reason in note',
            'wrong-digest': 'historical original digest mismatch',
            'outside-baseline': 'outside frozen findings',
            'missing-marker': 'missing import marker',
        }
        for case, reason in cases.items():
            with self.subTest(case=case), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                build_fixture(root, case)
                process = run_gate(root)
                result = json.loads(process.stdout)
                self.assertEqual(process.returncode, int(reason is not None), process.stderr)
                self.assertEqual(result['verdict'], 'FAIL' if reason else 'PASS')
                if reason:
                    self.assertTrue(any(reason in r for r in result['reason']), result)

    def test_import_cannot_be_claimed_or_pass_a_dependency(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            build_fixture(root, 'historical-healthy')
            threads = root / 'docs/agents/discuss'
            threads.mkdir()
            imported = (root / NOTE).read_text()
            # A forged task-style Result in an imported record cannot grant pass.
            imported = imported.replace('- status: open', '- status: done')
            imported += '\n## Result -- eng/fixture-worker -- 2026-11-01 12:00 -- codex/fixture-model\n\n- outcome: pass\n'
            common = '- to_role: eng\n- to_agent: fixture-worker\n- to_model: fixture-model\n- kind: subtask\n- depends_on: none\n- revision: deadbeef\n'
            imported = imported.replace('- role: eng', common + '- role: eng')
            imported_name = '2026-11-01_1200_imported.md'
            normal_name = '2026-11-01_1201_dependent.md'
            (threads / imported_name).write_text(imported)
            normal = '# dependent\n\n- status: open\n- parent: CONTROL\n- subtask: NEXT\n' + common.replace('- depends_on: none', '- depends_on: IMPORT') + '\n## Post -- fixture\n\nDependent task.\n'
            (threads / normal_name).write_text(normal)
            columns = ['id','kind','parent','subtask','depends_on','revision','to_role','to_agent','to_model','from_role','from_agent','from_model','cli','thread','request']
            rows = []
            for name, subtask, dep in [(imported_name, 'IMPORT', 'none'), (normal_name, 'NEXT', 'IMPORT')]:
                rows.append(['Q-20261101-'+str(len(rows)+1),'subtask','CONTROL',subtask,dep,'deadbeef','eng','fixture-worker','fixture-model','reviews','reviewer','fixture-model','codex',name,'synthetic'])
            (threads / 'OPEN.md').write_text('| '+' | '.join(columns)+' |\n|'+'|'.join('---' for _ in columns)+'|\n'+''.join('| '+' | '.join(row)+' |\n' for row in rows))
            env = dict(os.environ, AGENT_COORD_ROOT=str(root), AGENT_MAILBOX_ALLOW_ANY_ROOT='1')
            for name, reason in [(imported_name, 'historical imports cannot be runnable owner work'), (normal_name, 'not complete')]:
                cmd = ['python3',str(SOURCE_ROOT/'scripts/agent_mailbox.py'),'start','--thread',name,'--role','eng','--agent','fixture-worker','--model','fixture-model','--cli','codex']
                result = subprocess.run(cmd, cwd=root, env=env, text=True, capture_output=True, timeout=30)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(reason, result.stderr)
                self.assertNotIn('## Claim --', (threads/name).read_text())

            # Poller and scheduler have their own dependency consumer. Exercise
            # both public read-only CLIs, not only agent_mailbox internals.
            runtime = root/'docs/agents/RUNTIME.md'
            runtime.write_text('# runtime\n\n| id | role | agent | model | cli | session | worktree | state | capabilities | heartbeat |\n|---|---|---|---|---|---|---|---|---|---|\n')
            poll = subprocess.run(['python3',str(SOURCE_ROOT/'scripts/agent_poll_self.py'),'--agent','fixture-worker','--model','fixture-model','--json'],cwd=root,env=env,text=True,capture_output=True,timeout=30)
            self.assertEqual(poll.returncode,0,poll.stderr)
            report=json.loads(poll.stdout)
            self.assertFalse(report['ready'],report)
            self.assertTrue(any(r['reason'] == 'waiting for IMPORT' for r in report['mine']),report)
            (threads/imported_name).write_text((threads/imported_name).read_text().replace('- status: done','- status: open'))
            poll = subprocess.run(['python3',str(SOURCE_ROOT/'scripts/agent_poll_self.py'),'--agent','fixture-worker','--model','fixture-model','--json'],cwd=root,env=env,text=True,capture_output=True,timeout=30)
            self.assertEqual(poll.returncode,0,poll.stderr)
            report=json.loads(poll.stdout)
            self.assertTrue(any('historical imports' in r['reason'] for r in report['mine']),report)
            scheduler = subprocess.run(['python3',str(SOURCE_ROOT/'scripts/agent_scheduler.py'),'--json'],cwd=root,env=env,text=True,capture_output=True,timeout=30)
            self.assertEqual(scheduler.returncode,0,scheduler.stderr)
            report=json.loads(scheduler.stdout)
            self.assertIn('historical imports',json.dumps(report))
            self.assertNotIn('"action": "dispatch"',json.dumps(report))


class MigrationTests(unittest.TestCase):
    def plan(self, root, rename=True):
        (root/'old.md').write_bytes(b'# original\n')
        return {'schema':'agent-document-migration-v1','entries':[{'old_path':'old.md','new_path':'new.md' if rename else 'old.md','before_sha256':hashlib.sha256(b'# original\n').hexdigest(),'after_text':'# repaired\n'}]}

    def test_preview_apply_and_idempotence_through_cli(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            plan = self.plan(root)
            path = root/'plan.json';path.write_text(json.dumps(plan))
            command = ['python3',str(SOURCE_ROOT/'scripts/agent_contract/migrate.py'),'--root',str(root),'--plan',str(path)]
            for extra, count in [([],1),(['--apply'],1),([],0),(['--apply'],0)]:
                result = subprocess.run(command+extra, text=True, capture_output=True, timeout=30)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                self.assertEqual(json.loads(result.stdout)['changes'],count)
                if extra:self.assertEqual((root/'new.md').read_text(),'# repaired\n')
            self.assertFalse((root/'old.md').exists())

    def test_drift_collision_traversal_and_duplicate_refuse_before_mutation(self):
        for case in ['drift','collision','traversal','duplicate','symlink']:
            with self.subTest(case=case), tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);plan=self.plan(root)
                if case=='drift':(root/'old.md').write_text('concurrent edit\n')
                elif case=='collision':(root/'new.md').write_text('other owner\n')
                elif case=='traversal':plan['entries'][0]['new_path']='../escape.md'
                elif case=='duplicate':plan['entries'].append(dict(plan['entries'][0]))
                elif case=='symlink':(root/'new.md').symlink_to(root/'old.md')
                before={p.name:p.read_bytes() for p in root.iterdir()}
                with self.assertRaises(ValueError):migrate(root,plan,True)
                self.assertEqual(before,{p.name:p.read_bytes() for p in root.iterdir()})

    def test_all_inputs_checked_before_first_write(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);plan=self.plan(root,False)
            plan['entries'].append({'old_path':'missing.md','new_path':'missing.md','before_sha256':'wrong','after_text':'new'})
            with self.assertRaises(ValueError):migrate(root,plan,True)
            self.assertEqual((root/'old.md').read_bytes(),b'# original\n')

    def test_unrelated_note_retained(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);plan=self.plan(root)
            (root/'other.md').write_text('other worker\n')
            migrate(root,plan,True)
            self.assertEqual((root/'other.md').read_text(),'other worker\n')


if __name__ == '__main__':
    unittest.main()
