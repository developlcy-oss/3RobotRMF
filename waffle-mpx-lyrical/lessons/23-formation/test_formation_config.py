"""formation_config 단위 시험."""

import os
import unittest
from pathlib import Path

from formation_config import load, select

HERE = Path(__file__).resolve().parent
CONFIG = HERE / 'config' / 'formation.yaml'
RMF_ENV = HERE / '..' / '..' / 'Script Bash' / 'rmf_real_env.bash'


def base_config():
    return {
        'target_gap_m': 0.8,
        'gap_tolerance_m': 0.1,
        'min_safe_distance_m': 0.5,
        'leave_battery_pct': 40,
        'full_battery_pct': 95,
        'manual_return_min_pct': 50,
        'battery_empty_v': 10.5,
        'battery_full_v': 12.3,
        'motor_cutoff_v': 11.0,
        'peer_domain': 90,
        'rmf_domain': 31,
        'robots': {
            'waffle1': {'domain': 59, 'host': 'pa22.local'},
            'waffle2': {'domain': 60, 'host': 'pa3rpi.local'},
            'waffle3': {'domain': 61, 'host': 'pa05.local'},
            'waffle4': {'domain': 62, 'host': 'papimon.local'},
        },
    }


def write_yaml(path, data):
    import yaml
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding='utf-8')


class FormationConfigTest(unittest.TestCase):
    def test_load_real_config(self):
        cfg = load(CONFIG)
        self.assertEqual(cfg['rmf_domain'], 31)
        self.assertEqual(cfg['peer_domain'], 90)
        self.assertEqual(list(cfg['robots'].keys()), ['waffle1', 'waffle2', 'waffle3', 'waffle4'])
        self.assertEqual(cfg['robots']['waffle4']['domain'], 62)
        self.assertEqual(cfg['robots']['waffle4']['host'], 'papimon.local')

    def test_load_rejects_bad_configs(self):
        import tempfile, yaml
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / 'c.yaml'
            cases = []
            c = base_config(); del c['robots']; cases.append(c)
            c = base_config(); c['robots'] = {}; cases.append(c)
            c = base_config(); c['robots']['waffle5'] = {'domain': 59, 'host': 'x.local'}; cases.append(c)  # dup domain
            c = base_config(); c['peer_domain'] = 59; cases.append(c)
            c = base_config(); c['peer_domain'] = 31; cases.append(c)
            c = base_config(); c['rmf_domain'] = 60; cases.append(c)
            c = base_config(); c['robots']['waffle1']['domain'] = 102; cases.append(c)
            c = base_config(); c['robots']['waffle1']['domain'] = -1; cases.append(c)
            c = base_config(); c['robots']['waffle1']['host'] = ''; cases.append(c)
            c = base_config(); del c['robots']['waffle1']['host']; cases.append(c)
            c = base_config(); c['peer_domain'] = 200; cases.append(c)
            for bad in cases:
                write_yaml(p, bad)
                with self.assertRaises(ValueError, msg=bad):
                    load(p)

    def test_select_defaults_and_robots_env(self):
        cfg = load(CONFIG)
        old = os.environ.get('ROBOTS')
        try:
            os.environ.pop('ROBOTS', None)
            self.assertEqual(select(cfg, None), ['waffle1', 'waffle2', 'waffle3', 'waffle4'])
            os.environ['ROBOTS'] = 'waffle1 waffle2 waffle3'
            self.assertEqual(select(cfg, None), ['waffle1', 'waffle2', 'waffle3'])
            os.environ['ROBOTS'] = 'waffle3 waffle1'
            self.assertEqual(select(cfg, None), ['waffle3', 'waffle1'])
        finally:
            if old is None:
                os.environ.pop('ROBOTS', None)
            else:
                os.environ['ROBOTS'] = old

    def test_select_rejects_unknown_and_duplicate(self):
        cfg = load(CONFIG)
        with self.assertRaises(ValueError):
            select(cfg, ['waffle1', 'waffle9'])
        with self.assertRaises(ValueError):
            select(cfg, ['waffle1', 'waffle1'])
        with self.assertRaises(ValueError):
            select(cfg, [])

    def test_matches_rmf_real_env_robot_table(self):
        if not RMF_ENV.exists():
            self.skipTest('rmf_real_env.bash 없음')
        text = RMF_ENV.read_text(encoding='utf-8')
        # ROBOT_TABLE 블록에서 "name domain host ..." 줄 추출
        rows = []
        in_table = False
        for line in text.splitlines():
            if line.startswith("ROBOT_TABLE='"):
                in_table = True
                continue
            if in_table:
                if line.strip() == "'":
                    break
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                parts = line.split()
                if len(parts) >= 3:
                    name, domain, host = parts[0], int(parts[1]), parts[2]
                    host_only = host.split('@', 1)[-1]
                    rows.append((name, domain, host_only))
        self.assertTrue(rows, 'ROBOT_TABLE 파싱 실패')
        cfg = load(CONFIG)
        cfg_rows = [(name, spec['domain'], spec['host']) for name, spec in cfg['robots'].items()]
        self.assertEqual(cfg_rows, rows)


if __name__ == '__main__':
    unittest.main()
