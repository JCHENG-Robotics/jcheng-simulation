"""Read-only protected-tree mtime audit; output stays inside piper_kit."""
import argparse
import datetime
import json
import os
from pathlib import Path
import subprocess

ROOT = Path.home() / 'wyt/piper_kit'


def audit():
    result = {
        'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'head': subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip(),
        'git_status': subprocess.check_output(['git', '-C', str(ROOT), 'status', '--short'], text=True),
        'protected': {},
    }
    for label in ('rjx', 'dataset', 'models'):
        base = Path.home() / label
        records = {}
        errors = []
        def record(p):
            try:
                st = p.lstat()
                records[str(p)] = [st.st_mtime_ns, st.st_size, st.st_mode]
            except OSError as exc:
                errors.append([str(p), str(exc)])
        record(base)
        for folder, dirs, files in os.walk(base, followlinks=False, onerror=lambda e: errors.append(str(e))):
            for name in dirs + files:
                record(Path(folder) / name)
        latest = sorted(([v[0], k] for k, v in records.items()), reverse=True)[:40]
        result['protected'][str(base)] = {
            'entries': len(records), 'latest': latest, 'records': records, 'errors': errors,
        }
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    parser.add_argument('--before')
    args = parser.parse_args()
    out = Path(args.out).expanduser().resolve()
    if not out.is_relative_to(ROOT.resolve()):
        raise RuntimeError('Output must stay inside piper_kit')
    data = audit()
    if args.before:
        before = json.loads(Path(args.before).read_text())
        data['comparison'] = {}
        for base, now in data['protected'].items():
            old = before['protected'][base]['records']
            records = now['records']
            data['comparison'][base] = {
                'added': sorted(set(records) - set(old)),
                'removed': sorted(set(old) - set(records)),
                'changed': {p: {'before': old[p], 'after': records[p]} for p in sorted(set(old) & set(records)) if old[p] != records[p]},
            }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({k: v for k, v in data.items() if k != 'protected'}, ensure_ascii=False, indent=2))
    for base, info in data['protected'].items():
        print(base, 'entries:', info['entries'], 'errors:', len(info['errors']), 'latest:', info['latest'][:2])
