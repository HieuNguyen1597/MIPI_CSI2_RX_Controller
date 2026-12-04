#!/usr/bin/env python3
# File        : cov_summary.py
# Description : Tables of a regression for the Coverage Report, in Markdown, from a results
#               folder (make summary):
#               - regress.txt: runs, PASS and FAIL per test and per configuration, and the runs
#                 that failed;
#               - the log of each run: the coverage of each covergroup in that run, printed by the
#                 environment, as the highest value reached by any single run (the coverage of
#                 the regression is the merged database);
#               - cov/summary.txt, cov/covergroups.txt and cov/code_uncovered.txt, written by
#                 make cov-report, copied as they are.
#               Python 3 standard library only.

import argparse
import os
import re
import sys

RUN_RE = re.compile(r'^(\S+) (\S+) (\S+) seed=(\S+) (PASS|FAIL) rc=(\S+) log=(\S+)')
COV_RE = re.compile(r'coverage of this run \(%\):(.*)$')


def read_runs(results):
    """Runs listed in regress.txt, in order."""
    path = os.path.join(results, 'regress.txt')
    runs = []
    header = []
    if not os.path.isfile(path):
        return header, runs
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.rstrip('\n')
            if line.startswith('#'):
                header.append(line[1:].strip())
                continue
            m = RUN_RE.match(line)
            if m:
                mode, cfg, test, seed, status, rc, log = m.groups()
                runs.append({'mode': mode, 'cfg': cfg, 'test': test, 'seed': seed,
                             'status': status, 'rc': rc, 'log': log})
    return header, runs


def read_cov(results, runs):
    """Highest coverage of each covergroup over the runs, and the run that reached it."""
    best = {}
    for r in runs:
        path = os.path.join(results, r['log'])
        if not os.path.isfile(path):
            continue
        with open(path, encoding='utf-8', errors='replace') as f:
            for line in f:
                m = COV_RE.search(line)
                if not m:
                    continue
                tok = m.group(1).split()
                for name, val in zip(tok[0::2], tok[1::2]):
                    try:
                        v = float(val)
                    except ValueError:
                        continue
                    if name not in best or v > best[name][0]:
                        best[name] = (v, '%s %s %s s%s' % (r['mode'], r['cfg'], r['test'],
                                                           r['seed']))
    return best


def count(runs, key):
    """PASS and FAIL counts per value of key, in order of first appearance."""
    out = {}
    for r in runs:
        c = out.setdefault(r[key], [0, 0])
        c[0 if r['status'] == 'PASS' else 1] += 1
    return out


def table(head, rows):
    lines = ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)]
    lines += ['| ' + ' | '.join(str(c) for c in row) + ' |' for row in rows]
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--results', required=True, help='results folder of the regression')
    ap.add_argument('--out', required=True, help='Markdown file to write')
    a = ap.parse_args()

    header, runs = read_runs(a.results)
    if not runs:
        sys.exit('cov_summary: no run in %s' % os.path.join(a.results, 'regress.txt'))
    n_pass = sum(r['status'] == 'PASS' for r in runs)
    out = ['# Regression summary', '']
    out += ['- ' + h for h in header]
    out += ['- Runs: %d, PASS %d, FAIL %d' % (len(runs), n_pass, len(runs) - n_pass), '']

    out += ['## Runs per test', '']
    out.append(table(['Test', 'Runs', 'PASS', 'FAIL'],
                     [[t, p + f, p, f] for t, (p, f) in count(runs, 'test').items()]))
    out += ['', '## Runs per configuration and mode', '']
    by_cfg = {}
    for r in runs:
        c = by_cfg.setdefault((r['cfg'], r['mode']), [0, 0])
        c[0 if r['status'] == 'PASS' else 1] += 1
    out.append(table(['Configuration', 'Mode', 'Runs', 'PASS', 'FAIL'],
                     [[c, m, p + f, p, f] for (c, m), (p, f) in by_cfg.items()]))
    fails = [r for r in runs if r['status'] != 'PASS']
    out += ['', '## Failed runs', '']
    out.append(table(['Mode', 'Configuration', 'Test', 'Seed', 'rc', 'Log'],
                     [[r['mode'], r['cfg'], r['test'], r['seed'], r['rc'], r['log']]
                      for r in fails]) if fails else 'None.')

    best = read_cov(a.results, runs)
    out += ['', '## Covergroups, highest coverage of a single run', '']
    out.append(table(['Covergroup', '%', 'Run'],
                     [[k, '%.1f' % v[0], v[1]] for k, v in sorted(best.items())])
               if best else 'No coverage line in the logs.')

    for name, title in (('summary.txt', 'Merged coverage, summary per instance'),
                        ('covergroups.txt', 'Merged coverage, covergroups'),
                        ('code_uncovered.txt', 'Merged coverage, uncovered code items')):
        path = os.path.join(a.results, 'cov', name)
        out += ['', '## ' + title, '']
        if os.path.isfile(path):
            with open(path, encoding='utf-8', errors='replace') as f:
                out += ['```', f.read().rstrip('\n'), '```']
        else:
            out.append('Not available: run make cov-report.')

    with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(out) + '\n')
    print('cov_summary: %d runs, %d covergroups, written to %s' % (len(runs), len(best), a.out))


if __name__ == '__main__':
    main()
