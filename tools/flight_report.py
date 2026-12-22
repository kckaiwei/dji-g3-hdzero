#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""A table of the recordings in open_ofdm.log, the same figures for both reception engines.

    python3 flight_report.py open_ofdm.log [more logs] [--lines] [--all]

A recording goes from "record switch on" to "record switch off" (Record by radio switch); the log has a line every two
seconds, so its ends are that coarse. Without the switch, or with --all, every run of an engine on a channel is one row.
--lines prints the two-second lines as well. Logs from before the figures q, bad and odd came in show "-" there; "evm"
is a single look every two seconds and no measure of a flight. With the setting "Extra reception log" a second table
tells what the radio chip said about itself. Needs nothing but Python 3.8."""
import argparse
import math
import re
import statistics

NUM = r'(-?\d+(?:\.\d+)?)'
LINE = re.compile(r'open_ofdm(?: \(s2\))?: (\d+)MHz ')
PICTURES = 120                     # in two seconds at 60 pictures a second: lines without a mode


def pictures(mode):
    """Pictures in two seconds of a mode: 120 at 720p60, 180 at 540p90, 60 at 1080p30."""
    m = re.search(r'p(\d+)$', mode or '')
    return 2 * int(m[1]) if m and 0 < int(m[1]) <= 240 else PICTURES


def value(line, key):
    m = re.search(r'(?<![\w/])' + re.escape(key) + '=' + NUM, line)
    return float(m[1]) if m else None


def read_line(line):
    m = LINE.match(line)
    if not m or ' shown=' not in line:
        return None
    d = {k: value(line, k) for k in ('evm', 'shown', 'drop', 'locked', 'n', 'odd', 'lost', 'skips', 'resets', 'pwr', 'ng', 'ovr', 'rlost', 'qdrop', 'rdrop')}
    d['freq'] = int(m[1])
    mode = re.search(r' mode=(\S+)', line)
    d['pictures'] = pictures(mode[1] if mode else None)
    dsp = 'engine=dsp' in line
    ants = value(line, 'ants')
    rx = re.search(r' rx=(\S+)', line)
    d['engine'] = ('DSP%d' % ants if ants else 'DSP') if dsp else 'E3T ' + (rx[1] if rx else '?')
    for key, names in (('q', ('mean', 'p90', 'max')), ('bad', ('b16', 'b13'))):
        m = re.search(r' ' + key + '=' + '/'.join([NUM] * len(names)), line)
        d.update(zip(names, map(float, m.groups())) if m else dict.fromkeys(names))
    m = re.search(r' osd=\d+/(\d+)/(\d+)', line)
    d['osd'], d['osd_bad'] = (int(m[1]), int(m[2])) if m else (None, None)
    m = re.search(r' pics=(\d+)/(\d+) kept=(\d+)\((\d+)\) gaps=(\d+)\((\d+)\) twice=(\d+) ph=(\d+)/(\d+)', line)
    d.update(zip(('short', 'lostpic', 'keptpic', 'kept', 'gappic', 'gaps', 'twice', 'phodd', 'phturn'),
                 map(int, m.groups()) if m else [None] * 9))
    return d


def read_rxlog(line):
    """The radio chip's own figures of two seconds (view/rxlog.h), or None."""
    m = re.match(r'open_ofdm \(s2\): rxlog n=(\d+) gain=([+-]\d+)\.\.([+-]\d+)dB ', line)
    if not m:
        return None
    d = {'blocks': int(m[1]), 'gain_lo': int(m[2]), 'gain_hi': int(m[3])}
    for key in ('steps', 'lna', 'time', 'builds', 'ovr', 'nofollow', 'restarts', 'skips', 'bursts', 'untold', 'longest'):
        d[key] = value(line, key)
    for key, names in (('coh', ('coh', 'coh_lo')), ('age', ('age', 'age_max')), ('cp', ('cp', 'cp_max')), ('proc', ('proc', 'proc_max')),
                       ('rms', ('rms0', 'rms1', 'rms2', 'rms3')), ('share', ('sh0', 'sh1', 'sh2', 'sh3'))):
        m = re.search(r' ' + key + '=' + '/'.join([NUM] * len(names)), line)
        d.update(zip(names, map(float, m.groups())) if m else dict.fromkeys(names, 0.0))
    m = re.search(r' cfo=([+-]\d+)\.\.([+-]\d+)Hz', line)
    d['cfo'] = max(abs(int(m[1])), abs(int(m[2]))) if m else 0
    m = re.search(r' clip=([0-9a-f]+)', line)
    d['clip'] = int(m[1], 16) if m else 0
    return d


def read_burst(line):
    m = re.match(r'open_ofdm \(s2\): burst t=\S+ len=(\d+)\+? bad=(\d+) lost=(\d+) .*? gain=(\S+) time=(\S+) ', line)
    return m and {'len': int(m[1]), 'lost': int(m[3]), 'gain': m[4].startswith('yes'), 'time': m[5].startswith('yes')}


def since(now, was, key):
    """What a counter gained; one that fell has started anew."""
    if now[key] is None:
        return None
    return now[key] - was[key] if was and was[key] is not None and was[key] <= now[key] else now[key]


def read_log(path):
    """The log's two-second lines, each with: rec (None: no switch seen yet), run."""
    out, rec, told, run, was = [], None, False, 0, None
    with open(path, errors='replace') as f:
        for line in f:
            m = re.search(r'record switch (on|off)\s*$', line)
            if m:
                rec, told = m[1] == 'on', True
                continue
            if re.search(r'open_ofdm(?: \(s2\))?: (engine|stopped|receiver)\b', line):
                was = None
            if out and was and line.startswith('open_ofdm (s2): '):     # they follow the status line they belong to
                x, b = read_rxlog(line), read_burst(line)
                if x:
                    out[-1]['rx'] = x
                if b:
                    out[-1]['burst'].append(b)
            d = read_line(line)
            if not d:
                continue
            d['rx'], d['burst'] = None, []
            fresh = was is None or was['engine'] != d['engine'] or was['freq'] != d['freq'] or d['shown'] < was['shown']
            run += fresh
            if fresh:
                was = None
                if not told:
                    rec = None         # a new viewer says it again once it has read the switch
            told = False
            for key in ('shown', 'drop', 'osd', 'osd_bad'):
                d['d_' + key] = since(d, was, key)
            d['rec'], d['run'] = rec, run
            out.append(d)
            was = d
    return out


def groups(lines, whole):
    """Recordings if there are any, otherwise runs."""
    by_rec = not whole and any(d['rec'] for d in lines)
    out, last = [], None
    for d in lines:
        key = (d['run'], d['rec'])
        if not by_rec:
            key = d['run']
        if by_rec and not d['rec']:
            last = None
            continue
        if key != last:
            out.append([])
            last = key
        out[-1].append(d)
    return out


def power_mean(ds):
    """The mean error in dB: the mean of the powers, by the number of symbols counted."""
    ds = [d for d in ds if d['mean'] is not None and d['n']]
    n = sum(d['n'] for d in ds)
    if not n:
        return None
    return 10 * math.log10(sum(d['n'] * 10 ** (d['mean'] / 10) for d in ds) / n)


def weighed(ds, key):
    ds = [d for d in ds if d[key] is not None and d['n']]
    n = sum(d['n'] for d in ds)
    return sum(d[key] * d['n'] for d in ds) / n if n else None


def total(ds, key):
    v = [d[key] for d in ds if d[key] is not None]
    return sum(v) if v else None


def show(v, form='%.1f'):
    return '-' if v is None else form % v


HEAD = ('engine', 'from', 's', 'shown%', 'drop', 'evm med', 'q mean', 'p90 med', 'worst', '>-16%', '>-13%', 'odd%', 'osd bad%', 'cut', 'kept')


def row(ds, at):
    osd, bad = total(ds, 'd_osd'), total(ds, 'd_osd_bad')
    p90 = [d['p90'] for d in ds if d['p90'] is not None]
    worst = [d['max'] for d in ds if d['max'] is not None]
    odd = [d['odd'] for d in ds if d['odd'] is not None]
    kept, cut = total(ds, 'keptpic'), total(ds, 'lostpic')
    return (ds[0]['engine'], '%d' % at, '%d' % (2 * len(ds)),
            show(100 * (total(ds, 'd_shown') or 0) / sum(d['pictures'] for d in ds)), show(total(ds, 'd_drop'), '%d'),
            show(statistics.median(d['evm'] for d in ds)), show(power_mean(ds)),
            show(statistics.median(p90) if p90 else None), show(max(worst) if worst else None),
            show(weighed(ds, 'b16')), show(weighed(ds, 'b13')), show(statistics.mean(odd) if odd else None, '%.2f'),
            show(100 * bad / (osd + bad) if osd else None, '%.2f'), show(cut, '%d'), show(kept, '%d'))


RX_HEAD = ('radio chip', 'from', 'gain', 'steps', 'lna', 'rms', 'share%', 'coh', 'least', 'time steps', 'cfo', 'age', 'oldest', 'cp us', 'longest us',
           'ovr', 'clip', 'no follow%', 'bursts', 'longest', 'told', 'w/ gain', 'w/ time')


def rx_row(ds, at):
    xs, bs = [d['rx'] for d in ds if d['rx']], [b for d in ds for b in d['burst']]
    if not xs:
        return None
    n, builds = sum(x['blocks'] for x in xs) or 1, sum(x['builds'] or 0 for x in xs)
    mean = lambda key: sum(x[key] * x['blocks'] for x in xs) / n
    most = lambda key: max(x[key] or 0 for x in xs)
    add = lambda key: '%d' % sum(x[key] or 0 for x in xs)
    clip = 0
    for x in xs:
        clip |= x['clip']
    return (ds[0]['engine'], '%d' % at, '%+d..%+d' % (min(x['gain_lo'] for x in xs), max(x['gain_hi'] for x in xs)), add('steps'), add('lna'),
            '/'.join('%.0f' % mean('rms%d' % a) for a in range(4)), '/'.join('%.0f' % mean('sh%d' % a) for a in range(4)),
            '%.0f' % mean('coh'), '%.0f' % min(x['coh_lo'] for x in xs), add('time'), '%d' % most('cfo'),
            '%.0f' % mean('age'), '%.0f' % most('age_max'),
            show(sum(x['cp'] * (x['builds'] or 0) for x in xs) / builds if builds else None, '%.0f'), '%.0f' % most('cp_max'),
            add('ovr'), '%x' % clip, '%.0f' % mean('nofollow'), add('bursts'), '%.0f' % most('longest'), '%d' % len(bs),
            '%d' % sum(b['gain'] for b in bs), '%d' % sum(b['time'] for b in bs))


def table(rows):
    wide = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    for r in rows:
        print('  '.join(c.ljust(w) if i == 0 else c.rjust(w) for i, (c, w) in enumerate(zip(r, wide))).rstrip())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('log', nargs='+')
    p.add_argument('--lines', action='store_true', help='every two-second line as well')
    p.add_argument('--all', action='store_true', help='whole runs, not only the recordings')
    a = p.parse_args()
    any_rx = False
    for path in a.log:
        lines = read_log(path)
        if not lines:
            print('%s: no status lines' % path)
            continue
        any_rx = any_rx or any(d['rx'] for d in lines)
        at = {id(d): 2 * i for i, d in enumerate(lines)}
        gs = groups(lines, a.all)
        print('%s: %d %s' % (path, len(gs), 'runs' if a.all or not any(d['rec'] for d in lines) else 'recordings'))
        table([HEAD] + [row(g, at[id(g[0])]) for g in gs])
        if a.lines:
            for g in gs:
                print()
                table([HEAD] + [row([d], at[id(d)]) for d in g])
        for each in [gs] + ([[[d] for d in g] for g in gs] if a.lines else []):
            rows = [r for r in (rx_row(g, at[id(g[0])]) for g in each) if r]
            if rows:
                print()
                table([RX_HEAD] + rows)
    print('\nfrom, s: seconds of log lines. q, p90, worst: symbol error in dB, less is better; >-16%, >-13%: symbols worse than that.\n'
          'odd: blocks with an impossible code, about a fifth of the visibly broken ones. cut: pictures more than a row short,\n'
          'kept: pictures that would have been cut before (both DSP only).')
    if any_rx:
        print('radio chip (Extra reception log): gain dB; rms, share per antenna; coh, least: of the cyclic prefix, 1024 is all; age: of the\n'
              'weights, symbols; cfo: the most, Hz; bursts: 8 bad symbols in a row or more; told: those with a line of their own, w/: of\n'
              'these, how many had a step of the gain or of the window since shortly before.')


if __name__ == '__main__':
    main()
