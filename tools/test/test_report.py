"""python3 tools/test/test_report.py: flight_report.py on made-up log lines, old and new, of both engines."""
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import flight_report as fr

E3T = 'open_ofdm: 5658MHz ant=2 locked=1 mode=720p60 frames=%d shown=%d rep=0 evm=-18.0dB drop=%d osd=1/%d/%d rx=v4 dc=1%s\n'
DSP = ('open_ofdm (s2): 5658MHz engine=dsp ants=4 rt=100.0%% lost=0 skips=0 resets=0 locked=1 frames=%d shown=%d evm=-17.0dB '
       'drop=%d(+0) level=1 osd=1/%d/%d%s\n')
NEW = ' q=-19.0/-16.2/-9.2dB bad=8.0/2.0% n=12000 odd=0.40%'
PICS = ' pwr=1.0dB ng=2.0% pics=1/1 kept=3(40) gaps=1(4) twice=0 ph=2/0'


def write(lines):
    f = tempfile.NamedTemporaryFile('w', suffix='.log', delete=False)
    f.writelines(lines)
    f.close()
    return f.name


def lines_of(form, n, extra, shown=0):
    return [form % (shown + 120 * i, shown + 120 * i, 2, 320 * i, i, extra) for i in range(1, n + 1)]


a = lines_of(DSP, 6, PICS + NEW)
path = write(['open_ofdm (s2): engine DSP, 4 antennas\n'] + a[:2] + ['open_ofdm: record switch on\n'] + a[2:5]
             + ['open_ofdm: record switch off\n'] + a[5:] + lines_of(E3T, 2, NEW) + ['open_ofdm: record switch on\n']
             + lines_of(E3T, 4, NEW)[2:] + lines_of(E3T, 1, ''))
g = fr.groups(fr.read_log(path), False)
assert [len(x) for x in g] == [3, 2], g             # the last run never said where its switch is
r = fr.row(g[0], 0)
assert r[0] == 'DSP4' and r[3] == '100.0' and r[4] == '0' and r[6] == '-19.0' and r[8] == '-9.2' and r[9] == '8.0', r
assert r[11] == '0.40' and r[12] == '0.31' and r[13] == '3' and r[14] == '9', r
r = fr.row(g[1], 0)
assert r[0] == 'E3T v4' and r[6] == '-19.0' and r[13] == '-', r
assert len(fr.groups(fr.read_log(path), True)) == 3
old = write(lines_of(E3T, 3, ''))
r = fr.row(fr.groups(fr.read_log(old), False)[0], 0)
assert r[5] == '-18.0' and r[6] == '-' and r[11] == '-', r
out = subprocess.run([sys.executable, fr.__file__, path, old, '--lines'], capture_output=True, text=True, check=True).stdout
assert 'DSP4' in out and '2 recordings' in out and '1 runs' in out
assert 'radio chip' not in out                      # a firmware that does not tell: as before
RX = ('open_ofdm (s2): rxlog n=%d gain=+8..+14dB steps=1 lna=1 rms=30/28/31/29 share=25/25/25/25%% coh=%d/620 time=1(-2) cfo=-140..+5Hz '
      'nco=+0Hz age=14/40 cp=%d/210us builds=%d ovr=0 clip=2 follow=1/1 nofollow=0%% guard=0 track=15 restarts=0 skips=0 '
      'proc=900/900us ap=450us dsp=450us bursts=2 untold=0 longest=28\n')
BURST = ('open_ofdm (s2): burst t=0.01s len=%s bad=28 lost=0 worst=-5.2dB gain=%s time=%s db=+14>+8 coh=900>900 rms=1/1/1/1>1/1/1/1 '
         'share=1/1/1/1>1/1/1/1 age=1>2 cfo=+0>+0Hz clip=0>0 lna=+1 ovr=+0 restarts=+0 follow=1>1\n')
new = write([a[0], RX % (1600, 900, 160, 1000), BURST % ('28', 'yes/1@-2', 'no'), BURST % ('25569+', 'no', 'yes/1@+3(-2)'), a[1],
             RX % (800, 600, 190, 500)])
g = fr.groups(fr.read_log(new), False)
assert fr.row(g[0], 0) == fr.row(fr.groups(fr.read_log(write(a[:2])), False)[0], 0)
r = dict(zip(fr.RX_HEAD, fr.rx_row(g[0], 0)))
assert r['gain'] == '+8..+14' and r['steps'] == '2' and r['coh'] == '800' and r['least'] == '620', r
assert r['cp us'] == '170' and r['cfo'] == '140' and r['bursts'] == '4' and r['told'] == '2' and r['w/ gain'] == '1' and r['w/ time'] == '1', r
assert 'radio chip' in subprocess.run([sys.executable, fr.__file__, new, '--lines'], capture_output=True, text=True, check=True).stdout
os.unlink(new)
os.unlink(path)
os.unlink(old)
# 540p90: 180 pictures in two seconds are all of them (and 120 at 720p60, as before)
P90 = write([(E3T % (180 * i, 180 * i, 2, 320 * i, i, NEW)).replace('mode=720p60', 'mode=540p90') for i in range(1, 4)])
assert fr.row(fr.groups(fr.read_log(P90), False)[0], 0)[3] == '100.0'
CROP = write([(E3T % (90 * i, 90 * i, 2, 320 * i, i, NEW)).replace('mode=720p60', 'mode=540p90 crop') for i in range(1, 4)])
assert fr.row(fr.groups(fr.read_log(CROP), False)[0], 0)[3] == '50.0'
assert fr.pictures('720p60') == 120 and fr.pictures('1080p30') == 60 and fr.pictures(None) == 120 and fr.pictures('none') == 120
os.unlink(P90)
os.unlink(CROP)
print('report ok')
