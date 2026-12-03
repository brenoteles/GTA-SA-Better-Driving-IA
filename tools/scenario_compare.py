"""Compare two runs of the scenario suite (AutoTest Scenario = suite, RealTrafficFix2/source/Scenarios.h).

Reads scenarios.csv of two test folders and prints, per scenario, the old and new numbers side by side: runs passed,
collisions, close calls, cars through, mean time to clear, lane changes per car, hard brakes.

    python tools/scenario_compare.py                      # the last two suite tests in the game's scripts folder
    python tools/scenario_compare.py OLD_DIR NEW_DIR
"""
import csv
import glob
import os
import sys

GAME_DIR = os.environ.get('GTA_SA_DIR', r'C:\Users\death\Games\GTA\GTA San Andreas')


def load(folder):
    rows = list(csv.DictReader(open(os.path.join(folder, 'scenarios.csv'), encoding='utf-8'), delimiter=';'))
    out = {}
    for r in rows:
        t = out.setdefault(r['scenario'], dict(runs=0, passed=0, collisions=0, close=0, through=0, cars=0, clear=0.0, lanes=0, brakes=0))
        t['runs'] += 1
        t['passed'] += r['result'] == 'pass'
        t['collisions'] += int(r['collisions'])
        t['close'] += int(r['close_calls'])
        t['through'] += int(r['through'])
        t['cars'] += int(r['cars'])
        t['clear'] += float(r['clear_s'])
        t['lanes'] += int(r['lane_changes'])
        t['brakes'] += int(r['hard_brakes'])
    return out


def cells(t):
    if not t:
        return ['-'] * 7
    return [f"{t['passed']}/{t['runs']}", str(t['collisions']), str(t['close']), f"{t['through']}/{t['cars']}",
            f"{t['clear'] / t['runs']:.1f}s", f"{t['lanes'] / max(t['cars'], 1):.2f}", str(t['brakes'])]


def main():
    if len(sys.argv) >= 3:
        old, new = sys.argv[1], sys.argv[2]
    else:
        found = sorted((d for d in glob.glob(os.path.join(GAME_DIR, 'scripts', 'autotest_*'))
                        if os.path.exists(os.path.join(d, 'scenarios.csv'))), key=os.path.getmtime)
        if len(found) < 2:
            sys.exit('need two suite tests (scenarios.csv); found %d' % len(found))
        old, new = found[-2], found[-1]
    a, b = load(old), load(new)
    print(f'old: {old}\nnew: {new}\n')
    heads = ['passed', 'collisions', 'close calls', 'through', 'clear', 'lanes/car', 'hard brakes']
    print(f"{'scenario':14}" + ''.join(f'{h:>24}' for h in heads))
    for key in list(dict.fromkeys(list(a) + list(b))):
        ca, cb = cells(a.get(key)), cells(b.get(key))
        print(f'{key:14}' + ''.join(f'{x + " -> " + y:>24}' for x, y in zip(ca, cb)))


if __name__ == '__main__':
    main()
