import glob, os, re, json, datetime
rows = []
for f in glob.glob(os.path.expanduser('~/.ros/log/python_*.log')):
    mt = datetime.datetime.fromtimestamp(os.path.getmtime(f))
    if mt.date() != datetime.date(2026, 12, 4):
        continue
    txt = open(f, encoding='utf-8', errors='replace').read()
    if 'pick_test' not in txt:
        continue
    item = re.search(r'📷 (\w+)\([\d.]+\): .*?파지 자세 (\w+)', txt)
    off = re.search(r'\[잔차 RL off\] 파지 BASE \(([-\d.]+), ([-\d.]+), ([-\d.]+)\) mm · 힘 ([\d.]+) N', txt)
    on = re.search(r'\[잔차 RL on\] 파지 BASE \(([-\d.]+), ([-\d.]+), ([-\d.]+)\) mm · ΔXYZ \(([-+\d.]+), ([-+\d.]+), ([-+\d.]+)\) mm · 힘 ([\d.]+) N', txt)
    raw = re.search(r'원본 RuleOffsets\(depth_m=([-\d.e]+), side_m=([-\d.e]+), tilt_rad=([-\d.e]+), force_shift=([-\d.e]+)\)', txt)
    model = re.search(r'\[잔차 RL\] (P\d+) 모델', txt)
    depth = re.search(r'깊이: 목표 ([\d.]+) mm → 안전 검사 통과 ([\d.]+)', txt)
    end = '성공' if '성공' in txt.split('=====')[-1] else None
    err = re.search(r'\[ERROR\].*?: (중단: .*)', txt)
    rows.append(dict(time=mt.strftime('%H:%M:%S'), file=os.path.basename(f),
        item=item.group(1) if item else None, pose=item.group(2) if item else None,
        residual_on=bool(on), off=off.groups() if off else None, on=on.groups() if on else None,
        raw=raw.groups() if raw else None, pid=model.group(1) if model else None,
        depth=depth.groups() if depth else None, ok=end, err=err.group(1)[:90] if err else None))
rows.sort(key=lambda r: r['time'])
json.dump(rows, open('/tmp/claude-1000/s/584501308080/scratchpad/runs.json', 'w'), ensure_ascii=False, indent=0)
for r in rows:
    print(r['time'], r['item'], r['pose'], 'ON' if r['residual_on'] else 'off', 'Δ'+','.join(r['on'][3:6]) if r['on'] else '', ('F '+r['off'][3]+'→'+r['on'][6]) if r['on'] else ('F '+r['off'][3] if r['off'] else ''), r['depth'] or '', r['ok'] or r['err'] or '')
