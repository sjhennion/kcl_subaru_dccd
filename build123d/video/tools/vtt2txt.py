import re, sys
# Collapse YouTube auto-caption VTT (rolling cues) into one line per new text, with start time.
src = open(sys.argv[1], encoding='utf-8').read()
cues = re.findall(r'(\d\d:\d\d:\d\d\.\d\d\d) --> [^\n]*\n(.*?)(?:\n\n|\Z)', src, re.S)
seen = set(); out = []
for t, body in cues:
    for line in body.split('\n'):
        line = re.sub(r'<[^>]+>', '', line).strip()
        if line and line not in seen:
            seen.add(line); out.append(f"{t[:-2]} {line}")
open(sys.argv[2], 'w', encoding='utf-8').write('\n'.join(out))
print(len(out), 'lines')
