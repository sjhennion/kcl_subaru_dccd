"""make_transcript.py VIDEO_ID OUTDIR EXTRA.json -> OUTDIR/transcript.json + transcript.txt
Segments come from the YouTube auto-caption VTT (rolling cues collapsed to one line per new text, as
vtt2txt.py does); chapters, title, channel, date and duration from the .info.json in meta/.
EXTRA.json supplies the hand-written parts: scope_note, speakers, caption_corrections."""
import sys, os, re, json, html
vid, outdir, extra_fn = sys.argv[1:4]
root = os.path.join(os.path.dirname(__file__), '..')
info = json.load(open(os.path.join(root, 'meta', f'{vid}.info.json'), encoding='utf-8'))
extra = json.load(open(extra_fn, encoding='utf-8'))
src = open(os.path.join(root, 'meta', f'{vid}.en.vtt'), encoding='utf-8').read()
cues = re.findall(r'(\d\d):(\d\d):(\d\d\.\d\d\d) --> [^\n]*\n(.*?)(?:\n\n|\Z)', src, re.S)
seen, segs = set(), []
for h, m, s, body in cues:
    t = int(h) * 3600 + int(m) * 60 + float(s)
    for line in body.split('\n'):
        line = html.unescape(re.sub(r'<[^>]+>', '', line)).strip()
        if line and line not in seen:
            seen.add(line); segs.append([t, line])
def mmss(t): return f'{int(t // 60):02d}:{t % 60:04.1f}'
out = []
for i, (t, txt) in enumerate(segs):
    turn = txt.startswith('>>'); txt = txt.lstrip('> ').strip()
    end = segs[i + 1][0] if i + 1 < len(segs) else float(info['duration'])
    out.append({'start_s': round(t, 1), 'start': mmss(t), 'speaker_turn': turn, 'text': txt, 'end_s': round(end, 1)})
doc = {'video_id': vid, 'url': f'https://youtu.be/{vid}', 'title': info['title'], 'channel': info.get('channel'),
       'upload_date': info.get('upload_date'), 'duration_s': info['duration'],
       'source': 'YouTube automatic captions (English, auto-generated; no uploaded subtitles). Times are caption '
                 'start times; text is verbatim apart from HTML-entity decoding.',
       'scope_note': extra['scope_note'],
       'chapters': [{'start_s': c['start_time'], 'end_s': c['end_time'], 'title': c['title']} for c in info.get('chapters') or []],
       'speakers': extra.get('speakers', []), 'caption_corrections': extra.get('caption_corrections', []), 'segments': out}
os.makedirs(outdir, exist_ok=True)
json.dump(doc, open(os.path.join(outdir, 'transcript.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
with open(os.path.join(outdir, 'transcript.txt'), 'w', encoding='utf-8') as f:
    f.write(f"{info['title']} ({info.get('channel')}, {vid})\n{doc['source']}\n\n")
    for s in out: f.write(f"{s['start']} {'>> ' if s['speaker_turn'] else ''}{s['text']}\n")
print(vid, len(out), 'segments')
