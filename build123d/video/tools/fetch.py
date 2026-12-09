"""fetch.py URL_OR_ID [...] [--cookies-from-browser BROWSER]
Download each video at up to 2160p as DATA/videos/<id>.mp4, with its metadata and captions in
DATA/meta/ (<id>.info.json, <id>.en*.vtt), then write the plain transcript DATA/meta/<id>.txt
(as vtt2txt.py). Skips a video already downloaded. DATA and ffmpeg: _paths.py. Needs yt-dlp
(video/requirements.txt). Add --cookies-from-browser chrome if YouTube asks to confirm you are not a bot.
"""
import glob
import os
import subprocess
import sys

from _paths import FFMPEG, META, VIDEOS

args, extra = [], []
it = iter(sys.argv[1:])
for a in it:
    if a == "--cookies-from-browser":
        extra += [a, next(it)]
    else:
        args.append(a)
if not args:
    sys.exit(__doc__)
os.makedirs(VIDEOS, exist_ok=True)
os.makedirs(META, exist_ok=True)
for a in args:
    url = a if a.startswith("http") else f"https://youtu.be/{a}"
    vid = a.rsplit("/", 1)[-1].split("v=")[-1].split("?")[0].split("&")[0]
    if glob.glob(os.path.join(VIDEOS, f"{vid}.*")):
        print(f"{vid}: already downloaded")
        continue
    subprocess.run([sys.executable, "-m", "yt_dlp", "--no-progress", "-f", "bv*[height<=2160]+ba/b", "--merge-output-format", "mp4",
                    "--ffmpeg-location", FFMPEG, "--write-info-json", "--write-subs", "--write-auto-subs",
                    "--sub-langs", "en.*", "-o", os.path.join(VIDEOS, "%(id)s.%(ext)s"),
                    "-o", "infojson:" + os.path.join(META, "%(id)s"), "-o", "subtitle:" + os.path.join(META, "%(id)s"),
                    *extra, url], check=True)
    vtts = sorted(glob.glob(os.path.join(META, f"{vid}.en*.vtt")))
    if vtts:
        here = os.path.dirname(os.path.abspath(__file__))
        subprocess.run([sys.executable, os.path.join(here, "vtt2txt.py"), vtts[0], os.path.join(META, f"{vid}.txt")], check=True)
    print(f"{vid}: done")
