# Video evidence tools

Scripts for reading facts off teardown and rebuild videos: download, frame dumps, contact sheets,
full-resolution grabs, and measuring (tooth counts, ellipses, rulers, pins). The facts found go in
`docs/video_evidence/` (one `<id>.evidence.yaml` per video, `summary.md`, `videos.yaml`) and from
there into the specs. How to work through a video, and the evidence format, are in
`docs/video_evidence_brief.md`.

These began as a separate project on this machine (`D:\yt-dump`, December 2026) and moved here on
2026-12-09.

## Data stays local

Videos, frames, captions and crops are other people's work, so none of it is committed. It lives in
`video/data/` (in `.gitignore`), or wherever the environment variable `DCCD_VIDEO_DATA` points:

| Folder | What |
|---|---|
| `videos/<id>.mp4` | downloads |
| `meta/<id>.info.json`, `<id>.en*.vtt`, `<id>.txt` | metadata, captions, plain transcript |
| `work/<id>/` | `raw/t_00001.jpg`... frame dump at 2 fps (frame k is at about (k-1)/2 s), contact sheets, crops |
| `work/tx/<id>.json` | hand-corrected transcripts (`make_transcript.py`) |
| `dccd_video_evidence/<id>/proof/` | the first session's proof crops (the `proof:` paths in the evidence YAML); `.zip` is that delivery |
| `bin/ffmpeg.exe` | a full ffmpeg build (optional) |

Frames picked for the model's references go in `refs/` (also not committed), e.g.
`refs/transmission/video_frames/`.

## Setup

In the project's environment (`build123d/.venv`):

```sh
pip install -r video/requirements.txt
python video/tools/_paths.py        # where the data is, which ffmpeg
```

ffmpeg: `$FFMPEG`, else `video/data/bin/ffmpeg(.exe)`, else the one imageio-ffmpeg ships, else PATH.
The 4K downloads are AV1: `grab.py` and `seeksheet.py` try the NVIDIA decoder (`av1_cuvid`) first,
which is about 30 times faster than software decoding.

## Workflow

```sh
python video/tools/fetch.py sWKKvqmp4TA                     # -> video/data/videos, meta (+ transcript)
python video/tools/candidates.py video/data/videos/sWKKvqmp4TA.mp4 video/data/work/sWKKvqmp4TA
python video/tools/overview.py video/data/work/sWKKvqmp4TA/raw video/data/work/sWKKvqmp4TA/ov 0 2828 4
python video/tools/grab.py video/data/videos/sWKKvqmp4TA.mp4 refs/transmission/video_frames 21:32 34:09
```

Then measure on the grabbed frames with the tools below, mark up a proof crop (`annotate.py`), and
write the fact, its timestamp, method and confidence into `docs/video_evidence/<id>.evidence.yaml`.

## Tools (`video/tools/`; each prints its usage in its docstring)

| Tool | Does |
|---|---|
| `fetch.py` | download a video (<= 2160p) with metadata and captions, write its transcript |
| `candidates.py` | 2 fps frame dump + scene changes, sharpness and near-duplicate filtering, review sheets |
| `overview.py`, `seqsheet.py`, `contact.py` | contact sheets from the frame dump (every n s; every frame in a range, cropped; chosen times) |
| `seeksheet.py` | contact sheets by seeking the video (no full dump) |
| `grab.py`, `winners.py` | lossless native-resolution frames at given times (`winners.py` also names them and makes a sheet) |
| `crop.py`, `annotate.py` | crop and upscale; crop with numbered dots, circles and labels (proof images) |
| `vtt2txt.py`, `make_transcript.py` | captions to a plain transcript; a corrected transcript with chapters |
| `count_teeth.py`, `ring_count.py`, `arc_pitch.py`, `arc_count.py` | tooth counts on a gear face (polar unwrap, FFT or peak spacing) |
| `ellipse_strip.py`, `strip_norm.py`, `silhouette_tips.py`, `dot_ellipse.py`, `calib_count.py` | the same for gears seen at an angle (unroll along an ellipse; calibrate against a known ring) |
| `side_spline.py` | count a spline seen side-on |
| `circles.py`, `radial.py`, `pins.py` | find circles and edges, refine centres, pin positions |
| `bowtie.py` | rectify an LSD plate's silhouette and measure its bore |
| `ruler_stack.py` | scale from a ruler in the frame; measure a stack beside it |
| `_paths.py` | where the data and ffmpeg are (used by the others) |
