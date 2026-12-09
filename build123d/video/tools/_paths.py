"""Where the video work lives, for every tool in this folder.

DATA: the environment variable DCCD_VIDEO_DATA if set, else build123d/video/data (gitignored: the
videos, frame dumps, transcripts and proof crops are other people's work and stay on this machine).
  videos/<id>.mp4            downloads (fetch.py)
  meta/<id>.info.json, .vtt  metadata and captions (fetch.py); <id>.txt plain transcript (vtt2txt.py)
  work/<id>/raw/t_00001.jpg  frame dump at 2 fps (candidates.py), contact sheets, crops
  dccd_video_evidence/       the first session's delivery: evidence YAML and proof crops per video
FFMPEG: the environment variable FFMPEG, else DATA/bin/ffmpeg(.exe), else the binary that ships with
imageio-ffmpeg, else ffmpeg on PATH.
"""
import os
import shutil

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.environ.get("DCCD_VIDEO_DATA") or os.path.normpath(os.path.join(HERE, "..", "data"))
VIDEOS, META, WORK = (os.path.join(DATA, d) for d in ("videos", "meta", "work"))


def _ffmpeg() -> str:
    if os.environ.get("FFMPEG"):
        return os.environ["FFMPEG"]
    for name in ("ffmpeg.exe", "ffmpeg"):
        p = os.path.join(DATA, "bin", name)
        if os.path.exists(p):
            return p
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        return shutil.which("ffmpeg") or "ffmpeg"


FFMPEG = _ffmpeg()


def video_path(video_id: str) -> str:
    """The downloaded file for a video id (any extension yt-dlp chose)."""
    for ext in ("mp4", "mkv", "webm"):
        p = os.path.join(VIDEOS, f"{video_id}.{ext}")
        if os.path.exists(p):
            return p
    raise FileNotFoundError(f"{video_id}: not in {VIDEOS} (fetch it with fetch.py)")


if __name__ == "__main__":
    print("DATA  ", DATA, "(exists)" if os.path.isdir(DATA) else "(missing)")
    print("FFMPEG", FFMPEG)
    if os.path.isdir(VIDEOS):
        print("videos", sorted(os.listdir(VIDEOS)))
