#!/usr/bin/env python3
"""Turns the frames of film_record.py into an mp4 and a small gif (host, needs ffmpeg; ROS-free).

    film_encode.py RUN_FILM.json --out run.mp4 [--gif run.gif] [--fps 12] [--gif-fps 6] [--gif-width 560] [--gif-max-mb 4]

The frames are a time-lapse: one every `every_sim_s` of sim time, played at --fps, so the film runs at fps * every_sim_s
times real time (printed). The gif is the mp4 resampled to --gif-fps and --gif-width; when it is over --gif-max-mb the
palette shrinks, then the frame rate, then the width, until it fits (or the last step is written and a warning printed).
"""
import argparse
import json
import os
import shutil
import subprocess
import sys


def ff(*a):
    subprocess.check_call(['ffmpeg', '-y', '-loglevel', 'error', *a])


def make_gif(mp4, gif, fps, width, colors):
    pal = gif + '.pal.png'
    vf = f'fps={fps},scale={width}:-1:flags=lanczos'
    ff('-i', mp4, '-vf', vf + f',palettegen=max_colors={colors}', pal)
    ff('-i', mp4, '-i', pal, '-lavfi', vf + '[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4', gif)
    os.remove(pal)


def gif_plan(fps, width, colors):
    """Successively smaller (fps, width, colors) settings, the requested one first."""
    plan = [(fps, width, colors), (fps, width, 64), (fps, width, 32), (max(fps - 2, 2), width, 48),
            (max(fps - 2, 2), int(width * 0.8) // 2 * 2, 48), (3, int(width * 0.7) // 2 * 2, 32)]
    seen, out = set(), []
    for p in plan:
        if p not in seen:
            seen.add(p)
            out.append(p)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('film_json')
    ap.add_argument('--out', required=True)
    ap.add_argument('--gif')
    ap.add_argument('--fps', type=int, default=12)
    ap.add_argument('--crf', type=int, default=24)
    ap.add_argument('--gif-fps', type=int, default=6)
    ap.add_argument('--gif-width', type=int, default=560)
    ap.add_argument('--gif-max-mb', type=float, default=4.0)
    args = ap.parse_args(argv)
    if not shutil.which('ffmpeg'):
        print('film_encode: ffmpeg not found (the sim image has none: run this on the host)', file=sys.stderr)
        return 2
    meta = json.load(open(args.film_json))
    frames = os.path.join(os.path.dirname(os.path.abspath(args.film_json)), meta['frames_dir'])
    n = len(meta['frames'])
    if n == 0:
        print('film_encode: no frames recorded', file=sys.stderr)
        return 2
    ff('-framerate', str(args.fps), '-i', os.path.join(frames, '%05d.png'), '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
       '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-crf', str(args.crf), '-preset', 'slow', '-movflags', '+faststart', args.out)
    print(f'film_encode: {n} frames -> {args.out}, {n / args.fps:.0f} s at x{args.fps * meta["every_sim_s"]:.0f} real time')
    if args.gif:
        for fps, width, colors in gif_plan(args.gif_fps, args.gif_width, 96):
            make_gif(args.out, args.gif, fps, width, colors)
            mb = os.path.getsize(args.gif) / 1e6
            print(f'film_encode: gif {width} px, {fps} fps, {colors} colours: {mb:.2f} MB')
            if mb <= args.gif_max_mb:
                break
        else:
            print(f'film_encode: WARNING gif is still over {args.gif_max_mb} MB; use a lower --fps or fewer frames', file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
