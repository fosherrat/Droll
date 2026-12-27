"""MUJOCO_GL=osmesa python3 video.py <clip>  -> 영상 조각"""
import sys, subprocess, numpy as np, mujoco
from PIL import Image, ImageDraw, ImageFont
from sim import fly
from tests import BEFORE
WW, HH = 960, 540; FONT = lambda n: ImageFont.truetype('/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf', n)
sq = lambda t: (0, 0, .8, 0) if t < 2.5 else (.8, 0, .8, 0) if t < 5 else (.8, .8, .8, np.pi/2) if t < 7.5 else (0, 0, .8, 0)
W2 = lambda v: (lambda t: np.array([v * min(1, max(0, t - 1) / 1.5), 0, 0]))
C = {'1': ('이륙 후 사각 이동과 90° 회전 (바람 없음)', 10, dict(ref=sq), WW),
     '2': ('옆바람 1.5 m/s: 버팀', 7, dict(start=(0, 0, .8), ref=lambda t: (0, 0, .8, 0), wind=W2(1.5)), WW),
     '3': ('키우기 전, 옆바람 1.75 m/s: 밀려남', 7, dict(start=(0, 0, .8), ref=lambda t: (0, 0, .8, 0), wind=W2(1.75), p=BEFORE), WW // 2),
     '4': ('베인 키운 뒤, 옆바람 1.75 m/s: 버팀', 7, dict(start=(0, 0, .8), ref=lambda t: (0, 0, .8, 0), wind=W2(1.75)), WW // 2)}
def main(k, out):
    title, T, kw, w = C[k]; r = [None]; cam = mujoco.MjvCamera(); cam.azimuth, cam.elevation, cam.distance = 120, -14, 1.9 if w == WW else 2.6; opt = mujoco.MjvOption(); opt.geomgroup[:] = 1
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{HH}', '-r', '25', '-i', '-', '-c:v', 'libx264', '-crf', '20', '-pix_fmt', 'yuv420p', out], stdin=subprocess.PIPE)
    def frame(m, d, t):
        if round(t * 1000) % 40: return
        if r[0] is None: r[0] = mujoco.Renderer(m, HH, w)
        cam.lookat[:] = (.4, .3, .55) if k == '1' else (.2, 0, .65); r[0].update_scene(d, cam, opt)
        ref = kw['ref'](t); sc = r[0].scene
        mujoco.mjv_initGeom(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, .015), np.array(ref[:3]) + [0, 0, .09], np.eye(3).ravel(), np.array([.85, .1, .1, 1], 'f4')); sc.ngeom += 1
        im = Image.fromarray(r[0].render()); g = ImageDraw.Draw(im); g.text((16, 12), title, fill=(20, 30, 40), font=FONT(24 if w == WW else 19)); 
        wv = kw['wind'](t)[0] if 'wind' in kw else 0; g.text((16, HH - 34), f't = {t:4.1f} s   바람 {wv:.1f} m/s   빨간 점 = 목표 위치', fill=(20, 30, 40), font=FONT(17 if w == WW else 14)); ff.stdin.write(im.tobytes())
    fly(T, frame=frame, seed=1, **kw); ff.stdin.close(); ff.wait()
main(sys.argv[1], sys.argv[2])
