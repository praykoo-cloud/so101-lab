"""RGB 카메라 4대 한 화면에 보기 (손목 카메라 2대 + HP60C 정면 · 측면).

실행 (PowerShell) — HP60C 브리지(C:\\hp60c\\bridge\\hp60c_bridge.exe)가 먼저 켜져 있어야 HP60C 가 나옴:
    C:\\Users\\lenovo\\Thursday\\.venv\\Scripts\\python.exe C:\\Users\\lenovo\\so101-lab\\tools\\cam4_view.py

키: q 또는 ESC = 끝, s = 지금 화면 저장 (tools\\snaps\\)
고칠 숫자: 맨 위 CAMERAS (손목 카메라 USB 번호 · HP60C 번호 · 이름)

- 카메라마다 따로 읽는 일꾼(스레드)이 있어서 한 대가 느려도 나머지는 안 기다림.
- 손목 카메라는 MJPG(압축)로 엶 — 기본 YUY2 는 허브 하나에 몰리면 1 fps 로 떨어짐 (Thursday #94).
- HP60C 는 Thursday 의 app/hw/camera.py 브리지 읽기를 그대로 씀 (컬러만 표시).
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

THURSDAY = Path(r"C:\Users\lenovo\Thursday")
sys.path.insert(0, str(THURSDAY))
from app.hw.camera import HP60CCamera  # noqa: E402

# (이름, 종류, 번호) — 종류: "usb" = OpenCV 번호, "hp60c" = 브리지 카메라 번호
CAMERAS = [
    ("손목 카메라 1 (USB 2)", "usb", 2),
    ("손목 카메라 2 (USB 3)", "usb", 3),
    ("정면 HP60C 0번", "hp60c", 0),
    ("측면 HP60C 1번", "hp60c", 1),
]
TILE_W, TILE_H = 480, 360  # 한 칸 크기 (창 = 960 x 720)


class Reader(threading.Thread):
    """카메라 한 대를 계속 읽어 마지막 화면(BGR)만 들고 있는 일꾼."""

    def __init__(self, name: str, kind: str, index: int):
        super().__init__(daemon=True)
        self.label, self.kind, self.index = name, kind, index
        self.frame, self.fps, self.status = None, 0.0, "여는 중…"
        self.lock = threading.Lock()
        self.running = True

    def _open(self):
        if self.kind == "usb":
            cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # 크기 뒤에!
            if not cap.isOpened():
                self.status = f"USB {self.index} 번을 열 수 없음"
                return None
            return cap
        cam = HP60CCamera(self.index)
        if cam.open() != "연결됨":
            self.status = "브리지 없음 / 카메라 없음"
            return None
        return cam

    def _read(self, dev):
        if self.kind == "usb":
            ok, bgr = dev.read()
            return bgr if ok else None
        rgb, _depth = dev.read()
        if rgb is None:
            time.sleep(0.01)
            return None
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    def run(self):
        dev = self._open()
        if dev is None:
            return
        self.status = "연결됨"
        n, t0, last = 0, time.time(), None
        while self.running:
            bgr = self._read(dev)
            if bgr is None:
                continue
            if self.kind == "hp60c" and last is not None and np.array_equal(bgr[::40, ::40], last):
                time.sleep(0.005)  # 브리지가 아직 새 화면을 안 씀
                continue
            last = bgr[::40, ::40].copy()
            with self.lock:
                self.frame = bgr
            n += 1
            if time.time() - t0 >= 1.0:
                self.fps, n, t0 = n / (time.time() - t0), 0, time.time()
        if self.kind == "usb":
            dev.release()
        else:
            dev.close()

    def latest(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()


def tile(r: Reader) -> np.ndarray:
    img = r.latest()
    if img is None:
        img = np.zeros((TILE_H, TILE_W, 3), np.uint8)
        text2 = r.status
    else:
        img = cv2.resize(img, (TILE_W, TILE_H))
        text2 = f"{r.fps:4.1f} fps"
    # 한글은 OpenCV 글꼴로 못 그려서 영어 라벨 + 번호만
    kind = f"USB {r.index}" if r.kind == "usb" else f"HP60C {r.index}"
    cv2.rectangle(img, (0, 0), (TILE_W, 28), (0, 0, 0), -1)
    cv2.putText(img, f"{kind}  {text2 if r.frame is not None else ''}", (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    if r.frame is None:
        cv2.putText(img, "no image", (TILE_W // 2 - 60, TILE_H // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 0, 255), 2)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--snap", type=float, default=0, help="이 초 뒤 화면 한 장 저장하고 계속 (확인용)")
    args = ap.parse_args()
    readers = [Reader(*c) for c in CAMERAS]
    for r in readers:
        r.start()
    snaps = Path(__file__).parent / "snaps"
    t_start, snapped = time.time(), False
    win = "cam4 - q/ESC quit, s save"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, TILE_W * 2, TILE_H * 2)
    try:
        while True:
            t = [tile(r) for r in readers]
            grid = np.vstack([np.hstack(t[:2]), np.hstack(t[2:])])
            cv2.imshow(win, grid)
            k = cv2.waitKey(30) & 0xFF
            if args.snap and not snapped and time.time() - t_start > args.snap:
                k, snapped = ord("s"), True
            if k == ord("s"):
                snaps.mkdir(exist_ok=True)
                p = snaps / f"cam4_{time.strftime('%H%M%S')}.jpg"
                cv2.imwrite(str(p), grid)
                print("저장:", p, " fps:", [round(r.fps, 1) for r in readers], flush=True)
            if k in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        for r in readers:
            r.running = False
        time.sleep(0.3)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
