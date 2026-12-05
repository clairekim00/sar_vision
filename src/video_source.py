"""영상 입력 통합: 웹캠 / 영상 파일 / RTSP·HTTP 스트림 / Unity.

사용법:
    with open_source("data/videos/test.mp4") as src:
        for frame in src:           # BGR np.ndarray
            ...

source 문자열 규칙 (Settings.source):
    "0", "1"            웹캠 번호
    "rtsp://..." 등     네트워크 스트림
    "unity" / "unity:5005"  Unity에서 TCP로 보내는 프레임 (기본 포트 5005)
    그 외               영상 파일 경로

단독 실행:
    python -m src.video_source [source] [--seconds 5] [--show]
"""

from __future__ import annotations

import json
import queue
import socket
import struct
import threading
import time
from abc import ABC, abstractmethod
from pathlib import Path

import cv2
import numpy as np

from src.config import get_logger

log = get_logger(__name__)

UNITY_DEFAULT_PORT = 5005


class VideoSource(ABC):
    """모든 입력의 공통 인터페이스."""

    name: str = ""
    is_live: bool = True        # 실시간 소스면 True (웹캠·스트림·Unity), 파일이면 False

    def __init__(self) -> None:
        self.width = 0
        self.height = 0
        self.fps = 0.0
        self._opened = False

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def read(self, timeout: float = 1.0) -> np.ndarray | None:
        """다음 프레임(BGR). 아직 새 프레임이 없거나 끝났으면 None. 끝났는지는 is_open으로 확인."""

    @abstractmethod
    def release(self) -> None: ...

    @property
    def is_open(self) -> bool:
        return self._opened

    def __enter__(self) -> "VideoSource":
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.release()

    def __iter__(self):
        while self.is_open:
            frame = self.read()
            if frame is not None:
                yield frame

    def __repr__(self) -> str:
        return f"{type(self).__name__}({self.name!r}, {self.width}x{self.height}, {self.fps:.1f}fps)"


class _LatestFrame:
    """백그라운드 스레드가 넣은 최신 프레임 하나만 보관 (실시간 소스의 지연 누적 방지)."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._frame: np.ndarray | None = None
        self._seq = 0
        self._read_seq = 0

    def put(self, frame: np.ndarray) -> None:
        with self._cond:
            self._frame = frame
            self._seq += 1
            self._cond.notify_all()

    def get(self, timeout: float) -> np.ndarray | None:
        with self._cond:
            if not self._cond.wait_for(lambda: self._seq != self._read_seq, timeout):
                return None
            self._read_seq = self._seq
            return self._frame


# ── OpenCV: 웹캠 / 파일 / 스트림 ──────────────────────────
class OpenCVSource(VideoSource):
    def __init__(self, source: str | int, realtime: bool = True, loop: bool = False):
        """
        realtime: 파일을 원래 FPS 속도로 재생 (False면 최대한 빠르게)
        loop:     파일이 끝나면 처음부터 다시
        """
        super().__init__()
        self.source = int(source) if str(source).isdigit() else str(source)
        self.name = str(source)
        self.is_live = not isinstance(self.source, str) or "://" in self.source
        self.realtime = realtime
        self.loop = loop

        self._cap: cv2.VideoCapture | None = None
        self._latest = _LatestFrame()
        self._thread: threading.Thread | None = None
        self._next_time = 0.0

    def open(self) -> None:
        if isinstance(self.source, str) and not self.is_live and not Path(self.source).exists():
            raise FileNotFoundError(f"영상 파일이 없습니다: {self.source}")

        cap = cv2.VideoCapture(self.source)
        if not cap.isOpened():
            hint = " (WSL에서는 USB 웹캠을 usbipd로 연결해야 합니다)" if isinstance(self.source, int) else ""
            raise IOError(f"입력을 열 수 없습니다: {self.source}{hint}")

        self._cap = cap
        self.width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = cap.get(cv2.CAP_PROP_FPS)
        self.fps = fps if 0 < fps < 240 else 30.0
        self._opened = True

        if self.is_live:
            self._thread = threading.Thread(target=self._grab_loop, daemon=True, name=f"grab-{self.name}")
            self._thread.start()
        log.info("입력 열림: %r", self)

    def _grab_loop(self) -> None:
        while self._opened:
            ok, frame = self._cap.read()
            if not ok:
                log.warning("스트림에서 프레임을 받지 못했습니다: %s", self.name)
                self._opened = False
                break
            self._latest.put(frame)

    def read(self, timeout: float = 1.0) -> np.ndarray | None:
        if not self._opened:
            return None
        if self.is_live:
            return self._latest.get(timeout)

        # 파일: 원래 속도에 맞춰 대기
        if self.realtime:
            now = time.perf_counter()
            if self._next_time > now:
                time.sleep(self._next_time - now)
            self._next_time = max(now, self._next_time) + 1.0 / self.fps

        ok, frame = self._cap.read()
        if not ok:
            if self.loop:
                self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, frame = self._cap.read()
            if not ok:
                self._opened = False
                return None
        return frame

    def release(self) -> None:
        self._opened = False
        if self._thread:
            self._thread.join(timeout=2)
        if self._cap:
            self._cap.release()
            self._cap = None


# ── Unity: TCP 양방향 (프레임·이벤트 수신, 탐지 결과 송신) ─────────
class UnitySource(VideoSource):
    """Python이 서버, Unity가 클라이언트 (Unity 쪽: Assets/Scripts/FrameStreamer.cs).

    Unity → Python : [4바이트 big-endian 길이 N][N바이트 payload]
        payload[0] == 0 : 프레임  [uint32 big-endian frame_id][JPEG]
        payload[0] == 1 : 이벤트  UTF-8 JSON  (예: {"type": "survivor_confirmed", ...})
        payload[0] == 2 : 센서    라이다·주행 기록 (src/autonomy/sensors.py) → poll_sensors()
                          정답 격자 이벤트({"type": "gt_grid"})도 탐지 쪽이 아니라 poll_sensors()로 보냄
    Python → Unity : [4바이트 big-endian 길이 N][N바이트 UTF-8 JSON]  (send_json)

    Unity(Windows)는 localhost:port 로 접속한다 (WSL2가 Windows의 localhost를 WSL로 전달).
    접속이 끊기면 다시 접속을 기다린다.
    """

    MAX_FRAME_BYTES = 20 * 1024 * 1024
    TYPE_FRAME = 0
    TYPE_EVENT = 1
    TYPE_SENSOR = 2

    def __init__(self, port: int = UNITY_DEFAULT_PORT, host: str = "0.0.0.0"):
        super().__init__()
        self.host = host
        self.port = port
        self.name = f"unity:{port}"
        self.is_live = True
        self.connected = False
        self.last_frame_id = -1          # read()가 돌려준 프레임의 id (Unity가 카메라 자세를 찾는 키)

        self._server: socket.socket | None = None
        self._conn: socket.socket | None = None
        self._send_lock = threading.Lock()
        self._latest = _LatestFrame()
        self._events: queue.Queue[dict] = queue.Queue()
        self._sensors: queue.Queue[tuple[int, bytes]] = queue.Queue(maxsize=600)   # (1=정답 격자 JSON | 2=센서 패킷, 본문)
        self._thread: threading.Thread | None = None
        self._frame_times: list[float] = []

    def open(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(4)
        srv.settimeout(0.5)  # release() 시 accept 대기에서 빠져나오기 위해
        self._server = srv
        self._opened = True
        self._thread = threading.Thread(target=self._serve, daemon=True, name="unity-recv")
        self._thread.start()
        log.info("Unity 접속 대기: %s:%d", self.host, self.port)

    def _serve(self) -> None:
        while self._opened:
            try:
                conn, addr = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            log.info("Unity 접속: %s:%d", *addr)
            self._conn = conn
            self.connected = True
            try:
                self._recv_loop(conn)
            except _PeerClosed:
                log.info("Unity 접속 종료")
            except (ConnectionError, OSError) as e:
                if self._opened:
                    log.warning("Unity 연결 끊김: %s", e)
            finally:
                self.connected = False
                self._conn = None
                conn.close()

    def _recv_loop(self, conn: socket.socket) -> None:
        conn.settimeout(None)
        while self._opened:
            (size,) = struct.unpack(">I", _recv_exact(conn, 4))
            if size < 2 or size > self.MAX_FRAME_BYTES:
                raise ConnectionError(f"잘못된 메시지 크기: {size}")
            data = _recv_exact(conn, size)
            kind = data[0]
            if kind == self.TYPE_FRAME:
                (frame_id,) = struct.unpack(">I", data[1:5])
                frame = cv2.imdecode(np.frombuffer(data, np.uint8, offset=5), cv2.IMREAD_COLOR)
                if frame is None:
                    log.warning("JPEG 디코딩 실패 (%d bytes)", size)
                    continue
                self.height, self.width = frame.shape[:2]
                self._update_fps()
                self._latest.put((frame_id, frame))
            elif kind == self.TYPE_EVENT:
                try:
                    ev = json.loads(data[1:].decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError) as e:
                    log.warning("이벤트 해석 실패: %s", e)
                    continue
                if ev.get("type") in ("gt_grid", "gt_people", "frame_meta", "depth", "gt_low"):     # 자율주행 노드가 받음 (스캔과 같은 순서로 녹화)
                    self._put_sensor(self.TYPE_EVENT, bytes(data[1:]))
                else:
                    self._events.put(ev)
            elif kind == self.TYPE_SENSOR:
                self._put_sensor(self.TYPE_SENSOR, bytes(data[1:]))
            else:
                raise ConnectionError(f"알 수 없는 메시지 종류: {kind}")

    def _update_fps(self) -> None:
        now = time.perf_counter()
        self._frame_times.append(now)
        self._frame_times = [t for t in self._frame_times if now - t <= 1.0]
        self.fps = float(len(self._frame_times))

    def read(self, timeout: float = 1.0) -> np.ndarray | None:
        if not self._opened:
            return None
        item = self._latest.get(timeout)
        if item is None:
            return None
        self.last_frame_id, frame = item
        return frame

    def send_json(self, obj: dict) -> bool:
        """Unity로 JSON 메시지 전송. 접속돼 있지 않으면 False."""
        conn = self._conn
        if conn is None:
            return False
        body = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        try:
            with self._send_lock:
                conn.sendall(struct.pack(">I", len(body)) + body)
            return True
        except OSError:
            return False

    def _put_sensor(self, kind: int, body: bytes) -> None:
        try:
            self._sensors.put_nowait((kind, body))
        except queue.Full:                  # 자율주행 노드가 밀리면 가장 오래된 것을 버림
            try:
                self._sensors.get_nowait()
            except queue.Empty:
                pass
            self._sensors.put_nowait((kind, body))

    def poll_sensors(self, timeout: float = 0.0) -> list[tuple[int, bytes]]:
        """센서 패킷·정답 격자를 모두 꺼낸다 (없으면 timeout초까지 기다림)."""
        out = []
        try:
            out.append(self._sensors.get(timeout=timeout) if timeout > 0 else self._sensors.get_nowait())
        except queue.Empty:
            return out
        while True:
            try:
                out.append(self._sensors.get_nowait())
            except queue.Empty:
                return out

    def poll_events(self) -> list[dict]:
        """Unity에서 온 이벤트를 모두 꺼낸다."""
        out = []
        while True:
            try:
                out.append(self._events.get_nowait())
            except queue.Empty:
                return out

    def release(self) -> None:
        self._opened = False
        for s in (self._conn, self._server):
            if s:
                try:
                    s.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    s.close()
                except OSError:
                    pass
        if self._thread:
            self._thread.join(timeout=2)
        self._server = None


class _PeerClosed(ConnectionError):
    """프레임 경계에서 상대가 정상적으로 연결을 닫음."""


def _recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            if not buf:
                raise _PeerClosed()
            raise ConnectionError("프레임을 받는 도중 연결이 끊겼습니다")
        buf.extend(chunk)
    return bytes(buf)


def open_source(source: str | int, **kwargs) -> VideoSource:
    """source 문자열을 보고 알맞은 VideoSource를 만든다 (open은 호출하지 않음)."""
    s = str(source).strip()
    if s.lower().startswith("unity"):
        _, _, port = s.partition(":")
        return UnitySource(int(port) if port else UNITY_DEFAULT_PORT)
    return OpenCVSource(s, **kwargs)


if __name__ == "__main__":
    import argparse

    from src.config import CAPTURES_DIR, Settings, setup_logging

    settings = Settings.from_env()
    setup_logging(settings.log_level)

    ap = argparse.ArgumentParser(description="입력 소스 테스트")
    ap.add_argument("source", nargs="?", default=settings.source)
    ap.add_argument("--seconds", type=float, default=5.0, help="읽을 시간(초)")
    ap.add_argument("--show", action="store_true", help="창으로 보기 (q로 종료)")
    args = ap.parse_args()

    src = open_source(args.source)
    count, last = 0, None
    with src:
        t0 = time.perf_counter()
        while src.is_open and time.perf_counter() - t0 < args.seconds:
            frame = src.read()
            if frame is None:
                continue
            count, last = count + 1, frame
            if args.show:
                cv2.imshow(src.name, frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
        elapsed = time.perf_counter() - t0
    cv2.destroyAllWindows()

    log.info("%r: %d프레임 / %.1f초 = %.1f fps", src, count, elapsed, count / elapsed if elapsed else 0)
    if last is not None:
        out = CAPTURES_DIR / "video_source_test.jpg"
        cv2.imwrite(str(out), last)
        log.info("마지막 프레임 저장: %s", out)
