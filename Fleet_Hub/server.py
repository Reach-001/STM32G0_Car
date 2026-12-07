#!/usr/bin/env python3
"""
Reach_Car 局域网车队中控网关 (Fleet Hub)
- 零第三方依赖（纯 Python 3 标准库 asyncio + RFC 6455 WebSocket），开箱即用。
- 同时提供：
    1. HTTP 静态网页服务：http://<本机局域网IP>:8080/ -> reach_car_ble_ui/index.html
    2. 小车接入通道：ws://<本机局域网IP>:8080/ws/car?id=CAR_01
    3. 网页控制台通道：ws://<本机局域网IP>:8080/ws/ui
- 支持多台小车自动上线、状态汇总、单车聚焦控制、多车批量控制、依次编队发车、全员急停。
"""

import argparse
import asyncio
import base64
import hashlib
import json
import os
import socket
import struct
import time
from pathlib import Path
from urllib.parse import parse_qs, urlparse

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
ROOT_DIR = Path(__file__).resolve().parent.parent
WEB_INDEX = ROOT_DIR / "reach_car_ble_ui" / "index.html"


def get_lan_ips():
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        if ip and not ip.startswith("127."):
            ips.append(ip)
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass
    return ips or ["127.0.0.1"]


class WSConn:
    """轻量 RFC 6455 WebSocket 连接封装（纯 asyncio）"""

    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter, peer: str):
        self.reader = reader
        self.writer = writer
        self.peer = peer
        self.closed = False
        self._lock = asyncio.Lock()

    async def send_frame(self, opcode: int, payload: bytes):
        if self.closed:
            return
        n = len(payload)
        header = bytearray([0x80 | (opcode & 0x0F)])
        if n < 126:
            header.append(n)
        elif n < 65536:
            header.append(126)
            header.extend(struct.pack("!H", n))
        else:
            header.append(127)
            header.extend(struct.pack("!Q", n))
        try:
            async with self._lock:
                self.writer.write(bytes(header) + payload)
                await self.writer.drain()
        except Exception:
            self.closed = True

    async def send_text(self, text: str):
        await self.send_frame(0x1, text.encode("utf-8"))

    async def recv_message(self):
        """读取一条完整文本消息；返回 None 表示连接关闭"""
        chunks = bytearray()
        while not self.closed:
            try:
                hdr = await self.reader.readexactly(2)
            except (asyncio.IncompleteReadError, ConnectionResetError, OSError):
                self.closed = True
                return None

            b1, b2 = hdr[0], hdr[1]
            fin = (b1 & 0x80) != 0
            opcode = b1 & 0x0F
            masked = (b2 & 0x80) != 0
            length = b2 & 0x7F

            try:
                if length == 126:
                    length = struct.unpack("!H", await self.reader.readexactly(2))[0]
                elif length == 127:
                    length = struct.unpack("!Q", await self.reader.readexactly(8))[0]
                if length > 65536:
                    self.closed = True
                    return None
                mask_key = await self.reader.readexactly(4) if masked else None
                data = bytearray(await self.reader.readexactly(length)) if length else bytearray()
            except (asyncio.IncompleteReadError, ConnectionResetError, OSError):
                self.closed = True
                return None

            if mask_key:
                for i in range(length):
                    data[i] ^= mask_key[i & 3]

            if opcode == 0x8:  # CLOSE
                await self.send_frame(0x8, b"")
                self.closed = True
                return None
            if opcode == 0x9:  # PING
                await self.send_frame(0xA, bytes(data))
                continue
            if opcode == 0xA:  # PONG
                continue
            if opcode in (0x1, 0x2, 0x0):
                chunks.extend(data)
                if fin:
                    return chunks.decode("utf-8", errors="replace")
        return None

    async def close(self):
        if not self.closed:
            self.closed = True
            try:
                self.writer.close()
                await self.writer.wait_closed()
            except Exception:
                pass


class CarSession:
    def __init__(self, car_id: str, conn: WSConn, ip: str):
        self.id = car_id
        self.conn = conn
        self.ip = ip
        self.online = True
        self.last_seen = time.time()
        self.stat = {
            "mode": 0,
            "bat_mv": 0,
            "bat_pct": 0,
            "bat_low": 0,
            "vl": 0,
            "vr": 0,
            "tl": 0,
            "tr": 0,
            "err": 0,
            "mos": 0,
            "lost": 0,
        }

    def to_dict(self):
        return {
            "id": self.id,
            "ip": self.ip,
            "online": self.online,
            "age_ms": int((time.time() - self.last_seen) * 1000),
            "stat": self.stat,
        }


class FleetHub:
    def __init__(self):
        self.cars: dict[str, CarSession] = {}
        self.ui_clients: set[WSConn] = set()

    def roster_payload(self) -> str:
        items = [c.to_dict() for c in sorted(self.cars.values(), key=lambda x: x.id)]
        return json.dumps({"type": "roster", "cars": items}, ensure_ascii=False)

    async def broadcast_ui(self, text: str):
        dead = []
        for ui in list(self.ui_clients):
            await ui.send_text(text)
            if ui.closed:
                dead.append(ui)
        for ui in dead:
            self.ui_clients.discard(ui)

    async def send_to_targets(self, targets, line: str):
        if not line.endswith("\n"):
            line += "\r\n"
        if targets == "ALL":
            car_ids = [cid for cid, c in self.cars.items() if c.online]
        else:
            car_ids = [cid for cid in targets if cid in self.cars and self.cars[cid].online]

        await asyncio.gather(
            *(self.cars[cid].conn.send_text(line) for cid in car_ids),
            return_exceptions=True,
        )

    async def handle_car_ws(self, conn: WSConn, car_id: str, peer_ip: str):
        # 若同 ID 旧连接仍在，优雅替换
        old = self.cars.get(car_id)
        if old is not None and old.conn is not conn:
            await old.conn.close()

        session = CarSession(car_id, conn, peer_ip)
        self.cars[car_id] = session
        print(f"[CAR +] {car_id} 已上线 ({peer_ip})，当前在线 {sum(c.online for c in self.cars.values())} 台")
        await self.broadcast_ui(self.roster_payload())
        # 上线自动请求同步参数和状态
        await conn.send_text("GET,PARAM\r\n")
        await conn.send_text("GET,STAT\r\n")

        try:
            while True:
                msg = await conn.recv_message()
                if msg is None:
                    break
                session.last_seen = time.time()
                for raw in msg.splitlines():
                    line = raw.strip()
                    if not line:
                        continue
                    if line.startswith("STAT,"):
                        parts = line[5:].split(",")
                        if len(parts) >= 11:
                            try:
                                nums = [int(x) for x in parts[:11]]
                                session.stat = {
                                    "mode": nums[0],
                                    "bat_mv": nums[1],
                                    "bat_pct": nums[2],
                                    "bat_low": nums[3],
                                    "vl": nums[4],
                                    "vr": nums[5],
                                    "tl": nums[6],
                                    "tr": nums[7],
                                    "err": nums[8],
                                    "mos": nums[9],
                                    "lost": nums[10],
                                }
                            except ValueError:
                                pass
                    await self.broadcast_ui(
                        json.dumps({"type": "rx", "id": car_id, "line": line}, ensure_ascii=False)
                    )
        finally:
            if self.cars.get(car_id) is session:
                session.online = False
                print(f"[CAR -] {car_id} 已离线 ({peer_ip})")
                await self.broadcast_ui(self.roster_payload())
            await conn.close()

    async def handle_ui_ws(self, conn: WSConn):
        self.ui_clients.add(conn)
        print(f"[UI  +] 控制台接入 ({conn.peer})，当前页面数 {len(self.ui_clients)}")
        await conn.send_text(self.roster_payload())

        try:
            while True:
                msg = await conn.recv_message()
                if msg is None:
                    break
                try:
                    obj = json.loads(msg)
                except json.JSONDecodeError:
                    continue

                mtype = obj.get("type")
                if mtype == "cmd":
                    targets = obj.get("targets", [])
                    line = str(obj.get("line", ""))
                    if line:
                        await self.send_to_targets(targets, line)
                elif mtype == "stagger":
                    targets = obj.get("targets", [])
                    line = str(obj.get("line", "MODE,2\r\n"))
                    interval_ms = max(100, min(10000, int(obj.get("interval_ms", 1000))))
                    asyncio.create_task(self._run_stagger(targets, line, interval_ms))
                elif mtype == "roster":
                    await conn.send_text(self.roster_payload())
        finally:
            self.ui_clients.discard(conn)
            print(f"[UI  -] 控制台断开 ({conn.peer})，剩余页面数 {len(self.ui_clients)}")
            # 若所有控制台都断开，仅对处于「遥控模式(mode==1)」的小车发急停；自动巡线中的小车不受打扰
            if len(self.ui_clients) == 0:
                remote_ids = [
                    cid for cid, c in self.cars.items() if c.online and c.stat.get("mode") == 1
                ]
                if remote_ids:
                    await self.send_to_targets(remote_ids, "S\r\n")
            await conn.close()

    async def _run_stagger(self, targets, line: str, interval_ms: int):
        car_ids = (
            [cid for cid, c in sorted(self.cars.items()) if c.online]
            if targets == "ALL"
            else [cid for cid in targets if cid in self.cars and self.cars[cid].online]
        )
        for idx, cid in enumerate(car_ids):
            if idx > 0:
                await asyncio.sleep(interval_ms / 1000.0)
            await self.send_to_targets([cid], line)
            await self.broadcast_ui(
                json.dumps({"type": "sys", "msg": f"编队发车 -> {cid}"}, ensure_ascii=False)
            )

    async def periodic_roster_task(self):
        while True:
            await asyncio.sleep(1.0)
            if self.ui_clients and self.cars:
                await self.broadcast_ui(self.roster_payload())

    async def handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        peer_info = writer.get_extra_info("peername")
        peer_ip = peer_info[0] if peer_info else "unknown"
        peer = f"{peer_ip}:{peer_info[1]}" if peer_info else "unknown"

        try:
            raw_hdr = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=5.0)
        except Exception:
            writer.close()
            return

        lines = raw_hdr.decode("utf-8", errors="replace").split("\r\n")
        if not lines:
            writer.close()
            return

        req_parts = lines[0].split(" ")
        if len(req_parts) < 2:
            writer.close()
            return

        method, raw_path = req_parts[0], req_parts[1]
        parsed = urlparse(raw_path)
        path = parsed.path
        qs = parse_qs(parsed.query)

        headers = {}
        for h in lines[1:]:
            if ":" in h:
                k, v = h.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        # WebSocket Upgrade 请求
        if headers.get("upgrade", "").lower() == "websocket" and "sec-websocket-key" in headers:
            accept = base64.b64encode(
                hashlib.sha1((headers["sec-websocket-key"] + WS_GUID).encode("ascii")).digest()
            ).decode("ascii")
            resp = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
            )
            writer.write(resp.encode("ascii"))
            await writer.drain()

            ws = WSConn(reader, writer, peer)
            if path == "/ws/car":
                car_id = (qs.get("id", [f"CAR_{peer_ip.split('.')[-1]}"])[0] or "CAR").strip()[:20]
                await self.handle_car_ws(ws, car_id, peer_ip)
            elif path == "/ws/ui":
                await self.handle_ui_ws(ws)
            else:
                await ws.close()
            return

        # HTTP 静态网页与健康检查
        if method == "GET" and path in ("/", "/index.html"):
            if WEB_INDEX.exists():
                body = WEB_INDEX.read_bytes()
                hdr = (
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: text/html; charset=utf-8\r\n"
                    f"Content-Length: {len(body)}\r\n"
                    "Cache-Control: no-cache\r\n"
                    "Connection: close\r\n\r\n"
                ).encode("ascii")
                writer.write(hdr + body)
            else:
                writer.write(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n")
            await writer.drain()
            writer.close()
            return

        if method == "GET" and path == "/api/cars":
            body = self.roster_payload().encode("utf-8")
            hdr = (
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: application/json; charset=utf-8\r\n"
                "Access-Control-Allow-Origin: *\r\n"
                f"Content-Length: {len(body)}\r\n"
                "Connection: close\r\n\r\n"
            ).encode("ascii")
            writer.write(hdr + body)
            await writer.drain()
            writer.close()
            return

        writer.write(b"HTTP/1.1 302 Found\r\nLocation: /\r\nContent-Length: 0\r\n\r\n")
        await writer.drain()
        writer.close()


async def main():
    parser = argparse.ArgumentParser(description="Reach_Car 局域网车队中控网关")
    parser.add_argument("--host", default="0.0.0.0", help="监听地址 (默认 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8080, help="监听端口 (默认 8080)")
    args = parser.parse_args()

    hub = FleetHub()
    server = await asyncio.start_server(hub.handle_client, args.host, args.port)
    asyncio.create_task(hub.periodic_roster_task())

    lan_ips = get_lan_ips()
    print("=" * 62)
    print("  Reach_Car 局域网车队中控网关 (Fleet Hub) 已启动")
    print("=" * 62)
    for ip in lan_ips:
        print(f"  网页总控地址 (电脑/iPad/手机浏览器打开):  http://{ip}:{args.port}")
        print(f"  小车配网填写的中枢 IP:                    {ip}  (端口 {args.port})")
    print("=" * 62)
    print("  按 Ctrl+C 停止服务\n")

    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nFleet Hub 已停止。")
