#!/usr/bin/env python3
"""
RPLIDAR A1 + Camera WebSocket Server for PWA Dashboard
Streams scan data and camera feeds, allows parameter configuration via WebSocket.
"""

import asyncio
import json
import logging
import argparse
import time
import base64
import threading
from dataclasses import dataclass, asdict
from typing import Optional, List, Dict, Any
from pathlib import Path

try:
    import websockets
except ImportError:
    print("Installing websockets...")
    import subprocess
    subprocess.check_call(['pip', 'install', 'websockets', '--break-system-packages'])
    import websockets

try:
    import cv2
except ImportError:
    print("Installing opencv-python...")
    import subprocess
    subprocess.check_call(['pip', 'install', 'opencv-python', '--break-system-packages'])
    import cv2

RPLIDAR_AVAILABLE = False
try:
    from rplidar import RPLidar
    RPLIDAR_AVAILABLE = True
except ImportError:
    print("Warning: rplidar library not found. Running in simulation mode.")

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)


@dataclass
class ScanConfig:
    port: str = "/dev/ttyUSB0"
    baudrate: int = 115200
    scan_mode: str = "Boost"
    min_quality: int = 0
    min_distance: float = 0.0
    max_distance: float = 12000.0
    angle_offset: float = 0.0


@dataclass
class ScanPoint:
    angle: float
    distance: float
    quality: int


@dataclass 
class ScanFrame:
    timestamp: float
    points: List[Dict[str, float]]
    scan_rate: float
    point_count: int
    config: Dict[str, Any]


class CameraManager:
    """Manages CSI camera capture on Jetson"""
    
    def __init__(self):
        self.cameras: Dict[int, cv2.VideoCapture] = {}
        self.current_frames: Dict[int, Optional[bytes]] = {0: None, 1: None}
        self.running = False
        self.capture_threads: Dict[int, threading.Thread] = {}
        self.frame_locks: Dict[int, threading.Lock] = {0: threading.Lock(), 1: threading.Lock()}
        
    def _gstreamer_pipeline(self, sensor_id: int, width: int = 640, height: int = 480, fps: int = 15) -> str:
        """Create GStreamer pipeline for CSI camera on Jetson"""
        return (
            f"nvarguscamerasrc sensor-id={sensor_id} ! "
            f"video/x-raw(memory:NVMM), width=1280, height=720, framerate={fps}/1 ! "
            f"nvvidconv ! video/x-raw, width={width}, height={height}, format=BGRx ! "
            f"videoconvert ! video/x-raw, format=BGR ! appsink drop=1"
        )
    
    def _capture_loop(self, camera_id: int):
        """Continuous capture loop for a camera"""
        logger.info(f"Starting capture loop for camera {camera_id}")
        
        pipeline = self._gstreamer_pipeline(camera_id)
        cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        
        if not cap.isOpened():
            logger.error(f"Failed to open camera {camera_id} with GStreamer, trying V4L2...")
            cap = cv2.VideoCapture(camera_id)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        if not cap.isOpened():
            logger.error(f"Failed to open camera {camera_id}")
            return
            
        logger.info(f"Camera {camera_id} opened successfully")
        
        while self.running:
            ret, frame = cap.read()
            if ret:
                # Encode as JPEG
                _, buffer = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                with self.frame_locks[camera_id]:
                    self.current_frames[camera_id] = base64.b64encode(buffer).decode('utf-8')
            else:
                time.sleep(0.1)
                
        cap.release()
        logger.info(f"Camera {camera_id} capture loop ended")
    
    def start(self):
        """Start camera capture threads"""
        self.running = True
        for cam_id in [0, 1]:
            thread = threading.Thread(target=self._capture_loop, args=(cam_id,), daemon=True)
            thread.start()
            self.capture_threads[cam_id] = thread
            time.sleep(1)  # Stagger camera initialization
    
    def stop(self):
        """Stop camera capture"""
        self.running = False
        for thread in self.capture_threads.values():
            thread.join(timeout=2)
    
    def get_frame(self, camera_id: int) -> Optional[str]:
        """Get latest frame as base64 JPEG"""
        with self.frame_locks[camera_id]:
            return self.current_frames.get(camera_id)


class RPLidarManager:
    def __init__(self, config: ScanConfig, simulate: bool = False):
        self.config = config
        self.simulate = simulate or not RPLIDAR_AVAILABLE
        self.lidar: Optional[RPLidar] = None
        self.connected = False
        self.scanning = False
        self.last_scan_time = time.time()
        self.scan_count = 0
        self.current_scan_rate = 0.0
        
    async def connect(self) -> bool:
        if self.simulate:
            logger.info("Running in SIMULATION mode")
            self.connected = True
            return True
            
        try:
            self.lidar = RPLidar(self.config.port, baudrate=self.config.baudrate)
            info = self.lidar.get_info()
            health = self.lidar.get_health()
            logger.info(f"Connected to RPLIDAR: {info}")
            logger.info(f"Health: {health}")
            self.connected = True
            return True
        except Exception as e:
            logger.error(f"Failed to connect to RPLIDAR: {e}")
            logger.info("Falling back to simulation mode")
            self.simulate = True
            self.connected = True
            return True
    
    def disconnect(self):
        if self.lidar:
            try:
                self.lidar.stop()
                self.lidar.stop_motor()
                self.lidar.disconnect()
            except:
                pass
        self.connected = False
        self.scanning = False
        
    def _generate_simulated_scan(self) -> List[ScanPoint]:
        import math
        import random
        
        points = []
        num_points = 360
        
        for i in range(num_points):
            angle = i
            base_distance = 3000
            
            if 45 <= angle <= 135:
                distance = 2000 + random.uniform(-100, 100)
            elif 180 <= angle <= 270:
                distance = 4000 + random.uniform(-100, 100)
            else:
                distance = base_distance + random.uniform(-200, 200)
            
            if random.random() < 0.05:
                distance = random.uniform(500, 1500)
            
            quality = max(0, min(15, int(15 - (distance / 1000) + random.uniform(-2, 2))))
            
            points.append(ScanPoint(
                angle=angle + self.config.angle_offset,
                distance=distance,
                quality=quality
            ))
            
        return points
    
    async def get_scan(self) -> Optional[ScanFrame]:
        if not self.connected:
            return None
            
        current_time = time.time()
        
        if self.simulate:
            await asyncio.sleep(0.1)
            points = self._generate_simulated_scan()
        else:
            try:
                scan_data = []
                for scan in self.lidar.iter_scans():
                    for quality, angle, distance in scan:
                        scan_data.append(ScanPoint(
                            angle=(angle + self.config.angle_offset) % 360,
                            distance=distance,
                            quality=quality
                        ))
                    break
                points = scan_data
            except Exception as e:
                logger.error(f"Scan error: {e}")
                return None
        
        filtered_points = [
            p for p in points
            if p.quality >= self.config.min_quality
            and self.config.min_distance <= p.distance <= self.config.max_distance
        ]
        
        time_delta = current_time - self.last_scan_time
        if time_delta > 0:
            self.current_scan_rate = 1.0 / time_delta
        self.last_scan_time = current_time
        self.scan_count += 1
        
        return ScanFrame(
            timestamp=current_time,
            points=[asdict(p) for p in filtered_points],
            scan_rate=round(self.current_scan_rate, 2),
            point_count=len(filtered_points),
            config=asdict(self.config)
        )
    
    def update_config(self, updates: Dict[str, Any]):
        for key, value in updates.items():
            if hasattr(self.config, key):
                setattr(self.config, key, value)
                logger.info(f"Config updated: {key} = {value}")


class WebSocketServer:
    def __init__(self, lidar_manager: RPLidarManager, camera_manager: CameraManager,
                 host: str = "0.0.0.0", port: int = 8765):
        self.lidar = lidar_manager
        self.camera = camera_manager
        self.host = host
        self.port = port
        self.clients: set = set()
        self.streaming = False
        self.view_mode = "lidar"  # "lidar", "cam0", "cam1"
        
    async def register(self, websocket):
        self.clients.add(websocket)
        logger.info(f"Client connected. Total clients: {len(self.clients)}")
        await websocket.send(json.dumps({
            "type": "status",
            "connected": self.lidar.connected,
            "streaming": self.streaming,
            "simulate": self.lidar.simulate,
            "config": asdict(self.lidar.config),
            "view_mode": self.view_mode
        }))
        
    async def unregister(self, websocket):
        self.clients.discard(websocket)
        logger.info(f"Client disconnected. Total clients: {len(self.clients)}")
        
    async def broadcast(self, message: str):
        if self.clients:
            await asyncio.gather(
                *[client.send(message) for client in self.clients],
                return_exceptions=True
            )
    
    async def handle_message(self, websocket, message: str):
        try:
            data = json.loads(message)
            msg_type = data.get("type", "")
            
            if msg_type == "start_stream":
                self.streaming = True
                await websocket.send(json.dumps({"type": "ack", "action": "start_stream"}))
            elif msg_type == "stop_stream":
                self.streaming = False
                await websocket.send(json.dumps({"type": "ack", "action": "stop_stream"}))
            elif msg_type == "set_view":
                self.view_mode = data.get("mode", "lidar")
                logger.info(f"View mode changed to: {self.view_mode}")
                await self.broadcast(json.dumps({"type": "view_changed", "mode": self.view_mode}))
            elif msg_type == "update_config":
                self.lidar.update_config(data.get("config", {}))
                await self.broadcast(json.dumps({
                    "type": "config_updated",
                    "config": asdict(self.lidar.config)
                }))
            elif msg_type == "get_status":
                await websocket.send(json.dumps({
                    "type": "status",
                    "connected": self.lidar.connected,
                    "streaming": self.streaming,
                    "simulate": self.lidar.simulate,
                    "config": asdict(self.lidar.config),
                    "view_mode": self.view_mode
                }))
        except Exception as e:
            logger.error(f"Error handling message: {e}")
    
    async def stream_data(self):
        """Stream LIDAR or camera data based on view mode"""
        while True:
            if self.streaming and self.clients:
                if self.view_mode == "lidar":
                    scan = await self.lidar.get_scan()
                    if scan:
                        await self.broadcast(json.dumps({
                            "type": "scan",
                            "data": asdict(scan)
                        }))
                elif self.view_mode in ["cam0", "cam1"]:
                    cam_id = 0 if self.view_mode == "cam0" else 1
                    frame = self.camera.get_frame(cam_id)
                    if frame:
                        await self.broadcast(json.dumps({
                            "type": "camera",
                            "camera_id": cam_id,
                            "frame": frame
                        }))
                    await asyncio.sleep(0.066)  # ~15 FPS for camera
            else:
                await asyncio.sleep(0.1)
    
    async def handler(self, websocket):
        await self.register(websocket)
        try:
            async for message in websocket:
                await self.handle_message(websocket, message)
        finally:
            await self.unregister(websocket)
    
    async def start(self):
        await self.lidar.connect()
        self.camera.start()
        stream_task = asyncio.create_task(self.stream_data())
        logger.info(f"Starting WebSocket server on ws://{self.host}:{self.port}")
        async with websockets.serve(self.handler, self.host, self.port):
            await asyncio.Future()


def serve_static_files(directory: str, port: int = 8080):
    import http.server
    import socketserver
    import os
    
    os.chdir(directory)
    handler = http.server.SimpleHTTPRequestHandler
    httpd = socketserver.TCPServer(("0.0.0.0", port), handler)
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    logger.info(f"Static file server running on http://0.0.0.0:{port}")
    return httpd


def main():
    parser = argparse.ArgumentParser(description="RPLIDAR + Camera WebSocket Server")
    parser.add_argument("--port", "-p", type=str, default="/dev/ttyUSB0")
    parser.add_argument("--baudrate", "-b", type=int, default=115200)
    parser.add_argument("--ws-port", type=int, default=8765)
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--simulate", "-s", action="store_true")
    parser.add_argument("--no-http", action="store_true")
    parser.add_argument("--no-camera", action="store_true", help="Disable camera capture")
    
    args = parser.parse_args()
    config = ScanConfig(port=args.port, baudrate=args.baudrate)
    lidar = RPLidarManager(config, simulate=args.simulate)
    camera = CameraManager()
    server = WebSocketServer(lidar, camera, port=args.ws_port)
    
    if not args.no_http:
        script_dir = Path(__file__).parent
        serve_static_files(str(script_dir), args.http_port)
        print(f"\n{'='*60}")
        print(f"  RPLIDAR + Camera Dashboard")
        print(f"{'='*60}")
        print(f"  Dashboard URL: http://<jetson-ip>:{args.http_port}")
        print(f"  WebSocket:     ws://<jetson-ip>:{args.ws_port}")
        print(f"  Mode:          {'SIMULATION' if args.simulate else 'LIVE'}")
        print(f"  Cameras:       {'Disabled' if args.no_camera else 'CAM0 (IMX219) + CAM1 (IMX477)'}")
        print(f"{'='*60}\n")
    
    try:
        asyncio.run(server.start())
    except KeyboardInterrupt:
        logger.info("Shutting down...")
        camera.stop()
        lidar.disconnect()


if __name__ == "__main__":
    main()
