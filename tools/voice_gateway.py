"""Receive voice command IDs and preview or execute BearPi-Car movement."""

import argparse
import copy
from contextlib import ExitStack
from http.client import HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import shutil
import sys
from threading import Event, Lock, Thread
from uuid import uuid4
from urllib.request import ProxyHandler, Request, build_opener
from urllib.error import HTTPError

from dashboard_scene import ASSETS, DASHBOARD, DEMO_SCENE, load_dashboard_scene, load_navigation_gs, scene_targets
from reconstruction_jobs import ReconstructionJobs, UploadError
from run_car_route import car_poster, execute, load_route, positive_number, route_actions, timed_actions
from scene_navigation import AutoSceneNavigation, SceneNavigation
from usb_car_control import usb_car_poster
from voice_map import VoiceMap, VoiceMapError
from runtime_setup import RuntimeSetup,PULSE_SECONDS


FORWARD_ID = 22
BACKWARD_ID = 23
STOP_ID = 24
SERIAL_BAUD_RATE = 115200
SERIAL_READ_SIZE = 256
CAR_TASK_URL = "http://192.168.4.1/tasks/next"
CAR_STATUS_URL = "http://192.168.4.1/voice/status"
BLUE_CUP_TARGET = "blue_cup"
HOME_TARGET = "__home"
DEFAULT_MAP = Path(__file__).with_name("voice_map.json")
# The boot logger can prefix a voice line. Require the ID to be the last field.
SERIAL_VOICE_ID = re.compile(rb"\[VOICE\] ID=([0-9]{1,3})\r?\Z")


def validate_command_ids(cup_id, left_id, right_id):
    used = {FORWARD_ID, BACKWARD_ID, STOP_ID}
    for option, command_id in (("--blue-cup-id", cup_id), ("--left-id", left_id), ("--right-id", right_id)):
        if command_id is None:
            continue
        low, high = (1, 255) if option == "--blue-cup-id" else (5, 21)
        if type(command_id) is not int or not low <= command_id <= high:
            raise ValueError(f"{option} must be a measured command ID in {low}..{high}")
        if command_id in used:
            raise ValueError(f"{option} conflicts with another voice ID; all enabled IDs must be distinct from 22, 23 and 24")
        used.add(command_id)


class VoiceGateway:
    def __init__(self, cup_id, turn, distance, level, actions, post=None, manual_seconds=0.5,
                 targets=None, navigation=None, left_id=None, right_id=None,
                 turn_level=15, turn_seconds=0.3, voice_map=None,
                 turn_rate=None, left_rate=None, right_rate=None):
        validate_command_ids(cup_id, left_id, right_id)
        if type(turn_level) is not int or not 1 <= turn_level <= 30:
            raise ValueError("Voice turn level must be an integer in 1..30")
        if type(turn_seconds) not in (int, float) or not math.isfinite(turn_seconds) or turn_seconds <= 0:
            raise ValueError("Voice turn duration must be a positive finite number")
        self.cup_id = cup_id
        self.turn = turn
        self.distance = distance
        self.preview = route_actions(turn, distance, level)
        self.actions = actions
        self.targets = targets or {}
        self.navigation = navigation
        self.manual_actions = {
            FORWARD_ID: ("forward", level, level, manual_seconds),
            BACKWARD_ID: ("backward", -level, -level, manual_seconds),
        }
        if left_id is not None:
            self.manual_actions[left_id] = ("turn left", -turn_level, turn_level, turn_seconds)
        if right_id is not None:
            self.manual_actions[right_id] = ("turn right", turn_level, -turn_level, turn_seconds)
        self.turn_actions = {command_id: self.manual_actions[command_id]
                             for command_id in (left_id, right_id) if command_id is not None}
        self.level = level
        self.map = voice_map if voice_map is not None else VoiceMap(
            DEFAULT_MAP if DEFAULT_MAP.exists() else None)
        self.left_rate = left_rate or turn_rate
        self.right_rate = right_rate or turn_rate
        self.fast = False
        self.last_intent = None
        self.steps = list(self.preview)
        self.step_unit = "cm"
        self.post = post
        self.lock = Lock()
        self.worker = None
        self.cancel = None
        self.state = "idle"
        self.error = None
        self.last_command_id = None
        self.last_target = None
        self.closing = False
        self.car_connection = "not_polled"
        self.scene_id = None
        self.scene_assets = None
        self.navigation_rates = (None, None, None)
        self.motion_epoch = 0
        self.runtime_setup=None
        self.calibration_profile={}
        self.calibration_level=level
        self.reconstruction_id=None
        self.car_status_url=CAR_STATUS_URL

    def calibration_status(self):
        return dict(wheel_level=self.calibration_level,forward_cm_per_sec=self.navigation_rates[0],
                    left_deg_per_sec=self.navigation_rates[1],right_deg_per_sec=self.navigation_rates[2],
                    measurements=self.calibration_profile.get('measurements',{}),pulses=PULSE_SECONDS)

    def save_calibration(self,payload):
        with self.lock:
            if self.worker is not None or self.closing:return 409,{'error':'请等当前运动结束后再保存标定'}
            if self.runtime_setup is None:return 409,{'error':'尚未配置本机标定文件'}
            try:
                saved=self.runtime_setup.save_measurements(payload.get('wheel_level',self.calibration_level),payload)
            except (ValueError,TypeError) as exc:return 422,{'error':str(exc)}
            except OSError as exc:return 500,{'error':'保存标定失败：'+str(exc)}
            self.calibration_profile=saved;self.calibration_level=saved['wheel_level'];self.level=self.calibration_level
            self.navigation_rates=tuple(saved.get(k) for k in ('forward_cm_per_sec','left_deg_per_sec','right_deg_per_sec'))
            self.motion_epoch+=1
            if self.navigation:
                self.navigation.forward_rate,self.navigation.left_rate,self.navigation.right_rate=self.navigation_rates
                self.navigation.level=self.calibration_level;self.navigation.revision+=1
                if hasattr(self.navigation,'_status_cache'):self.navigation._status_cache.clear()
            self.left_rate,self.right_rate=self.navigation_rates[1:]
            return 200,{'calibration':self.calibration_status()}

    def test_motion(self,payload):
        action=payload.get('action');level=payload.get('wheel_level',self.calibration_level)
        if action not in PULSE_SECONDS or type(level) is not int or not 1<=level<=30:
            return 422,{'error':'标定动作或档位无效'}
        with self.lock:
            if not self.post or self.car_connection not in ('online','usb'):
                return 409,{'error':'小车尚未连通，不能执行实车短动'}
            if self.worker is not None or self.closing:return 409,{'error':'请先等待当前动作结束'}
            left,right={'forward':(level,level),'backward':(-level,-level),'left':(-level,level),'right':(level,-level)}[action]
            actions=[(action,left,right,PULSE_SECONDS[action])]
            self.motion_epoch+=1;self.step_unit='s';self.steps=list(actions);self.state='running';self.error=None
            self.last_command_id=self.last_target=None;self.cancel=Event()
            self.worker=Thread(target=self.run,args=(None,self.cancel,actions,actions))
            self.worker.start()
            return 202,{'action':action,'seconds':PULSE_SECONDS[action],'wheel_level':level}

    def report_car_connection(self, state):
        with self.lock:
            self.car_connection = state

    def status(self):
        with self.lock:
            steps = []
            for i, (name, left, right, amount) in enumerate(self.steps):
                if self.step_unit == "s":
                    unit, seconds = "s", amount
                else:
                    unit = "cm" if name == "forward" else "deg"
                    seconds = None
                    if self.actions is not None and i < len(self.actions):
                        seconds = self.actions[i][3]
                steps.append(dict(action=name, left=left, right=right, amount=amount, unit=unit, seconds=seconds))
            navigation = self.navigation
            nav_state = (navigation.source, navigation.revision, navigation.pose) if isinstance(navigation, AutoSceneNavigation) else None
            result = dict(mode="live" if self.post else "preview", state=self.state,
                        calibration=self.calibration_status(),reconstruction_id=self.reconstruction_id,
                        scene_id=self.scene_id,
                        blue_cup_id=self.cup_id, last_command_id=self.last_command_id,
                        turn_deg=self.turn, distance_cm=self.distance, steps=steps, error=self.error,
                        car_connection=self.car_connection, last_target=self.last_target,
                        manual_commands=[dict(command_id=command_id, action=name, left=left, right=right, seconds=seconds)
                                         for command_id, (name, left, right, seconds) in self.manual_actions.items()],
                        level=self.level, fast=self.fast, last_intent=self.last_intent,
                        voice_map=self.map.version,
                        navigation=navigation.status() if navigation is not None and nav_state is None else None)
        # A* may take seconds on large grids; it must never delay cancellation.
        if nav_state is not None:
            result["navigation"] = navigation.status(nav_state)
        return result

    def submit(self, command_id):
        return self._submit(command_id)

    def navigate(self, target_id=BLUE_CUP_TARGET, revision=None, scene_id=None):
        with self.lock:
            navigation = self.navigation
            if isinstance(navigation, AutoSceneNavigation):
                if self.closing or self.worker is not None:
                    return 409, {"error": "请等待当前运动或停车任务结束。"}
                if scene_id != self.scene_id or revision != str(navigation.revision):
                    return 409, {"error": "场景或起点已更新，请重新加载路线。"}
                state = (navigation.source, navigation.revision, navigation.pose)
                epoch = self.motion_epoch
        if isinstance(navigation, AutoSceneNavigation):
            route = navigation.plan_snapshot(target_id, state)
            return self._submit(None, target_id, revision, scene_id,
                                (navigation, state[1], epoch, route))
        return self._submit(None, target_id, revision, scene_id)

    def activate_scene(self, candidate, cloud=None, gaussians=None):
        """Replace scene and invalidate old navigation bindings without moving the car."""
        with self.lock:
            if self.worker is not None or self.closing:
                return 409, {"error": "请先停车并等待当前任务结束，再切换场景。"}
            if (candidate.get("calibration", {}).get("state") != "ready"
                    or not candidate.get("navigation_grid") or not candidate.get("geometry")
                    or not any(not item.get("unavailable_reason") for item in candidate.get("targets", []))):
                return 409, {"error": "尚无可靠标定或可通行路线，不能设为导航场景。"}
            active = copy.deepcopy(candidate)
            for target in active["targets"]:
                target["web_ready"] = not bool(target.get("unavailable_reason"))
            active.update(scene_id=uuid4().hex, web_navigation_configured=True, voice_navigation_configured=False)
            navigation = AutoSceneNavigation(active, self.level, *self.navigation_rates)
            active.pop("navigation_grid", None)
            self.scene_id = active["scene_id"]
            self.navigation = navigation
            self.scene_assets = (active, cloud, gaussians)
            self.cup_id = None
            self.targets = {}
            self.preview, self.actions = [], None
            self.steps = []
            self.state, self.error = "idle", None
            self.last_command_id = self.last_target = None
            return 200, {"scene_id": self.scene_id}

    def reset_navigation(self, scene_id=None):
        with self.lock:
            if self.scene_id is not None and scene_id != self.scene_id:
                return 409, {"error": "场景已切换，请重新加载后再重置起点。"}
            if not self.navigation or self.worker is not None or self.closing:
                return 409, {"error": "停车后才能重置小车的起点。"}
            if getattr(self.navigation,"scene_invalidated",False):
                return 409, {"error":"杯子已被接触，物体位置可能改变。请更新场景后再继续导航。"}
            self.navigation.edit_pose("start")
            self.state = "idle"
            self.error = None
            self.last_target = self.last_command_id = None
            return 200, {"navigation": self.navigation.status()}

    def _submit(self, command_id, target_id=None, revision=None, scene_id=None, prepared=None):
        with self.lock:
            if self.closing:
                return 503, {"error": "gateway is shutting down"}
            if self.post is not None and self.car_connection=="disconnected" and command_id!=STOP_ID:
                return 409, {"error":"尚未连接小车；当前仅准备实测模式，请连接小车后再发送运动指令。"}

            intent = None
            if command_id is not None:
                if type(command_id) is not int:
                    return 422, {"error": "command_id must be an integer"}
                if command_id in self.turn_actions:
                    intent = {"do": "turn"}
                else:
                    intent = self.map.resolve(command_id)
                # Stop is always accepted, even if a map omits it.
                if intent is None and command_id == STOP_ID:
                    intent = {"do": "stop"}
                if intent is None and command_id == self.cup_id:
                    intent = {"do": "target", "target": BLUE_CUP_TARGET}
                if intent is None:
                    return 422, {"error": "command_id is not mapped", "id": command_id,
                                 "mapped": sorted(self.map.commands)}
                self.last_intent = intent["do"]

            if intent and intent["do"] == "fast":
                self.fast = True
                return 200, {"ok": True, "fast": True}
            if intent and intent["do"] == "level":
                self.level = max(5, min(30, self.level + intent["delta"]))
                return 200, {"ok": True, "level": self.level}

            if intent and intent["do"] == "target":
                target_id = intent["target"]
            elif intent and intent["do"] == "home":
                target_id = HOME_TARGET

            if command_id is not None and target_id is not None and self.scene_id is not None:
                return 422, {"error": "Voice navigation bindings were cleared when the scene changed."}

            stopping = intent is not None and intent["do"] == "stop"

            if self.worker is not None and not stopping:
                return 409, {"error": "a movement or stop is already running"}

            if prepared and (self.navigation is not prepared[0] or self.navigation.revision != prepared[1]
                             or self.motion_epoch != prepared[2]):
                return 409, {"error": "规划期间收到停车、移动或场景变更，请重新确认路线。"}
            if target_id is not None and self.scene_id is not None and scene_id != self.scene_id:
                return 409, {"error": "场景已切换，请重新加载目标和路线。"}

            if intent and intent.get("local") and not stopping:
                self.last_command_id = command_id
                self.last_target = None
                self.state = "delegated"
                self.error = None
                print(f"voice command {command_id}: delegated to handset", flush=True)
                return 202, {"accepted": True, "state": "delegated", "delegated": True}

            segment = None
            home = False
            preview = actions = ()
            if target_id == HOME_TARGET:
                if self.navigation is None:
                    return 409, {"error": "回起点需要带 GS 场景的导航配置。"}
                segment = self.navigation.plan_home()
                if segment is None:
                    return 409, {"error": "已在起点，或当前位置未知。"}
                preview, actions = segment["preview"], segment["timed"]
                home = True
            elif target_id is not None:
                if self.navigation and target_id in self.navigation.targets:
                    if self.navigation.source == "unknown":
                        return 409, {"error": "小车当前位置未确认。请摆回拍摄时的起点，再重置起点。"}
                    if command_id is None and revision != str(self.navigation.revision):
                        return 409, {"error": "起点已更新，请核对新路线后再出发。"}
                    if self.post and command_id is not None and self.navigation.source != "start":
                        return 409, {"error": "请在网页核对上一段停车位姿后继续实车导航。"}
                    segment = prepared[3] if prepared else self.navigation.plan(target_id)
                    if segment is None:
                        return 409, {"error": "小车已在这个目标的计划停车点。"}
                    preview, actions = segment["preview"], segment["timed"]
                elif target_id == BLUE_CUP_TARGET:
                    preview, actions = self.preview, self.actions
                elif target_id in self.targets:
                    preview, actions = self.targets[target_id]
                else:
                    return 404, {"error": "当前场景没有这个导航目标。"}
                if not preview or self.post and not actions:
                    return 409, {"error": "目标路线尚未就绪，请核对所需的速度标定。"}
            elif intent is not None and not stopping:
                if command_id in self.turn_actions:
                    built = [self.turn_actions[command_id]]
                else:
                    built = self._timed_actions(intent)
                if built is None:
                    return 409, {"error": "缺少转向标定：请提供 --turn-deg-per-sec 或 --left/right-turn-deg-per-sec。"}
                preview = actions = built

            manual = intent is not None and intent["do"] in ("forward", "backward", "turn", "macro")
            self.step_unit = "s" if manual else "cm"
            self.steps = list(preview) if preview else []

            self.motion_epoch += 1
            if self.worker is not None:
                self.last_command_id = command_id
                self.last_target = None
                self.state = "stopping"
                self.cancel.set()
            else:
                self.last_command_id = command_id
                self.last_target = None if stopping else target_id
                self.state = "stopping" if stopping else "running"
                self.error = None
                self.cancel = Event()
                self.worker = Thread(
                    target=self.run,
                    args=(command_id, self.cancel, preview, actions, target_id, segment, home))
                self.worker.start()

            event = f"navigation target {target_id}" if command_id is None else f"voice command {command_id}"
            print(f"{event}: {self.state}", flush=True)
            return 202, {"accepted": True, "state": self.state}

    def _timed_actions(self, intent):
        action = intent["do"]
        level = int(intent.get("level", self.level))
        if action in ("forward", "backward"):
            sign = 1 if action == "forward" else -1
            seconds = float(intent.get("ms", self.map.defaults["ms"])) / 1000.0
            return [(action, sign * level, sign * level, seconds)]
        if action == "turn":
            degrees = float(intent["deg"])
            rate = self.left_rate if degrees > 0 else self.right_rate
            if not rate:
                return None
            return timed_actions(degrees, 0.0, level, 1.0, rate)
        if action == "macro":
            steps = []
            for step in intent["steps"]:
                if step["do"] == "stop":
                    continue
                timed = self._timed_actions(step)
                if timed is None:
                    return None
                steps.extend(timed)
            return steps or None
        return None

    def run(self, command_id, cancel, preview, actions, target_id=None, segment=None, home=False):
        stop_only = command_id == STOP_ID
        error = None
        try:
            if self.post is not None:
                if stop_only:
                    self.post("stop")
                else:
                    execute(actions, self.post, cancel)
            elif not stop_only and not cancel.is_set():
                for name, left, right, amount in preview:
                    unit = "s" if self.step_unit == "s" else ("cm" if name == "forward" else "deg")
                    print(f"[preview] {name}: wheels=({left:+d},{right:+d}), {amount:.2f} {unit}", flush=True)
        except Exception as exc:
            error = str(exc)

        with self.lock:
            self.error = error
            if error is not None:
                self.state = "error"
            elif stop_only or cancel.is_set():
                self.state = "stopped"
            else:
                self.state = "completed" if self.post is not None else "previewed"
            if self.navigation:
                if stop_only or cancel.is_set() or error is not None or segment is None:
                    # The car may have stopped anywhere: never keep planning from a stale pose.
                    self.navigation.edit_pose("unknown")
                elif home:
                    self.navigation.finish_home()
                elif self.state in ("completed", "previewed"):
                    if self.post is None and segment.get("contact_target"):
                        # A preview did not move the real cup or change the map.
                        self.navigation.edit_pose("start")
                    else:self.navigation.finish(target_id, segment)
                elif self.post:
                    self.navigation.edit_pose("unknown")
            self.worker = None
            print(f"motion state: {self.state}" + (f" ({error})" if error is not None else ""), flush=True)

    def close(self):
        with self.lock:
            self.closing = True
            worker = self.worker
            if worker is not None:
                self.cancel.set()
        if worker is not None:
            worker.join()


def handler_for(gateway, scene=None, cloud=None, reconstruction=None, gaussians=None):
    def current_scene():
        with gateway.lock:
            return gateway.scene_assets or (scene, cloud, gaussians)

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def send_headers(self, status, length, content_type):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(length))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True

        def send_body(self, status, body, content_type):
            self.send_headers(status, len(body), content_type)
            self.wfile.write(body)

        def send_json(self, status, payload):
            self.send_body(status, json.dumps(payload).encode("utf-8"), "application/json")

        def send_file(self, path, content_type):
            try:
                source = path.open("rb")
            except OSError:
                self.send_json(404, {"error": "file unavailable"})
                return
            with source:
                self.send_headers(200, path.stat().st_size, content_type)
                try:
                    shutil.copyfileobj(source, self.wfile, length=256 * 1024)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass

        def do_GET(self):
            active, active_cloud, active_gs = current_scene()
            if self.path == "/status":
                self.send_json(200, gateway.status())
            elif self.path in ASSETS:
                filename, content_type = ASSETS[self.path]
                self.send_file(DASHBOARD / filename, content_type)
            elif self.path == "/scene" and active is not None:
                self.send_json(200, active)
            elif self.path == "/scene/cloud.ply" and active_cloud is not None:
                self.send_file(active_cloud, "application/octet-stream")
            elif self.path == "/scene/gaussians.ply" and active_gs is not None:
                self.send_file(active_gs, "application/octet-stream")
            elif (reconstruction is not None and self.path.startswith("/reconstruction")
                  and self.client_address[0] != "127.0.0.1"):
                self.send_json(403, {"error": "重建功能请在本机导航台使用。"})
            elif reconstruction is not None and self.path == "/reconstruction":
                self.send_json(200, reconstruction.status())
            elif reconstruction is not None and self.path.startswith("/reconstruction/"):
                result = reconstruction.cloud_for(self.path)
                if result is None:
                    self.send_json(404, {"error": "reconstruction not found"})
                else:
                    self.send_file(result, "application/octet-stream")
            else:
                self.send_json(404, {"error": "unknown path"})

        def start_reconstruction(self):
            if (self.client_address[0] != "127.0.0.1"
                    or self.headers.get_content_type() != "application/octet-stream"):
                self.send_json(403, {"error": "请在运行后端的电脑上打开本机导航台提交照片。"})
                return
            try:
                total_size = int(self.headers.get("Content-Length", "0"))
                manifest_size = int(self.headers.get("X-Photo-Manifest-Bytes", "0"))
                self.connection.settimeout(15)
                result = reconstruction.start(self.rfile, manifest_size, total_size)
            except UploadError as exc:
                self.send_json(exc.status, {"error": str(exc)})
                return
            except (TimeoutError, ValueError):
                self.send_json(400, {"error": "上传超时或格式无效，请重新选择照片。"})
                return
            except OSError as exc:
                print(f"[reconstruction] {exc}", file=sys.stderr, flush=True)
                self.send_json(500, {"error": "无法保存照片或启动重建，请检查工作目录。"})
                return
            self.send_json(202, result)

        def do_POST(self):
            if self.path.startswith('/setup/'):
                if self.client_address[0]!='127.0.0.1' or self.headers.get('X-Car-Setup')!='1':
                    self.send_json(403,{'error':'请在本机导航台操作实测设置'});return
                if self.path=='/setup/check':
                    try:
                        data=check_car_status(gateway.car_status_url)
                        gateway.report_car_connection('online');payload={'online':True,'car':data}
                    except (OSError,ValueError,HTTPException) as exc:
                        gateway.report_car_connection('offline');payload={'online':False,'error':str(exc)}
                    payload['status']=gateway.status();self.send_json(200,payload);return
                try:
                    size=int(self.headers.get('Content-Length','0'))
                    if not 0<size<=2048:raise ValueError('设置内容无效')
                    self.connection.settimeout(2.)
                    payload=json.loads(self.rfile.read(size))
                    if not isinstance(payload,dict):raise ValueError('设置内容无效')
                except (ValueError,TimeoutError) as exc:
                    self.send_json(400,{'error':str(exc)});return
                if self.path=='/setup/calibration':code,result=gateway.save_calibration(payload)
                elif self.path=='/setup/pulse':code,result=gateway.test_motion(payload)
                else:self.send_json(404,{'error':'unknown setup action'});return
                result['status']=gateway.status();self.send_json(code,result);return
            activation = re.fullmatch(r"/reconstruction/([0-9a-f]{32})/activate", self.path)
            if activation and reconstruction is not None:
                job_id = activation[1]
                if self.client_address[0] != "127.0.0.1" or self.headers.get("X-Car-Scene") != job_id:
                    self.send_json(403, {"error": "请在本机导航台选择已完成的场景。"})
                    return
                try:
                    candidate, job_cloud, job_gs = reconstruction.scene_for(job_id)
                    code, payload = gateway.activate_scene(candidate, job_cloud, job_gs)
                except UploadError as exc:
                    self.send_json(exc.status, {"error": str(exc)})
                    return
                if code == 200:
                    gateway.reconstruction_id=job_id
                    if gateway.runtime_setup is not None:
                        try:gateway.runtime_setup.set_active_scene(job_id)
                        except (OSError,ValueError) as exc:payload['persistence_error']=str(exc)
                    payload.update(scene=current_scene()[0], status=gateway.status())
                self.send_json(code, payload)
                return
            if self.path == "/reconstruction" and reconstruction is not None:
                self.start_reconstruction()
                return
            if self.path == "/stop":
                self.send_json(*gateway.submit(STOP_ID))
                return
            if self.path == "/navigation/reset":
                if self.client_address[0] != "127.0.0.1" or self.headers.get("X-Car-Navigate") != "reset":
                    self.send_json(403, {"error": "请在本机导航台确认起点。"})
                else:
                    self.send_json(*gateway.reset_navigation(self.headers.get("X-Car-Scene")))
                return
            if self.path.startswith("/navigate/"):
                active = current_scene()[0]
                slug = self.path[len("/navigate/"):]
                target_id = slug.replace("-", "_")
                if (self.client_address[0] != "127.0.0.1"
                        or self.headers.get("X-Car-Navigate") != target_id):
                    self.send_json(403, {"error": "请在本机导航台确认出发。"})
                elif not active or not active.get("web_navigation_configured"):
                    self.send_json(409, {"error": "当前场景与后端路线未配对。"})
                else:
                    target = next((item for item in active.get("targets", []) if item["id"] == target_id), None)
                    if target and target.get("unavailable_reason"):
                        self.send_json(409, {"error": target["unavailable_reason"]})
                    else:
                        self.send_json(*gateway.navigate(target_id, self.headers.get("X-Car-Route-Revision"),
                                                        self.headers.get("X-Car-Scene")))
                return
            if self.path != "/voice/command":
                self.send_json(404, {"error": "unknown path"})
                return

            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 1024:
                    raise ValueError("invalid content length")
                self.connection.settimeout(2.0)
                event = json.loads(self.rfile.read(size))
                if not isinstance(event, dict) or type(event.get("command_id")) is not int:
                    raise ValueError("missing integer command_id")
            except (TimeoutError, ValueError):
                self.send_json(400, {"error": "expected JSON with an integer command_id"})
                return
            self.send_json(*gateway.submit(event["command_id"]))

    return Handler


def read_serial_commands(connection, gateway, shutdown):
    partial = b""
    previous_id = None
    label = f"[serial {connection.port}]"
    while not shutdown.is_set():
        try:
            chunk = connection.read(SERIAL_READ_SIZE)
        except OSError as exc:
            print(f"{label} read failed: {exc}. Reconnect the board and restart the gateway.",
                  file=sys.stderr, flush=True)
            return
        if not chunk:
            shutdown.wait(0.02)
            continue
        lines = (partial + chunk).split(b"\n")
        # Keep a bounded suffix across timeouts and discard incomplete lines at shutdown.
        partial = lines.pop()[-SERIAL_READ_SIZE:]
        for line in lines:
            if shutdown.is_set():
                return
            match = SERIAL_VOICE_ID.search(line)
            if match is None:
                continue
            command_id = int(match[1])
            if command_id > 255 or command_id == previous_id:
                continue
            previous_id = command_id
            if command_id == 0:
                continue
            status, result = gateway.submit(command_id)
            outcome = result.get("error", "accepted")
            print(f"{label} ID={command_id}: {outcome} ({status})", flush=True)


def read_car_tasks(url, gateway, shutdown, report_connection=None):
    opener = build_opener(ProxyHandler({}))
    request = Request(url, headers={"X-Car-Control": "1"})
    last_error = None
    connected = False
    while not shutdown.is_set():
        try:
            with opener.open(request, timeout=0.35) as response:
                command_id = None
                if response.status == 200:
                    body = response.read(129)
                    if len(body) > 128:
                        raise ValueError("task response is too large")
                    event = json.loads(body)
                    if not isinstance(event, dict) or type(event.get("command_id")) is not int:
                        raise ValueError("expected an integer command_id")
                    command_id = event["command_id"]
                    if not 1 <= command_id <= 255:
                        raise ValueError("command_id is outside 1..255")
                elif response.status != 204:
                    raise ValueError(f"unexpected HTTP {response.status}")
        except (OSError, ValueError, HTTPException) as exc:
            connected = False
            error = str(exc)
            if error != last_error:
                if report_connection is not None:
                    report_connection("offline")
                print(f"[car poll] {error}", file=sys.stderr, flush=True)
            last_error = error
            shutdown.wait(0.5)
            continue

        if not connected:
            connected = True
            if report_connection is not None:
                report_connection("online")
        if last_error is not None:
            print("[car poll] connection recovered", flush=True)
            last_error = None
        if command_id is not None and not shutdown.is_set():
            status, result = gateway.submit(command_id)
            outcome = result.get("error", "accepted")
            print(f"[car poll] ID={command_id}: {outcome} ({status})", flush=True)
        shutdown.wait(0.1)


def check_car_status(url=CAR_STATUS_URL,opener=None,timeout=.8):
    opener=opener or build_opener(ProxyHandler({}));request=Request(url,method='GET')
    try:
        with opener.open(request,timeout=timeout) as response:
            if response.status!=200:raise ValueError('unexpected car status')
            data=json.loads(response.read(4096))
            if not isinstance(data,dict) or not isinstance(data.get('version'),str):
                raise ValueError('unrecognized car status')
            return data
    except (HTTPError,ValueError) as exc:
        if isinstance(exc,HTTPError) and exc.code!=404:raise
        root=Request(request.type+'://'+request.host+'/',method='GET')
        with opener.open(root,timeout=timeout) as response:
            if response.status!=200 or b'BearPi' not in response.read(4096):
                raise ValueError('unrecognized car control page')
        return {'version':'legacy'}


def read_car_status(url,gateway,shutdown,interval=1.,timeout=.8):
    """Watch reachability with GET only; never consume tasks or arm motors."""
    opener=build_opener(ProxyHandler({}))
    request=Request(url,method="GET")
    last_state=None
    while not shutdown.is_set():
        try:
            check_car_status(url,opener,timeout)
            state="online"
        except (OSError,ValueError,HTTPException):state="offline"
        if state!=last_state:
            gateway.report_car_connection(state)
            print(f"[car status] {state}",flush=True)
            last_state=state
        shutdown.wait(interval)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, help="Blue-cup route JSON (requires --blue-cup-id)")
    parser.add_argument("--scene", type=Path, help="Dashboard scene JSON with geometry and a neighboring PLY")
    parser.add_argument("--navigation-gs", type=Path, help="Aligned GS manifest from align_navigation_gs.py")
    parser.add_argument("--reconstruction-dir", type=Path, default=DASHBOARD.parent / "local_reconstructions",
                        help="Output folder for local photo reconstruction jobs")
    parser.add_argument("--reconstruction-device", choices=("auto", "cpu", "cuda"), default="auto",
                        help="SIFT device (default: prefer available CUDA COLMAP)")
    parser.add_argument("--brush", type=Path, help="Brush CLI executable for optional GS training")
    parser.add_argument("--gs-steps", type=int, default=2500, help="Brush iterations (default: 2500)")
    parser.add_argument("--blue-cup-id", type=int, help="Trained command ID for the configured navigation route")
    parser.add_argument("--left-id", type=int, help="Measured learned ID (5..21) for a short left turn; omitted disables it")
    parser.add_argument("--right-id", type=int, help="Measured learned ID (5..21) for a short right turn; omitted disables it")
    parser.add_argument("--voice-turn-level", type=int, default=15, choices=range(1, 31), metavar="1..30",
                        help="Wheel level for left/right voice pulses, independent of route speed (default: 15)")
    parser.add_argument("--voice-turn-seconds", type=positive_number, default=0.3,
                        help="Duration of each left/right voice pulse; not a calibrated angle (default: 0.3)")
    parser.add_argument("--voice-map", type=Path,
                        help="Voice command map JSON (default: tools/voice_map.json)")
    parser.add_argument("--voice-target", action="append", metavar="ID=TARGET",
                        help="Bind a command ID to a scene target, e.g. 8=figurine (repeatable)")
    parser.add_argument("--listen", default="127.0.0.1", help="LAN address or 0.0.0.0 for a physical voice board")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument('--setup-profile',type=Path,default=Path(__file__).resolve().parents[1]/'local_runtime/setup.json')
    parser.add_argument("--serial-port", help="USB serial port of the voice board, e.g. COM15 (115200 8N1)")
    parser.add_argument("--car-serial-port", help="USB serial port of the car board for --live, e.g. COM4")
    parser.add_argument("--poll-car", nargs="?", const=CAR_TASK_URL, metavar="URL",
                        help=f"Poll the car's task mailbox (default URL: {CAR_TASK_URL})")
    parser.add_argument("--watch-car",nargs="?",const=CAR_STATUS_URL,metavar="URL",
                        help="Read-only Wi-Fi reachability monitoring; never reads voice tasks")
    parser.add_argument("--wheel-level", type=int, choices=range(1, 31), metavar="1..30")
    parser.add_argument("--manual-seconds", type=positive_number, default=0.5,
                        help="Duration of each forward/backward voice command (default: 0.5)")
    parser.add_argument("--forward-cm-per-sec", type=positive_number)
    parser.add_argument("--turn-deg-per-sec", type=positive_number, help="Calibrated turn speed for the base route")
    parser.add_argument("--left-turn-deg-per-sec", type=positive_number, help="Calibrated left-turn speed for multi-leg routes")
    parser.add_argument("--right-turn-deg-per-sec", type=positive_number, help="Calibrated right-turn speed for additional targets")
    mode_options=parser.add_mutually_exclusive_group()
    mode_options.add_argument("--live",dest="live",action="store_true",default=True,
                              help="Physical car mode (default); startup alone does not move or connect the car")
    mode_options.add_argument("--preview",dest="live",action="store_false",
                              help="Explicit software-only preview")
    args = parser.parse_args()
    runtime_setup=RuntimeSetup(args.setup_profile)
    try:saved_setup=runtime_setup.read()
    except (OSError,ValueError) as exc:
        print(f'[setup] {exc}',file=sys.stderr);saved_setup={}
    args.wheel_level=args.wheel_level or saved_setup.get('wheel_level',20)
    if args.wheel_level==saved_setup.get('wheel_level'):
        args.forward_cm_per_sec=args.forward_cm_per_sec or saved_setup.get('forward_cm_per_sec')
        args.left_turn_deg_per_sec=args.left_turn_deg_per_sec or args.turn_deg_per_sec or saved_setup.get('left_deg_per_sec')
        args.right_turn_deg_per_sec=args.right_turn_deg_per_sec or args.turn_deg_per_sec or saved_setup.get('right_deg_per_sec')
    try:
        validate_command_ids(args.blue_cup_id, args.left_id, args.right_id)
    except ValueError as exc:
        parser.error(str(exc))
    if not 1 <= args.gs_steps <= 30000:
        parser.error("--gs-steps must be between 1 and 30000")
    brush = args.brush
    if brush is None:
        executable = shutil.which("brush_app") or shutil.which("brush")
        brush = Path(executable) if executable else None
    if brush is not None:
        brush = brush.resolve()
        if not brush.is_file():
            parser.error("--brush must point to an existing executable")

    plan = args.plan
    if args.navigation_gs is not None and plan is None:
        plan = args.scene or DEMO_SCENE
    if args.blue_cup_id is not None and plan is None:
        if args.scene is None:
            parser.error("--blue-cup-id requires --plan or explicit --scene")
        plan = args.scene
    if args.blue_cup_id is not None and (
        not 1 <= args.blue_cup_id <= 255 or args.blue_cup_id in (FORWARD_ID, BACKWARD_ID, STOP_ID)
    ):
        parser.error("Provide a valid blue-cup command ID distinct from 22, 23 and 24")

    try:
        voice_map = VoiceMap(args.voice_map or (DEFAULT_MAP if DEFAULT_MAP.exists() else None))
    except VoiceMapError as exc:
        parser.error(str(exc))
    for spec in args.voice_target or []:
        key, _, target = spec.partition("=")
        try:
            command_id = int(key)
        except ValueError:
            parser.error(f"--voice-target needs ID=TARGET, got {spec!r}")
        if not 1 <= command_id <= 255 or not target.strip():
            parser.error(f"--voice-target needs a command ID 1..255 and a target, got {spec!r}")
        voice_map.commands[command_id] = {"do": "target", "target": target.strip()}
    if args.blue_cup_id is not None:
        voice_map.commands[args.blue_cup_id] = {"do": "target", "target": BLUE_CUP_TARGET}
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.poll_car and args.serial_port:
        parser.error("Choose one physical input: --poll-car or --serial-port")
    if args.car_serial_port and not args.live:
        parser.error("--car-serial-port requires --live")
    if args.car_serial_port and args.serial_port and args.car_serial_port.upper() == args.serial_port.upper():
        parser.error("Use distinct USB ports for the car and the voice board")
    if args.poll_car:
        try:
            request = Request(args.poll_car)
            if request.type not in ("http", "https") or not request.host:
                raise ValueError("expected an HTTP URL with a host")
        except ValueError as exc:
            parser.error(f"Invalid --poll-car URL: {exc}")
    if args.watch_car:
        try:
            status_request=Request(args.watch_car)
            if status_request.type not in ("http","https") or not status_request.host:
                raise ValueError("--watch-car requires an HTTP URL")
        except ValueError as exc:parser.error(str(exc))
    turn = distance = 0.0
    actions = None
    if plan is not None:
        try:
            turn, distance = load_route(plan)
        except (OSError, KeyError, TypeError, ValueError) as exc:
            parser.error(str(exc))

        calibrated = (not turn or args.turn_deg_per_sec is not None) and (
            not distance or args.forward_cm_per_sec is not None
        )
        if args.live and not calibrated:
            parser.error("--live requires measured speeds for the route actions")
        if calibrated:
            actions = timed_actions(turn, distance, args.wheel_level, args.forward_cm_per_sec, args.turn_deg_per_sec)
            if any(not math.isfinite(action[3]) for action in actions):
                parser.error("The measured speeds imply an invalid motion duration")

    scene_path = args.scene or DEMO_SCENE
    gaussians = None
    try:
        scene, cloud = load_dashboard_scene(scene_path)
        if args.navigation_gs is not None:
            gs_scene, gaussians = load_navigation_gs(args.navigation_gs, scene_path)
            scene.update(gs_scene)
    except (OSError, KeyError, TypeError, ValueError, OverflowError) as exc:
        parser.error(f"Could not load dashboard scene: {exc}")
    same_route = plan is not None and plan.resolve() == scene_path.resolve()
    cup_id = args.blue_cup_id
    if cup_id is None:
        cup_id = next((cid for cid, spec in sorted(voice_map.commands.items())
                       if spec["do"] == "target" and spec["target"] == BLUE_CUP_TARGET), None)
    voice_targets = any(spec["do"] == "target" for spec in voice_map.commands.values())
    scene["voice_navigation_configured"] = voice_targets and same_route
    scene["web_navigation_configured"] = gaussians is not None and same_route
    scene["targets"] = scene_targets(scene)
    target_plans = {}
    for item in scene["targets"]:
        if item.get("unavailable_reason"):
            item.update(live_ready=False, web_ready=False)
            continue
        if item["id"] == BLUE_CUP_TARGET:
            item.update(live_ready=bool(actions), web_ready=scene["web_navigation_configured"])
            continue
        angle, length = item["turn_deg"], item["distance_cm"]
        turn_rate = args.right_turn_deg_per_sec if angle < 0 else args.turn_deg_per_sec
        timed = None
        if args.forward_cm_per_sec and (not angle or turn_rate):
            timed = timed_actions(angle, length, args.wheel_level, args.forward_cm_per_sec, turn_rate)
            if any(not math.isfinite(action[3]) for action in timed):
                parser.error("The measured speeds imply an invalid motion duration")
        item.update(live_ready=bool(timed), web_ready=scene["web_navigation_configured"])
        target_plans[item["id"]] = (route_actions(angle, length, args.wheel_level), timed)

    with ExitStack() as stack:
        post = car_poster() if args.live else None
        if args.car_serial_port:
            try:
                import serial
                car = serial.Serial(port=None, baudrate=SERIAL_BAUD_RATE, timeout=0, write_timeout=0.2)
                car.dtr = car.rts = False
                car.port = args.car_serial_port
                stack.callback(car.close)
                car.open()
                post = usb_car_poster(car)
            except (ImportError, OSError, ValueError) as exc:
                parser.error(f"Could not initialize the car on {args.car_serial_port}: {exc}")
        navigation = None
        scale = scene["cm_per_scene_unit"]
        if scene["web_navigation_configured"] and type(scale) in (float, int) and math.isfinite(scale) and scale > 0:
            left = args.left_turn_deg_per_sec or (args.turn_deg_per_sec if turn >= 0 else None)
            right = args.right_turn_deg_per_sec or (args.turn_deg_per_sec if turn < 0 else None)
            navigation = SceneNavigation(scene, args.wheel_level, args.forward_cm_per_sec, left, right)
        gateway = VoiceGateway(cup_id, turn, distance, args.wheel_level, actions,
                               post, args.manual_seconds, target_plans, navigation,
                               left_id=args.left_id, right_id=args.right_id,
                             turn_level=args.voice_turn_level, turn_seconds=args.voice_turn_seconds,
                             voice_map=voice_map,
                               turn_rate=args.turn_deg_per_sec,
                               left_rate=args.left_turn_deg_per_sec,
                               right_rate=args.right_turn_deg_per_sec)
        gateway.navigation_rates = (args.forward_cm_per_sec,
                                    args.left_turn_deg_per_sec or args.turn_deg_per_sec,
                                    args.right_turn_deg_per_sec or args.turn_deg_per_sec)
        gateway.runtime_setup=runtime_setup;gateway.calibration_profile=saved_setup
        gateway.calibration_level=args.wheel_level
        gateway.car_status_url=args.watch_car or CAR_STATUS_URL
        if args.car_serial_port:
            gateway.report_car_connection("usb")
        elif args.poll_car:
            gateway.report_car_connection("connecting")
        elif args.live and args.watch_car:
            gateway.report_car_connection("connecting")
        elif args.live:
            gateway.report_car_connection("disconnected")
        reconstruction = ReconstructionJobs(args.reconstruction_dir.resolve(), args.reconstruction_device,
                                           brush, args.gs_steps)
        if saved_setup.get('active_scene_id') and not args.plan and not args.navigation_gs:
            try:
                candidate,job_cloud,job_gs=reconstruction.scene_for(saved_setup['active_scene_id'])
                code,_=gateway.activate_scene(candidate,job_cloud,job_gs)
                if code==200:gateway.reconstruction_id=saved_setup['active_scene_id']
            except (OSError,ValueError,UploadError) as exc:print(f'[setup] scene restore: {exc}',file=sys.stderr)
        stack.callback(reconstruction.close)
        server = stack.enter_context(ThreadingHTTPServer(
            (args.listen, args.port), handler_for(gateway, scene, cloud, reconstruction, gaussians),
        ))
        shutdown = Event()
        reader = None
        status_reader=None
        if args.serial_port:
            try:
                import serial
            except ImportError:
                parser.error("--serial-port requires pyserial. Install the project's requirements.txt.")
            try:
                # Read only buffered bytes. CH340 on Windows can fail an overlapped
                # timed read that asks for more bytes than are currently available.
                connection = stack.enter_context(serial.Serial(args.serial_port, SERIAL_BAUD_RATE, timeout=0))
                connection.reset_input_buffer()
            except (OSError, ValueError) as exc:
                parser.error(f"Could not open {args.serial_port}: {exc}")
            reader = Thread(target=read_serial_commands, args=(connection, gateway, shutdown))
            reader.start()
            print(f"[serial {args.serial_port}] listening at {SERIAL_BAUD_RATE} 8N1", flush=True)
        elif args.poll_car:
            reader = Thread(target=read_car_tasks,
                            args=(args.poll_car, gateway, shutdown,
                                  None if args.car_serial_port else gateway.report_car_connection))
            reader.start()
            print(f"[car poll] reading {args.poll_car}", flush=True)
        if args.live and args.watch_car and not args.poll_car and not args.car_serial_port:
            status_reader=Thread(target=read_car_status,args=(args.watch_car,gateway,shutdown))
            status_reader.start()
        mode = "live" if args.live else "preview"
        cup_info = f", blue-cup ID {args.blue_cup_id}" if args.blue_cup_id is not None else ""
        print(f"BearPi gateway listening on http://{args.listen}:{args.port} ({mode}{cup_info})", flush=True)
        for label, command_id in (("left", args.left_id), ("right", args.right_id)):
            mapping = gateway.manual_actions.get(command_id)
            info = f"ID={command_id}, wheels=({mapping[1]:+d},{mapping[2]:+d}), {mapping[3]:.3f}s" if mapping else "disabled (ID not configured)"
            print(f"[voice turn] {label}: {info}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            shutdown.set()
            if reader is not None:
                reader.join()
            if status_reader is not None:status_reader.join()
            gateway.close()


if __name__ == "__main__":
    main()
