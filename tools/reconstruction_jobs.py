"""Stage browser uploads and manage one local PyCOLMAP worker at a time."""

import json
import math
from pathlib import Path
import re
from shutil import rmtree
import subprocess
import sys
from threading import Lock
from uuid import uuid4

from reconstruct_scene import STAGES
from target_catalogue import complete_target_catalogue


MAX_PHOTOS = 40
MAX_PHOTO_BYTES = 20 * 1024 * 1024
MAX_UPLOAD_BYTES = 160 * 1024 * 1024
MAX_MANIFEST_BYTES = 16 * 1024
PHOTO_SUFFIXES = {".jpg": "jpeg", ".jpeg": "jpeg", ".png": "png"}
CLOUD_PATH = re.compile(r"/reconstruction/([0-9a-f]{32})/(scene|gaussians)\.ply\Z")
WORKER = Path(__file__).with_name("reconstruct_scene.py")


class UploadError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def stage_photos(workspace, stream, manifest_size, total_size):
    if not 0 < manifest_size <= MAX_MANIFEST_BYTES or total_size <= manifest_size:
        raise UploadError(400, "照片上传信息不完整。")
    if total_size - manifest_size > MAX_UPLOAD_BYTES:
        raise UploadError(413, "照片总大小超过 160 MB。")
    try:
        manifest = json.loads(stream.read(manifest_size))
        photos = manifest["photos"]
        if not isinstance(photos, list) or not 2 <= len(photos) <= MAX_PHOTOS:
            raise ValueError("请选择 2–40 张照片。")
        name = manifest["name"]
        auto_targets = manifest.get("auto_targets", True)
        if type(auto_targets) is not bool:
            raise ValueError("自动标注选项无效。")
        options = {"marker_size_cm": manifest.get("marker_size_cm", 5.0),
                   "car_width_cm": manifest.get("car_width_cm", 12.2),
                   "car_length_cm": manifest.get("car_length_cm", manifest.get("car_width_cm",12.2))}
        for key, value in options.items():
            if type(value) not in (int, float) or not math.isfinite(value) or not 1 <= value <= 50:
                raise ValueError("定位码尺寸和小车宽度必须是 1–50 cm 的有限数值。")
        options["car_shape"] = manifest.get("car_shape", "circle")
        if options["car_shape"] not in ("circle", "rectangle"):
            raise ValueError("车身形状必须是圆形或矩形。")
        options["table_support_mode"] = manifest.get("table_support_mode","observed_only")
        if options["table_support_mode"] not in ("observed_only","flat_tabletop"):
            raise ValueError("桌面模式无效。")
        options["cup_action"]=manifest.get("cup_action","approach")
        if options["cup_action"] not in ("approach","contact"):raise ValueError("杯子任务无效。")
        if not isinstance(name, str) or not name.strip() or len(name) > 120:
            raise ValueError("文件夹名称无效。")
        entries = []
        for photo in photos:
            original = photo["name"]
            if not isinstance(original, str) or not original or len(original) > 240:
                raise ValueError("有照片的文件名无效或过长。")
            suffix = Path(original).suffix.lower()
            size = photo["size"]
            if suffix not in PHOTO_SUFFIXES or type(size) is not int or size < 8:
                raise ValueError("请选择有效的 JPG 或 PNG 照片。")
            if size > MAX_PHOTO_BYTES:
                raise UploadError(413, "单张照片大小超过 20 MB。")
            entries.append((original, suffix, size))
        if sum(size for _, _, size in entries) != total_size - manifest_size:
            raise ValueError("照片大小与上传信息不一致。")
    except (KeyError, TypeError, ValueError) as exc:
        message = str(exc) if type(exc) is ValueError else "照片上传信息无效。"
        raise UploadError(400, message) from exc

    image_dir = workspace / "images"
    image_dir.mkdir()
    filenames = {}
    for index, (original, suffix, size) in enumerate(entries, 1):
        header = stream.read(8)
        is_jpeg = PHOTO_SUFFIXES[suffix] == "jpeg" and header.startswith(b"\xff\xd8\xff")
        is_png = PHOTO_SUFFIXES[suffix] == "png" and header == b"\x89PNG\r\n\x1a\n"
        if not (is_jpeg or is_png):
            raise UploadError(400, "有照片的内容与 JPG 或 PNG 扩展名不符。")
        filename = f"{index:03d}{suffix}"
        filenames[filename] = original
        with (image_dir / filename).open("wb") as photo:
            photo.write(header)
            remaining = size - len(header)
            while remaining:
                chunk = stream.read(min(remaining, 256 * 1024))
                if not chunk:
                    raise UploadError(400, "照片上传中断，请重试。")
                photo.write(chunk)
                remaining -= len(chunk)
    (workspace / "inputs.json").write_text(
        json.dumps({"name": name.strip(), "images": filenames, "auto_targets": auto_targets, **options},
                   ensure_ascii=False), encoding="utf-8",
    )
    train_gs = manifest.get("train_gs", False)
    if type(train_gs) is not bool:
        raise UploadError(400, "GS 训练选项无效。")
    return name.strip(), len(entries), train_gs


class ReconstructionJobs:
    def __init__(self, root, device, brush=None, gs_steps=3000):
        self.root = root
        self.device = device
        self.brush = brush
        self.gs_steps = gs_steps
        self.lock = Lock()
        self.job = None
        self.workspace = None
        self.process = None
        self.closed = False
        self._restore_completed()

    def _restore_completed(self):
        """Keep the user's last finished upload visible after a backend restart."""
        results = sorted(self.root.glob("*/result.json"), key=lambda p: p.stat().st_mtime, reverse=True)
        for record in results:
            workspace = record.parent
            if not re.fullmatch(r"[0-9a-f]{32}", workspace.name):
                continue
            try:
                result = json.loads(record.read_text(encoding="utf-8"))
                inputs = json.loads((workspace / "inputs.json").read_text(encoding="utf-8"))
                if not result.get("points") or not (workspace / "scene.ply").is_file():
                    continue
                self.workspace = workspace
                self.job = dict(result, id=workspace.name, name=inputs["name"], photos=len(inputs["images"]),
                                state="completed", cloud_url=f"/reconstruction/{workspace.name}/scene.ply")
                self._attach_semantics(result)
                return
            except (OSError, ValueError, KeyError, TypeError):
                continue

    def _attach_semantics(self, result):
        if result.get("gs_ready"):
            self.job["gs_url"] = f"/reconstruction/{self.job['id']}/gaussians.ply"
        metadata = self.workspace / "semantic_scene.json"
        if metadata.is_file():
            try:
                semantic = json.loads(metadata.read_text(encoding="utf-8"))
                semantic["targets"] = complete_target_catalogue(semantic)
                semantic.pop("navigation_grid", None)
                semantic.update(cloud_url=self.job["cloud_url"], point_cloud_url=self.job["cloud_url"])
                if self.job.get("gs_url"):
                    semantic.update(gs_url=self.job["gs_url"], gs_camera=result.get("gs_camera"))
                self.job["semantic_scene"] = semantic
            except (OSError, ValueError, TypeError, AttributeError):
                self.job["semantics_error"] = "自动标注结果无法读取，请检查任务日志。"

    def start(self, stream, manifest_size, total_size):
        with self.lock:
            current = self._status()
            if self.closed or current["state"] in ("uploading", "running"):
                raise UploadError(409, "已有重建任务正在运行，请等待完成。")
            job_id = uuid4().hex
            workspace = self.root / job_id
            workspace.mkdir(parents=True)
            self.workspace = workspace
            self.job = {"id": job_id, "state": "uploading"}

        try:
            name, photo_count, train_gs = stage_photos(workspace, stream, manifest_size, total_size)
            command = [sys.executable, "-B", str(WORKER), str(workspace), "--device", self.device]
            settings = json.loads((workspace / "inputs.json").read_text(encoding="utf-8"))
            if settings["auto_targets"]:
                command += ["--auto-targets", "--marker-size-cm", str(settings["marker_size_cm"]),
                            "--car-width-cm", str(settings["car_width_cm"]),
                            "--car-length-cm", str(settings["car_length_cm"]),
                            "--car-shape", settings["car_shape"],
                            "--table-support-mode", settings["table_support_mode"],
                            "--cup-action",settings["cup_action"]]
            if train_gs:
                if self.brush is None:
                    raise UploadError(503, "后端未配置 Brush，请用 --brush 指定训练程序。")
                command += ["--brush", str(self.brush), "--gs-steps", str(self.gs_steps)]
            with self.lock:
                if self.closed:
                    raise UploadError(503, "服务正在关闭。")
                with (workspace / "reconstruction.log").open("wb") as log:
                    self.process = subprocess.Popen(
                        command, stdout=log, stderr=subprocess.STDOUT,
                    )
                self.job.update(state="running", name=name, photos=photo_count)
                return self._status()
        except (UploadError, OSError) as exc:
            with self.lock:
                self.job.update(state="failed", error=str(exc))
            # No worker has used the staged files yet.
            if workspace.resolve().parent == self.root.resolve():
                rmtree(workspace, ignore_errors=True)
            raise

    def status(self):
        with self.lock:
            return dict(self._status(), gs_available=self.brush is not None)

    def _status(self):
        if self.job is None:
            return {"state": "idle"}
        if self.job["state"] != "running":
            return self.job.copy()
        exit_code = self.process.poll()
        if exit_code is None:
            stage = next((item for item in reversed(STAGES) if (self.workspace / item).exists()), "starting")
            backend_file = self.workspace / "sift_backend"
            backend = backend_file.read_text(encoding="ascii") if stage != "starting" else None
            return dict(self.job, stage=stage, sift_backend=backend)

        self.process = None
        try:
            result = json.loads((self.workspace / "result.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            result = {}
        if exit_code == 0 and result.get("points") and (self.workspace / "scene.ply").is_file():
            self.job.update(
                result, state="completed",
                cloud_url=f"/reconstruction/{self.job['id']}/scene.ply",
            )
            self._attach_semantics(result)
        else:
            self.job.update(state="failed", error=result.get("error", "重建进程失败，请查看 reconstruction.log。"))
        return self.job.copy()

    def cloud_for(self, path):
        match = CLOUD_PATH.fullmatch(path)
        if match:
            workspace = self.root / match[1]
            cloud = workspace / (match[2] + ".ply")
            if (workspace / "result.json").is_file() and cloud.is_file():
                return cloud
        return None

    def scene_for(self, job_id):
        """Load only a completed, locally generated job; no user-supplied file paths."""
        if not re.fullmatch(r"[0-9a-f]{32}", job_id):
            raise UploadError(404, "重建任务不存在。")
        workspace = self.root / job_id
        with self.lock:
            current = self._status()
            if current.get("id") == job_id and current["state"] != "completed":
                raise UploadError(409, "请等待自动标注和重建完成。")
            try:
                result = json.loads((workspace / "result.json").read_text(encoding="utf-8"))
                semantic = json.loads((workspace / "semantic_scene.json").read_text(encoding="utf-8"))
            except (OSError, ValueError) as exc:
                raise UploadError(404, "此任务尚无自动标注场景。") from exc
            if not result.get("points") or not (workspace / "scene.ply").is_file():
                raise UploadError(409, "场景重建尚未完成。")
            semantic.update(cloud_url=f"/reconstruction/{job_id}/scene.ply",
                            point_cloud_url=f"/reconstruction/{job_id}/scene.ply", job_id=job_id)
            semantic["targets"] = complete_target_catalogue(semantic)
            gs = workspace / "gaussians.ply"
            if result.get("gs_ready") and gs.is_file():
                semantic.update(gs_url=f"/reconstruction/{job_id}/gaussians.ply", gs_camera=result["gs_camera"])
            return semantic, workspace / "scene.ply", gs if result.get("gs_ready") and gs.is_file() else None

    def close(self):
        with self.lock:
            self.closed = True
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
