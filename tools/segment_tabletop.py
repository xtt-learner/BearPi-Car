"""Detect named objects and export one mask per instance from a local image."""

import argparse
import json
from pathlib import Path
from functools import lru_cache

DETECTOR = "IDEA-Research/grounding-dino-tiny"
SEGMENTER = "facebook/sam2.1-hiera-tiny"
COLORS = [(40, 170, 255), (255, 95, 105), (60, 200, 120), (240, 170, 45)]


class TabletopPredictor:
    """Load DINO and SAM once and reuse them across registered photographs."""

    def __init__(self, device="auto", local_files_only=True):
        import torch
        from transformers import (AutoModelForZeroShotObjectDetection, AutoProcessor,
                                  Sam2Model, Sam2Processor)
        self.device = "cuda" if device == "auto" and torch.cuda.is_available() else device
        if self.device == "auto":
            self.device = "cpu"
        if self.device not in ("cpu", "cuda"):
            raise ValueError("Device must be auto, cpu or cuda")
        if self.device == "cuda" and not torch.cuda.is_available():
            raise RuntimeError("CUDA is unavailable in this PyTorch environment")
        options = {"local_files_only": local_files_only}
        detector_source, segmenter_source = DETECTOR, SEGMENTER
        if local_files_only:
            from huggingface_hub import snapshot_download
            # Some Transformers processor discovery paths still issue HEAD
            # requests for repo IDs despite local_files_only. Resolve the cache
            # first and pass filesystem paths through every loader instead.
            # A missing snapshot fails immediately, without network retries.
            detector_source = snapshot_download(DETECTOR, local_files_only=True)
            segmenter_source = snapshot_download(SEGMENTER, local_files_only=True)
        self.model_sources = {"detector": str(detector_source), "segmenter": str(segmenter_source)}
        self.detector_processor = AutoProcessor.from_pretrained(detector_source, **options)
        self.detector = AutoModelForZeroShotObjectDetection.from_pretrained(
            detector_source, use_safetensors=True, disable_custom_kernels=True, **options
        ).to(self.device).eval()
        self.mask_processor = Sam2Processor.from_pretrained(segmenter_source, **options)
        self.segmenter = Sam2Model.from_pretrained(
            segmenter_source, use_safetensors=True, **options).to(self.device).eval()

    def segment(self, image, prompt, box_threshold=0.4, text_threshold=0.3):
        import torch
        processor = self.detector_processor
        inputs = processor(images=image, text=prompt, return_tensors="pt").to(self.device)
        with torch.inference_mode():
            predictions = self.detector(**inputs)
            detections = processor.post_process_grounded_object_detection(
                predictions, inputs.input_ids, threshold=box_threshold,
                text_threshold=text_threshold, target_sizes=[(image.height, image.width)])[0]
        boxes = detections["boxes"].cpu().tolist()
        if not boxes:
            return []
        labels, scores = detections["text_labels"], detections["scores"].cpu().tolist()
        inputs = self.mask_processor(images=image, input_boxes=[boxes], return_tensors="pt").to(self.device)
        with torch.inference_mode():
            outputs = self.segmenter(**inputs, multimask_output=False)
            masks = self.mask_processor.post_process_masks(
                outputs.pred_masks.cpu(), inputs["original_sizes"].cpu())[0][:, 0]
        return list(zip(labels, scores, boxes, masks.numpy(), strict=True))


@lru_cache(maxsize=2)
def get_predictor(device="auto", local_files_only=True):
    return TabletopPredictor(device, local_files_only)


def segment(image, prompt, device, box_threshold, text_threshold):
    # Keep the original single-image CLI/API's explicit download behavior.
    return get_predictor(device, local_files_only=False).segment(
        image, prompt, box_threshold, text_threshold)


def write_results(output_dir, image, image_name, prompt, device, detections, inference_passes=None):
    from PIL import Image, ImageDraw

    output_dir.mkdir(parents=True, exist_ok=False)
    preview = image.copy()
    instances = []
    for instance_id, (label, score, box, mask) in enumerate(detections, start=1):
        mask_image = Image.fromarray(mask).convert("L")
        mask_name = f"mask_{instance_id:03d}.png"
        mask_image.save(output_dir / mask_name)
        color = COLORS[(instance_id - 1) % len(COLORS)]
        fill = Image.new("RGB", image.size, color)
        preview.paste(fill, mask=mask_image.point(lambda pixel: pixel * 2 // 5))
        instances.append({
            "instance_id": instance_id,
            "label": label,
            "detection_score": score,
            "bbox_xyxy": box,
            "mask": mask_name,
        })

    drawing = ImageDraw.Draw(preview)
    for instance in instances:
        instance_id = instance["instance_id"]
        box = instance["bbox_xyxy"]
        color = COLORS[(instance_id - 1) % len(COLORS)]
        drawing.rectangle(box, outline=color, width=3)
        drawing.text(
            (max(0, box[0]), max(0, box[1] - 14)),
            f"{instance_id}: {instance['label']}",
            fill=color,
            stroke_width=1,
            stroke_fill="black",
        )

    preview.save(output_dir / "overlay.jpg", quality=92)
    metadata = {
        "image": image_name,
        "width": image.width,
        "height": image.height,
        "pixel_coordinates": "Input image pixels, origin at top left",
        "prompt": prompt,
        "device": device,
        "detector": DETECTOR,
        "segmenter": SEGMENTER,
        "instances": instances,
    }
    if inference_passes is not None:
        metadata["inference_passes"] = inference_passes
    (output_dir / "results.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path, help="Local JPEG or PNG image")
    parser.add_argument(
        "--prompt", default="blue cup. red box.", help="English object phrases separated by periods"
    )
    parser.add_argument(
        "--output-dir", type=Path, required=True, help="New directory for masks, overlay, and JSON"
    )
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument("--box-threshold", type=float, default=0.4)
    parser.add_argument("--text-threshold", type=float, default=0.3)
    args = parser.parse_args()

    if not args.image.is_file():
        parser.error(f"Image not found: {args.image}")
    if args.output_dir.exists():
        parser.error(f"Output directory already exists: {args.output_dir}")
    prompt = ". ".join(part.strip() for part in args.prompt.lower().split(".") if part.strip())
    if not prompt:
        parser.error("Provide at least one object phrase in --prompt")
    if not (0 <= args.box_threshold <= 1 and 0 <= args.text_threshold <= 1):
        parser.error("Thresholds must be between 0 and 1")
    prompt += "."

    from PIL import Image, ImageOps

    with Image.open(args.image) as source:
        image = ImageOps.exif_transpose(source).convert("RGB")
    detections = segment(image, prompt, args.device, args.box_threshold, args.text_threshold)
    write_results(args.output_dir, image, args.image.name, prompt, args.device, detections)
    print(f"Saved {len(detections)} instance(s) to {args.output_dir.resolve()}")


if __name__ == "__main__":
    main()
