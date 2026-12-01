# Gradient and OCR masks for label placement

Integrate a configurable choice between gradient and OCR exclusion masks into the
existing label-placement pipeline on the main project PC. Keep segmentation,
label dimensions, EDT weights, candidate search, orientation selection, coordinate
conversion and robot control shared between the two branches. **Do not add depth
inputs, plane fitting, smoothness checks or depth-based rejection.** Do not copy
the experimental placement script wholesale; it contains those unrelated features.

## Choose the mask source

Provide these settings:

- `mask_source`: `gradient`, `ocr`, or `hybrid`.
- `gradient_edt_switch_px`: the user-selected cutoff for hybrid mode. No cutoff has
  been chosen yet; do not invent one. Keep gradient mode as the initial deployment
  setting, and require a numeric cutoff before enabling hybrid mode.
- OCR score threshold: **0.10**, using a strict greater-than comparison.
- OCR dilation radius: **2 pixels**, a 5 x 5 square kernel.

For each segmented item, first compute the original blended gradient EDT:

```python
# M: boolean item mask. crop_bgr: matching uint8 BGR item crop.
gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
dx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
dy = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3)
magnitude = cv2.convertScaleAbs(cv2.magnitude(dx, dy))
gradient_blocked = (magnitude > 100) & M
B = edt(M)
G = 0.2 * B + 0.8 * edt(M & ~gradient_blocked)
gradient_max = float(G.max())
```

`edt` means Euclidean distance transform. Include background padding around the
item crop and treat pixels outside it as zero. Reject an empty item mask through
the existing failure path before computing a maximum.

The proposed switching heuristic is:

```python
if mask_source == "gradient":
    use_gradient = True
elif mask_source == "ocr":
    use_gradient = False
else:  # hybrid; cutoff must be configured
    use_gradient = gradient_max >= gradient_edt_switch_px

if use_gradient:
    blocked = gradient_blocked
    placement_edt = G  # reuse the already computed map
else:
    blocked, raw_scores = ocr_text_mask(detector, crop_bgr, M)
    placement_edt = 0.2 * B + 0.8 * edt(M & ~blocked)
```

Higher gradient maxima select gradients; lower maxima select OCR. This is a
configurable heuristic, not an established accuracy classifier. The cutoff must
use the **blended gradient maximum**, matching the gradient column in
`gradient_edt_maximum_analysis/all_items.csv`. It is not a threshold on raw Sobel
magnitude, pure non-edge EDT, OCR EDT, or a sum over the label footprint.

The 0.2/0.8 formula above preserves the original production EDT blend in both
branches: only the exclusion mask changes. The offline OCR experiments used a
pure text-free EDT; do not silently port that additional scoring change here.
Keep the existing production label size and overlap tolerance; do not add label
inflation, mask erosion, centre translation or a new candidate-ranking policy.

## Install the tested text detector

Use **PP-OCRv5 server detection**, filename `ch_PP-OCRv5_det_server.onnx`, with
**RapidOCR 3.10.0** and **ONNX Runtime 1.23.2**. Run detection only: no recognition
model, character decoding, orientation classifier, EasyOCR, CRAFT or PyTorch is
needed. The `CH` setting below selects the tested detection checkpoint; it does
not require Chinese text or enable Chinese recognition.

Install into the existing perception environment/container, retaining compatible
NumPy, SciPy and OpenCV versions:

```bash
python -m pip install rapidocr==3.10.0 onnxruntime==1.23.2
```

Download the exact tested checkpoint before the system must operate offline:

```bash
mkdir -p models
curl -fL 'https://www.modelscope.cn/models/RapidAI/RapidOCR/resolve/v3.10.0/onnx/PP-OCRv5/det/ch_PP-OCRv5_det_server.onnx' -o models/ch_PP-OCRv5_det_server.onnx
```

Verify its SHA-256:

```text
0f8846b1d4bba223a2a2f9d9b44022fbc22cc019051a602b41a7fda9667e4cad
```

This is the approximately 85 MiB checkpoint already used in the experiments.
It can also be copied from this workspace's
`ocr_detector_comparison/models/ch_PP-OCRv5_det_server.onnx`. The tested CPU
configuration uses four inference threads. The new snapshot took about 1.8–3.2
seconds per crop on the local test CPU; benchmark on the main PC rather than
assuming GPU acceleration or real-time latency from this configuration.

## Generate the OCR exclusion mask

Initialize the detector once when the perception process starts, not per item.
Use an unannotated RGB camera frame converted to BGR, with the same item crop and
mask coordinate system used by the gradient branch. Do not black out the crop's
background before inference; clip the resulting mask to the segmented item.

```python
from pathlib import Path
import cv2
import numpy as np
from rapidocr import RapidOCR, OCRVersion, ModelType, EngineType, LangDet

def load_detector(model_path):
    model_path = Path(model_path).resolve()
    if not model_path.is_file():
        raise FileNotFoundError(model_path)
    engine = RapidOCR(params={
        "Global.use_cls": False,
        "Global.use_rec": False,
        "Global.log_level": "error",
        "Det.model_path": str(model_path),
        "Det.ocr_version": OCRVersion.PPOCRV5,
        "Det.model_type": ModelType.SERVER,
        "Det.lang_type": LangDet.CH,
        "Det.engine_type": EngineType.ONNXRUNTIME,
        "EngineConfig.onnxruntime.intra_op_num_threads": 4,
        "EngineConfig.onnxruntime.inter_op_num_threads": 1,
    })
    return engine._load_det_model()

def ocr_text_mask(detector, crop_bgr, item_mask):
    tensor = detector.get_preprocess()(crop_bgr)
    if tensor is None:
        raise ValueError("OCR preprocessing failed")
    predictions = np.asarray(detector.session(tensor))
    if predictions.ndim != 4 or predictions.shape[:2] != (1, 1):
        raise ValueError(f"Unexpected detector output: {predictions.shape}")
    scores = cv2.resize(predictions[0, 0],
                        (crop_bgr.shape[1], crop_bgr.shape[0]),
                        interpolation=cv2.INTER_LINEAR)
    if scores.shape != item_mask.shape or not np.isfinite(scores).all():
        raise ValueError("Invalid or misaligned OCR scores")
    text = (scores > 0.10).astype(np.uint8)
    text = cv2.dilate(text, np.ones((5, 5), np.uint8))
    return (text > 0) & (item_mask > 0), scores
```

This uses RapidOCR private detector interfaces tested with the pinned version.
**Do not use the normal returned bounding boxes to build the mask.** The code
above runs the network and bypasses the DB polygon/box postprocessor, including
its 0.30 bitmap threshold and region expansion. Those expanded regions caused
nearly an entire packet to be excluded in the previous implementation.

Scores are resized back to crop resolution **before** thresholding and dilation.
Return a boolean mask with `True = excluded`, clipped to the item. Keep the raw
float scores for diagnostics; they are text-region scores, not recognized text
or calibrated probabilities. A failed inference is not an empty/text-free mask:
log the failure and use the existing gradient branch as an explicit fallback.

## Connect to the existing placement search

Pass `placement_edt` into the existing peak/ANMS and greedy orientation code.
If footprint orientation is already chosen by summing EDT pixels, sum this same
selected map for both orientations. Keep containment against the original item
mask, not an accidentally eroded or expanded mask.

If an existing function named `is_safe_oriented_placement` or similar checks
overlap with an `edge_mask`, supply **the selected `blocked` mask** in that slot,
using the representation it expects (boolean, 0/1, or 0/255). Keep its existing
overlap tolerance. Continuing to check Sobel edges after selecting OCR would
unintentionally combine both exclusion rules and undermine the mask switch.

Log the chosen branch, gradient maximum, cutoff, OCR failures and final rectangle.
Keep the camera/robot transforms and label-angle conventions unchanged.

## Verify the integration

- Forced gradient mode reproduces the existing gradient result before enabling
  hybrid mode. Reuse existing segmentation; do not port the test-only brightness
  segmentation from the offline scripts.
- Forced OCR mode produces the same raw scores and 0.10/2-pixel masks as the saved
  tests for identical input crops. Crops, RGB/BGR order and scaling must match.
- Hybrid mode selects gradients when `gradient_max >= cutoff` and OCR otherwise.
  Run OCR only for items selecting that branch. The cutoff is in pixels and is
  sensitive to input scale, object size and segmentation; evaluate it with the
  production masks before treating it as calibrated.
- No depth topics, arrays or validators enter this placement decision path.
- Check a blank item, a textured item, a fine-print item and the broad-detection
  packet. Empty/invalid masks and OCR errors take explicit failure/fallback paths.

OCR still misses the central fine print on the new medical packet; its raw scores
there peak at about 0.0021. The 0.10 threshold cannot recover that printing. Do not
interpret a low OCR mask coverage or an empty OCR result as proof that no text exists.

For reference, the new packet's blended gradient maximum is 45.20, the front-facing
box's is 35.83 and the back-facing box's is 23.04. The complete 40-item table is in
`gradient_edt_maximum_analysis/index.html`, with full-precision CSVs alongside it.
