"""Fault detection via HSV thresholding on camera images."""
from dataclasses import dataclass
from typing import Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class Detection:
    """Immutable representation of a detected fault."""

    finding_type: str  # "LEAK" or "HOT_ZONE"
    severity: float  # 0.0 - 1.0, normalized by area
    confidence: float  # 0.0 - 1.0, heuristic from mask properties
    pixel_x: int  # x coordinate in image
    pixel_y: int  # y coordinate in image
    area_px: float  # blob area in pixels
    description: str  # human-readable description


def detect_faults(
    bgr_image: np.ndarray,
    *,
    min_blob_area: float = 400,
    severity_norm_area: float = 20000.0,
) -> Tuple[Detection, ...]:
    """
    Detect faults (LEAK, HOT_ZONE) in a BGR image via HSV thresholding.

    Args:
        bgr_image: Input image in BGR format (H x W x 3).
        min_blob_area: Minimum blob area in pixels to consider (default 400).
        severity_norm_area: Area normalization for severity (default 20000 px).

    Returns:
        Tuple of Detection objects.

    Raises:
        ValueError: If image is invalid (not 3-channel, empty, etc.).
    """
    if bgr_image is None or bgr_image.size == 0:
        raise ValueError("Image is empty or None")
    if len(bgr_image.shape) != 3 or bgr_image.shape[2] != 3:
        raise ValueError(f"Image must be 3-channel BGR; got shape {bgr_image.shape}")

    detections = []

    # Convert BGR to HSV
    hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)

    # Detect LEAK: H 45-75, S >= 100, V >= 60 (greenish)
    leak_lower = np.array([45, 100, 60])
    leak_upper = np.array([75, 255, 255])
    leak_mask = cv2.inRange(hsv, leak_lower, leak_upper)

    leak_detections = _extract_blobs(
        leak_mask,
        "LEAK",
        min_blob_area=min_blob_area,
        severity_norm_area=severity_norm_area,
    )
    detections.extend(leak_detections)

    # Detect HOT_ZONE: H 5-20, S >= 150, V >= 150 (orange/red)
    hot_lower = np.array([5, 150, 150])
    hot_upper = np.array([20, 255, 255])
    hot_mask = cv2.inRange(hsv, hot_lower, hot_upper)

    hot_detections = _extract_blobs(
        hot_mask,
        "HOT_ZONE",
        min_blob_area=min_blob_area,
        severity_norm_area=severity_norm_area,
    )
    detections.extend(hot_detections)

    return tuple(detections)


def _extract_blobs(
    mask: np.ndarray,
    finding_type: str,
    *,
    min_blob_area: float,
    severity_norm_area: float,
) -> list[Detection]:
    """
    Extract connected components from a mask and return detections.

    Args:
        mask: Binary mask (0 or 255).
        finding_type: Type of finding ("LEAK" or "HOT_ZONE").
        min_blob_area: Minimum blob area threshold.
        severity_norm_area: Area used to normalize severity to [0, 1].

    Returns:
        List of Detection objects.
    """
    detections = []

    # Use connected components with statistics
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )

    # Skip label 0 (background)
    for label_idx in range(1, num_labels):
        area = stats[label_idx, cv2.CC_STAT_AREA]

        # Skip blobs smaller than threshold
        if area < min_blob_area:
            continue

        # Calculate severity: normalized by severity_norm_area, clamped to [0, 1]
        severity = min(1.0, max(0.0, area / severity_norm_area))

        # Centroid from cv2.connectedComponentsWithStats
        cx, cy = centroids[label_idx]
        pixel_x = int(round(cx))
        pixel_y = int(round(cy))

        # Confidence heuristic: mean pixel value in the blob region as a ratio
        # (0-255 scale); we normalize to [0, 1] and cap at high confidence.
        # Simple approach: use area as proxy for detection confidence
        # (larger, denser blobs are more confident detections).
        blob_mask = (labels == label_idx).astype(np.uint8)
        blob_pixels = blob_mask > 0
        if np.any(blob_pixels):
            # Mean intensity of mask region (0-255 in the mask itself)
            mean_intensity = np.mean(blob_mask[blob_pixels])
            # Confidence: heuristic combining blob size and compactness
            # Larger blobs -> higher confidence; use sqrt(area/max_area) as proxy
            max_detection_area = 15000  # reasonable upper bound
            confidence = min(
                1.0,
                (
                    (np.sqrt(area / max_detection_area) + mean_intensity) / 2.0
                ),
            )
        else:
            confidence = 0.5

        description = f"{finding_type} detected: area={area:.0f}px, centroid=({pixel_x},{pixel_y})"

        detection = Detection(
            finding_type=finding_type,
            severity=severity,
            confidence=confidence,
            pixel_x=pixel_x,
            pixel_y=pixel_y,
            area_px=float(area),
            description=description,
        )
        detections.append(detection)

    return detections
