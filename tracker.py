"""
Visual Object Tracking with Depth Estimation (Bounding Box Area Scaling)
and Automatic Re-Identification (Out-of-Frame Recovery).

Error outputs:
  error_x    — horizontal pixel offset from frame centre → Yaw
  error_y    — vertical pixel offset from frame centre   → Altitude
  error_area — (target_area - current_area) in px²      → Pitch (forward/back)
"""
import threading
from functools import wraps

import cv2
import numpy as np


def synchronized(method):
    """Serialize UI and web-server access to the mutable tracker state."""
    @wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    return wrapper


def create_tracker():
    """
    Creates an OpenCV CSRT tracker with multiple API fallbacks to
    handle different opencv/opencv-contrib build configurations.
    Falls back to MIL if CSRT is completely unavailable.
    """
    # OpenCV 4.5.1+ contrib API
    if hasattr(cv2, 'TrackerCSRT_create'):
        try:
            return cv2.TrackerCSRT_create()
        except Exception:
            pass

    # OpenCV 5.0 API
    if hasattr(cv2, 'TrackerCSRT'):
        try:
            return cv2.TrackerCSRT.create()
        except Exception:
            pass

    # Legacy contrib API
    if hasattr(cv2, 'legacy') and hasattr(cv2.legacy, 'TrackerCSRT_create'):
        try:
            return cv2.legacy.TrackerCSRT_create()
        except Exception:
            pass

    # KCF fallback (faster but less robust)
    if hasattr(cv2, 'TrackerKCF_create'):
        try:
            return cv2.TrackerKCF_create()
        except Exception:
            pass

    # MIL — always available in base opencv-python
    print("[WARNING] CSRT tracker not found. Falling back to MIL tracker.")
    if hasattr(cv2, 'TrackerMIL_create'):
        return cv2.TrackerMIL_create()
    if hasattr(cv2, 'TrackerMIL'):
        return cv2.TrackerMIL.create()

    raise AttributeError(
        "No suitable OpenCV tracker found. Install opencv-contrib-python."
    )


class DroneObjectTracker:
    """
    Manages the full tracking lifecycle:
      1. ROI selection via mouse drag.
      2. Frame-by-frame CSRT tracking with 3-axis error calculation.
      3. Visual template storage for automatic re-identification
         when the target leaves and re-enters the frame.
    """

    def __init__(self, window_name: str = "Drone Tracking System"):
        self._lock = threading.RLock()
        self.window_name = window_name
        self.tracker = None
        self.is_tracking = False
        self.bbox = None            # Current bounding box (x, y, w, h)

        # Depth / pitch tracking
        self.target_area = 0        # Reference bbox area set at selection time

        # Re-identification
        self.template = None        # Saved image patch for template matching
        self.reid_threshold = 0.60  # Minimum normalised cross-correlation score

    @synchronized
    def start_selection(self, frame: np.ndarray) -> bool:
        """
        Freezes the display, lets the user draw an ROI, then initialises
        the tracker on that region.  Also saves:
          - target_area : reference bounding box area for pitch control
          - template    : image patch for re-identification after target loss

        Returns True if tracking was successfully initialised.
        """
        print("\n[INFO] SELECT TARGET: Click and drag a box, then press ENTER or SPACE.")
        bbox = cv2.selectROI(
            self.window_name, frame, fromCenter=False, showCrosshair=True
        )

        # Drain residual key events left by selectROI (it uses 'C' as cancel)
        for _ in range(5):
            cv2.waitKey(1)

        if bbox and bbox[2] > 0 and bbox[3] > 0:
            x, y, w, h = map(int, bbox)
            self.bbox = (x, y, w, h)

            # Save reference area for pitch (depth) error calculation
            self.target_area = w * h

            # Save visual template for re-ID after out-of-frame loss
            self.template = frame[y:y + h, x:x + w].copy()

            try:
                self.tracker = create_tracker()
                # OpenCV 5.0: tracker.init() returns None (not bool) — treat as success
                self.tracker.init(frame, self.bbox)
                self.is_tracking = True
                print(f"[INFO] Target locked. Reference area: {self.target_area} px²")
                return True
            except Exception as exc:
                print(f"[ERROR] Tracker init failed: {exc}")
                self.is_tracking = False
                self.bbox = None
                return False
        else:
            print("[INFO] Selection cancelled.")
            self.is_tracking = False
            return False

    @synchronized
    def reset_target(self):
        """
        Resets tracking state completely, clearing target ROI and template.
        """
        self.is_tracking = False
        self.bbox = None
        self.template = None
        self.tracker = None
        self.target_area = 0
        print("[INFO] Target reset — object tracking disengaged.")

    @synchronized
    def set_roi(self, frame: np.ndarray, bbox: tuple) -> bool:
        """
        Programmatically sets bounding box ROI from external input (e.g. Web Frontend).
        """
        if bbox and bbox[2] > 0 and bbox[3] > 0:
            x, y, w, h = map(int, bbox)
            self.bbox = (x, y, w, h)
            self.target_area = w * h
            
            # Ensure crop stays inside frame bounds
            fh, fw = frame.shape[:2]
            x1, y1 = max(0, x), max(0, y)
            x2, y2 = min(fw, x + w), min(fh, y + h)
            if x2 > x1 and y2 > y1:
                self.template = frame[y1:y2, x1:x2].copy()
            else:
                self.template = None

            try:
                self.tracker = create_tracker()
                self.tracker.init(frame, self.bbox)
                self.is_tracking = True
                print(f"[INFO] Web Target locked. Reference area: {self.target_area} px²")
                return True
            except Exception as exc:
                print(f"[ERROR] Web Tracker init failed: {exc}")
                self.is_tracking = False
                self.bbox = None
                return False
        return False

    @synchronized
    def update(self, frame: np.ndarray):
        """
        Updates tracking on the current frame.

        Returns a 6-tuple:
            (success, bbox, centroid, error_x, error_y, error_area)

            success    : bool
            bbox       : (x, y, w, h) or None
            centroid   : (cx, cy) or None
            error_x    : int  pixels right of centre (+ = target right)
            error_y    : int  pixels below centre    (+ = target below)
            error_area : int  px²  (target_area - current_area)
                         + → object shrank  (farther) → pitch forward
                         - → object grew    (closer)  → pitch backward
        """
        # Nothing selected yet and no template saved — return all zeros
        if not self.is_tracking and self.template is None:
            return False, None, None, 0, 0, 0

        fh, fw = frame.shape[:2]
        cx_frame, cy_frame = fw // 2, fh // 2

        # ── 1. ACTIVE TRACKING ────────────────────────────────────────────────
        if self.is_tracking and self.tracker is not None:
            success, raw_bbox = self.tracker.update(frame)

            if success:
                self.bbox = tuple(map(int, raw_bbox))
                x, y, w, h = self.bbox
                cx = x + w // 2
                cy = y + h // 2
                current_area = w * h

                error_x    = cx - cx_frame
                error_y    = cy - cy_frame
                error_area = self.target_area - current_area

                # Keep template fresh for minor pose/scale changes.
                # IMPORTANT: clamp the crop to the actual frame bounds first —
                # the tracker can return a bbox that partially lies outside the
                # frame, which produces an empty array and crashes cv2.resize.
                x1 = max(0, x)
                y1 = max(0, y)
                x2 = min(fw, x + w)
                y2 = min(fh, y + h)
                crop_w = x2 - x1
                crop_h = y2 - y1
                if crop_w > 10 and crop_h > 10 and self.template is not None:
                    crop = frame[y1:y2, x1:x2]
                    if crop.size > 0 and self.template is not None and self.template.shape[0] > 0 and self.template.shape[1] > 0:
                        self.template = cv2.resize(
                            crop,
                            (self.template.shape[1], self.template.shape[0]),
                        )

                return True, self.bbox, (cx, cy), error_x, error_y, error_area

            else:
                print("[WARNING] Target lost — switching to re-identification mode...")
                self.is_tracking = False

        # ── 2. RE-IDENTIFICATION MODE ─────────────────────────────────────────
        # Template-match across the full frame to find the object after it
        # exits and re-enters the camera field of view.
        if not self.is_tracking and self.template is not None:
            try:
                result = cv2.matchTemplate(frame, self.template, cv2.TM_CCOEFF_NORMED)
                _, max_val, _, max_loc = cv2.minMaxLoc(result)

                if max_val >= self.reid_threshold:
                    th, tw = self.template.shape[:2]
                    self.bbox = (max_loc[0], max_loc[1], tw, th)

                    # Re-initialise tracker at re-acquired location
                    self.tracker = create_tracker()
                    self.tracker.init(frame, self.bbox)
                    self.is_tracking = True

                    cx = max_loc[0] + tw // 2
                    cy = max_loc[1] + th // 2
                    current_area = tw * th

                    print(f"[INFO] Re-identified target! Confidence: {max_val:.2f}")

                    return (
                        True,
                        self.bbox,
                        (cx, cy),
                        cx - cx_frame,
                        cy - cy_frame,
                        self.target_area - current_area,
                    )
            except Exception as exc:
                print(f"[WARNING] Re-ID template match failed: {exc}")

        return False, None, None, 0, 0, 0

    def draw_hud(
        self,
        frame: np.ndarray,
        success: bool,
        centroid: tuple,
        error_x: int,
        error_y: int,
        error_area: int,
        camera_source: str = "Webcam",
    ):
        """
        Draws bounding box, centroid, crosshair, and 3-axis HUD metrics
        onto the display frame.
        """
        fh, fw = frame.shape[:2]
        cx, cy = fw // 2, fh // 2

        # Frame-centre crosshair
        cv2.line(frame, (cx - 15, cy), (cx + 15, cy), (255, 100, 0), 1)
        cv2.line(frame, (cx, cy - 15), (cx, cy + 15), (255, 100, 0), 1)

        cv2.putText(
            frame,
            f"FEED: {camera_source.upper()} | 3-AXIS TRACKER",
            (fw - 300, 25),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1,
        )

        if success and self.bbox is not None:
            x, y, w, h = self.bbox

            # Green bounding box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            # Centroid dot
            cv2.circle(frame, centroid, 4, (0, 255, 0), -1)
            # Error line from frame centre to centroid
            cv2.line(frame, (cx, cy), centroid, (0, 255, 255), 1)

            cv2.putText(frame, "STATUS: LOCKED",           (15, 30),  cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0),   2)
            cv2.putText(frame, f"Yaw  error_x : {error_x:+.0f} px",          (15, 60),  cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(frame, f"Alt  error_y : {error_y:+.0f} px",          (15, 80),  cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(frame, f"Pitch error_area: {error_area:+.0f} px²",   (15, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255),   1)
        else:
            if self.template is not None:
                status_text = "STATUS: SEARCHING FOR RE-ENTRY..."
                color = (0, 165, 255)  # orange
            else:
                status_text = "STATUS: NO TARGET — Press R to select"
                color = (0, 0, 255)

            cv2.putText(frame, status_text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        # Bottom control bar
        cv2.rectangle(frame, (0, fh - 35), (fw, fh), (0, 0, 0), -1)
        cv2.putText(
            frame,
            "[Q] Quit  |  [R] Select Target  |  [C] Camera Toggle",
            (15, fh - 12),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1,
        )
