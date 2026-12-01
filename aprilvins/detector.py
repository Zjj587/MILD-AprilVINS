# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""ctypes binding for the bundled AprilTag 3.1 detector."""
import ctypes as C
import numpy as np


class ImageU8(C.Structure):
    _fields_ = [
        ("width", C.c_int32),
        ("height", C.c_int32),
        ("stride", C.c_int32),
        ("buf", C.POINTER(C.c_uint8)),
    ]


class ZArray(C.Structure):
    _fields_ = [("el_sz", C.c_size_t), ("size", C.c_int), ("alloc", C.c_int), ("data", C.c_void_p)]


class Detection(C.Structure):
    _fields_ = [
        ("family", C.c_void_p),
        ("id", C.c_int),
        ("hamming", C.c_int),
        ("decision_margin", C.c_float),
        ("H", C.c_void_p),
        ("center", C.c_double * 2),
        ("corners", (C.c_double * 2) * 4),
    ]


class DetectorPrefix(C.Structure):
    # ABI of the repository's AprilTag 3.1 source; use that exact library build.
    _fields_ = [
        ("nthreads", C.c_int),
        ("quad_decimate", C.c_float),
        ("quad_sigma", C.c_float),
        ("refine_edges", C.c_int),
        ("decode_sharpening", C.c_double),
        ("debug", C.c_int),
    ]


class TagDetector:
    def __init__(self, library, threads=4, decimate=2.0):
        if threads < 1 or not np.isfinite(decimate) or decimate < 1:
            raise ValueError("Invalid detector thread count or decimation")
        self.lib = C.CDLL(str(library))
        signatures = {
            "tagCustom48h12_create": ([], C.c_void_p),
            "tagCustom48h12_destroy": ([C.c_void_p], None),
            "apriltag_detector_create": ([], C.c_void_p),
            "apriltag_detector_destroy": ([C.c_void_p], None),
            "apriltag_detector_add_family_bits": ([C.c_void_p, C.c_void_p, C.c_int], None),
            "apriltag_detector_detect": ([C.c_void_p, C.POINTER(ImageU8)], C.POINTER(ZArray)),
            "apriltag_detections_destroy": ([C.POINTER(ZArray)], None),
        }
        for name, (args, result) in signatures.items():
            fn = getattr(self.lib, name)
            fn.argtypes, fn.restype = args, result
        self.family = self.lib.tagCustom48h12_create()
        self.detector = self.lib.apriltag_detector_create()
        if not self.family or not self.detector:
            self.close()
            raise RuntimeError("Could not allocate the AprilTag detector")
        prefix = C.cast(self.detector, C.POINTER(DetectorPrefix)).contents
        prefix.nthreads = threads
        prefix.quad_decimate = decimate
        prefix.refine_edges = 1
        self.lib.apriltag_detector_add_family_bits(self.detector, self.family, 1)

    def detect(self, image):
        if image is None or image.ndim != 2 or image.dtype != np.uint8:
            raise ValueError("The detector expects an 8-bit grayscale image")
        gray = np.ascontiguousarray(image, dtype=np.uint8)
        im = ImageU8(
            gray.shape[1], gray.shape[0], gray.strides[0], gray.ctypes.data_as(C.POINTER(C.c_uint8))
        )
        result = self.lib.apriltag_detector_detect(self.detector, C.byref(im))
        if not result:
            raise RuntimeError("AprilTag detector returned no result array")
        try:
            arr = result.contents
            if arr.el_sz != C.sizeof(C.c_void_p) or not 0 <= arr.size <= 10000:
                raise RuntimeError("Incompatible AprilTag library ABI")
            pointers = C.cast(arr.data, C.POINTER(C.POINTER(Detection)))
            rows = []
            for i in range(arr.size):
                det = pointers[i].contents
                if det.hamming <= 1:
                    rows.append((det.id, det.hamming, np.array(det.corners, dtype=float)))
            return rows
        finally:
            self.lib.apriltag_detections_destroy(result)

    def close(self):
        if self.detector:
            self.lib.apriltag_detector_destroy(self.detector)
            self.detector = None
        if self.family:
            self.lib.tagCustom48h12_destroy(self.family)
            self.family = None
