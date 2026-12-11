import fractions
import unittest

try:
    import av
    import numpy as np
except ImportError:  # pragma: no cover - optional camera dependencies
    av = None
    np = None

from middleware.core.media.camera import CameraService, cv2


@unittest.skipIf(av is None or np is None, "camera dependencies are unavailable")
class FastH264EncoderTests(unittest.TestCase):
    def test_periodic_refresh_is_bounded(self):
        from middleware.core.media.fast_h264 import FastH264Encoder

        encoder = FastH264Encoder()
        base = np.random.default_rng(3).integers(
            0, 256, (400, 640, 3), dtype=np.uint8
        )
        encoded_sizes = []
        for index in range(70):
            image = np.roll(base, index * 2, axis=1)
            frame = av.VideoFrame.from_ndarray(image, format="bgr24")
            frame.pts = index * 3000
            frame.time_base = fractions.Fraction(1, 90000)
            encoded_sizes.append(
                sum(len(nal) for nal in encoder._encode_frame(frame, False))
            )

        # The previous 60-frame GOP produced a 100-200 KB IDR here. The VBV
        # and periodic intra refresh remove that periodic burst.
        self.assertLess(encoded_sizes[60], 20_000)

    def test_rapid_remb_changes_do_not_reopen_encoder(self):
        from middleware.core.media.fast_h264 import FastH264Encoder

        encoder = FastH264Encoder()
        image = np.zeros((400, 640, 3), dtype=np.uint8)

        def encode(index):
            frame = av.VideoFrame.from_ndarray(image, format="bgr24")
            frame.pts = index * 3000
            frame.time_base = fractions.Fraction(1, 90000)
            list(encoder._encode_frame(frame, False))

        encode(0)
        codec = encoder.codec
        encoder.target_bitrate = 850_000
        encode(1)
        self.assertIs(encoder.codec, codec)
        encoder.target_bitrate = 500_000
        encode(2)
        self.assertIs(encoder.codec, codec)


@unittest.skipIf(cv2 is None or np is None, "OpenCV is unavailable")
class CameraFrameTests(unittest.TestCase):
    def test_ros_frame_is_resized_to_configured_encoder_dimensions(self):
        camera = CameraService(
            {"enabled": True, "width": 640, "height": 400, "fps": 30}
        )
        camera.set_frame(np.zeros((1080, 1920, 3), dtype=np.uint8))
        self.assertEqual(camera.latest().shape, (400, 640, 3))

    def test_compressed_jpeg_passes_through_without_decode_or_reencode(self):
        from types import SimpleNamespace
        from unittest.mock import patch

        camera = CameraService({"enabled": True, "width": 640, "height": 400, "fps": 30})
        raw_jpeg = b"\xff\xd8\xff\xe0raw-camera-jpeg\xff\xd9"
        msg = SimpleNamespace(format="jpeg", data=raw_jpeg)

        with patch("middleware.core.media.camera.cv2.imdecode", side_effect=AssertionError("unexpected decode")), \
             patch("middleware.core.media.camera.cv2.imencode", side_effect=AssertionError("unexpected encode")):
            camera.handle_ros_message("/observation/cameras/head/color/compressed", msg)
            self.assertEqual(camera.latest_jpeg(80), raw_jpeg)
            self.assertEqual(camera.latest_jpeg(85), raw_jpeg)

    def test_bgr_latest_jpeg_caches_same_frame_and_caps_encode_rate(self):
        from unittest.mock import patch

        camera = CameraService({"enabled": True, "width": 64, "height": 48, "mjpeg_max_fps": 30.0})
        encode_calls = 0

        def counting_imencode(_ext, frame, _params):
            nonlocal encode_calls
            encode_calls += 1
            return True, np.frombuffer(f"jpg-{encode_calls}-{int(frame[0, 0, 0])}".encode("ascii"), dtype=np.uint8)

        now = [100.0]
        with patch("middleware.core.media.camera.time.monotonic", side_effect=lambda: now[0]), \
             patch("middleware.core.media.camera.cv2.imencode", side_effect=counting_imencode):
            camera.set_frame(np.full((48, 64, 3), 1, dtype=np.uint8))
            first = camera.latest_jpeg(80)
            self.assertEqual(first, b"jpg-1-1")

            # New frame arriving within 1/30s reuses cached JPEG
            now[0] += 0.01
            camera.set_frame(np.full((48, 64, 3), 2, dtype=np.uint8))
            self.assertEqual(camera.latest_jpeg(80), first)
            self.assertEqual(encode_calls, 1)

            # After 1/30s passes, new frame encodes fresh JPEG
            now[0] += 0.03
            second = camera.latest_jpeg(80)
            self.assertEqual(second, b"jpg-2-2")
            self.assertEqual(encode_calls, 2)

            # Same frame does not re-encode even long after interval elapses
            now[0] += 0.5
            self.assertEqual(camera.latest_jpeg(80), second)
            self.assertEqual(encode_calls, 2)

    def test_raw_bgr8_ros_image_ingested_without_copy(self):
        from types import SimpleNamespace

        camera = CameraService({"enabled": True, "width": 8, "height": 6})
        camera._pcs.add(object())
        payload = bytes(range(8 * 6 * 3))
        msg = SimpleNamespace(encoding="bgr8", width=8, height=6, data=payload)
        camera.handle_ros_message("/observation/cameras/head/color/compressed", msg)
        latest = camera.latest()
        self.assertEqual(latest.shape, (6, 8, 3))
        self.assertEqual(latest.tobytes(), payload)
        camera._pcs.clear()

    def test_camera_process_service_forwards_latest_jpeg_and_latest(self):
        from unittest.mock import patch
        from middleware.core.media.camera_process import CameraProcessService

        svc = CameraProcessService({"enabled": True})
        self.assertIsNone(svc.latest())
        self.assertIsNone(svc.latest_jpeg(80))

        svc._process = object()
        with patch.object(svc, "_request", side_effect=[b"\xff\xd8ok", np.zeros((4, 4, 3), dtype=np.uint8)]) as req:
            self.assertEqual(svc.latest_jpeg(85), b"\xff\xd8ok")
            self.assertEqual(svc.latest().shape, (4, 4, 3))
            self.assertEqual(req.call_args_list[0].args[:2], ("snapshot_jpeg", 85))
            self.assertEqual(req.call_args_list[1].args[:1], ("snapshot",))


if __name__ == "__main__":
    unittest.main()
