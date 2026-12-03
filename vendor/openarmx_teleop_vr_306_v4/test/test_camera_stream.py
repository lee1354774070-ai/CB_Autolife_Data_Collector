import ast
import importlib.util
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CAMERA = ROOT / 'openarmx_teleop_vr_306_v4' / 'camera_stream.py'
BRIDGE = ROOT / 'openarmx_teleop_vr_306_v4' / 'vr_web_bridge.py'
WEB = ROOT / 'web' / 'vr_app.js'


def test_camera_module_is_importable_without_opening_hardware():
    spec = importlib.util.spec_from_file_location('camera_stream_test', CAMERA)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    camera = module.RgbdColorCamera(maximum_fps=20, jpeg_quality=75)
    status = camera.status()
    assert status['image_key'] == 'rgbd_head_color'
    assert status['online'] is False


def test_bridge_exposes_independent_rgbd_webrtc_route():
    source = BRIDGE.read_text(encoding='utf-8')
    ast.parse(source)
    assert "'/api/camera/status'" in source
    assert "'/api/camera/stream.mjpg'" in source
    assert "'/api/camera/frame.jpg'" in source
    assert "'/api/camera/webrtc/offer'" in source
    assert 'LatestRgbdVideoTrack' in source
    assert "peer.addTrack(LatestRgbdVideoTrack(self._rgbd_camera))" in source
    assert 'RgbdColorCamera' in source
    assert "'default_mode': 'passthrough'" in source
    assert "'toggle_button': 'B'" in source
    assert "'transport': 'webrtc'" in source
    realtime_offer = source[source.index('    async def _negotiate_webrtc_offer('):]
    realtime_offer = realtime_offer[:realtime_offer.index('    def _clear_packet_buffer(')]
    assert 'LatestRgbdVideoTrack' not in realtime_offer
    assert "'camera_video': False" in realtime_offer
    camera_offer = source[source.index('    async def _api_camera_webrtc_offer('):]
    camera_offer = camera_offer[:camera_offer.index('    async def _request_waist_follow(')]
    assert "str(codec.mimeType).lower() == 'video/vp8'" in camera_offer
    assert 'self._route_address_for_peer(request.remote)' in camera_offer


def test_served_headset_page_keeps_video_separate_from_the_save_button():
    from dagger.dependencies import ASSETS

    source = (ASSETS / "web/vr_app.js").read_text(encoding="utf-8")
    assert "mode: 'passthrough'" in source
    assert "fetch('/api/camera/webrtc/offer'" in source
    assert "scheduleCameraReconnect(cameraState, 'video frames stalled')" in source
    assert "this.sendButtonEvent('right', 'B', true)" in source
    assert "this.sendButtonEvent('right', 'B', false)" in source
    assert "if (!buttons.b) toggleCameraMode();" not in source


def test_camera_uses_single_latest_raw_slot_and_jpeg_is_on_demand():
    source = CAMERA.read_text(encoding='utf-8')
    assert 'self._bgr = bgr' in source
    assert 'self._jpeg_demand_until' in source
    assert 'jpeg_requested = now <= self._jpeg_demand_until' in source
    assert 'self._jpeg_frame_id = int(frame_id)' in source


def test_control_websocket_uses_one_stable_browser_tab_owner():
    bridge = BRIDGE.read_text(encoding='utf-8')
    web = WEB.read_text(encoding='utf-8')
    assert "request.query.get('client_id', '')" in bridge
    assert 'self._control_client_id != client_id' in bridge
    assert "sessionStorage.getItem(storageKey)" in web
    assert "url.searchParams.set('client_id', state.clientInstanceId)" in web
