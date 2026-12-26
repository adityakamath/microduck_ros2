"""Receive Microduck's media and JSON-RPC on the same GStreamer peer."""

import ctypes
import os
from pathlib import Path
from queue import Full, Queue
import sys
import time
from urllib.parse import parse_qsl, urlencode, urlsplit, urlunsplit


def _preload_wheel_libraries():
    """
    Load the libraries of the GStreamer wheels, when they are installed.

    gi opens libraries by file name, and macOS does not search the wheels for them. An
    environment variable cannot say where to look: macOS removes DYLD_* on the way.
    """
    try:
        import gstreamer_libs
    except ImportError:
        return
    # The wheels' Python plugin fails to start its own interpreter, and nothing here uses it.
    for key in ('GST_PLUGIN_PATH_1_0', 'GST_PLUGIN_SYSTEM_PATH_1_0'):
        folders = os.environ.get(key, '').split(os.pathsep)
        os.environ[key] = os.pathsep.join(f for f in folders if 'gstreamer_python' not in f)
    folder = Path(gstreamer_libs.__file__).parent / 'lib'
    for name in ('gstreamer', 'gstbase', 'gstapp', 'gstvideo', 'gstsdp', 'gstwebrtc'):
        ctypes.CDLL(str(folder / f'lib{name}-1.0.0.dylib'), mode=ctypes.RTLD_GLOBAL)


def load_gstreamer():
    """Return the Gst, GstVideo and GstWebRTC modules."""
    try:
        import gi

        if sys.platform == 'darwin':
            _preload_wheel_libraries()
        for library in ('Gst', 'GstApp', 'GstVideo', 'GstWebRTC'):
            gi.require_version(library, '1.0')
        from gi.repository import Gst, GstVideo, GstWebRTC
    except (ImportError, ValueError, OSError) as error:
        raise RuntimeError(
            'install PyGObject and the GStreamer Gst/App/Video/WebRTC typelibs'
        ) from error
    return Gst, GstVideo, GstWebRTC


class WebRTC:

    def __init__(self, url, peer_id):
        Gst, GstVideo, GstWebRTC = load_gstreamer()

        self.gst = Gst
        self.video_type = GstVideo
        self.open_state = GstWebRTC.WebRTCDataChannelState.OPEN
        Gst.init(None)
        missing = [
            name
            for name in ('webrtcsrc', 'webrtcbin', 'nicesrc', 'rtphdrextntp64', 'appsink')
            if Gst.ElementFactory.find(name) is None
        ]
        if missing:
            raise RuntimeError(f"GStreamer elements missing: {', '.join(missing)}")

        self.incoming = Queue(maxsize=256)
        self.channel = None
        self.failure = None
        self.sinks = {}
        self.pipeline = Gst.Pipeline.new('microduck_receiver')
        self.bus = self.pipeline.get_bus()
        source = Gst.ElementFactory.make('webrtcsrc')
        self.pipeline.add(source)
        source.connect('pad-added', self._link_media)

        signaller = source.get_property('signaller')
        if not peer_id:
            uri = urlsplit(url)
            query = dict(parse_qsl(uri.query))
            query['connect-to-first-producer'] = 'true'
            url = urlunsplit(uri._replace(query=urlencode(query)))
        signaller.set_property('uri', url)
        if peer_id:
            signaller.set_property('producer-peer-id', peer_id)
        signaller.connect('webrtcbin-ready', self._configure_peer)

    def start(self):
        if self.pipeline.set_state(self.gst.State.PLAYING) == self.gst.StateChangeReturn.FAILURE:
            self.failure = 'could not start the WebRTC pipeline'

    def close(self):
        self.pipeline.set_state(self.gst.State.NULL)

    @property
    def ready(self):
        return (
            self.channel is not None
            and self.channel.get_property('ready-state') == self.open_state
        )

    def send(self, line):
        if not self.ready:
            return False
        try:
            return self.channel.send_string_full(line)
        except Exception as error:
            self.failure = f'control send failed: {error}'
            return False

    def check(self):
        message = self.bus.pop_filtered(self.gst.MessageType.ERROR | self.gst.MessageType.EOS)
        if message:
            if message.type == self.gst.MessageType.ERROR:
                error, _ = message.parse_error()
                self.failure = f'{message.src.get_name()}: {error.message}'
            else:
                self.failure = 'media stream ended'
        return self.failure

    def _configure_peer(self, _signaller, _session_id, peer):
        rtpbin = peer.get_by_name('rtpbin')
        rtpbin.set_property('add-reference-timestamp-meta', True)

        def no_fec(_peer, transceiver):
            def enforce(obj, *_):
                if int(obj.get_property('fec-type')) != 0:
                    obj.set_property('fec-type', 0)

            # Alternating media and FEC payload types discard capture time in rtpjitterbuffer.
            enforce(transceiver)
            transceiver.connect('notify::fec-type', enforce)

        peer.connect('on-new-transceiver', no_fec)
        peer.connect('on-data-channel', self._on_channel)

    def _on_channel(self, _peer, channel):
        if channel.get_property('label') == 'control':
            channel.connect('on-message-string', self._receive)
            channel.connect('on-close', self._close_channel)
            self.channel = channel

    def _close_channel(self, _channel):
        self.failure = 'control channel closed'

    def _receive(self, _channel, line):
        try:
            self.incoming.put_nowait((time.monotonic_ns(), line))
        except Full:
            # Reconnect and re-subscribe instead of silently losing RPC replies or map state.
            self.failure = 'control queue overflowed'

    def _link_media(self, _source, pad):
        kind = pad.get_name().split('_', 1)[0]
        if kind == 'video':
            convert = 'videoconvert ! video/x-raw,format=RGB'
            buffers = 2
        elif kind == 'audio':
            convert = 'audioconvert ! audio/x-raw,format=S16LE,layout=interleaved'
            buffers = 12
        else:
            return

        try:
            # The converter advertises raw caps so webrtcsrc decodes the track internally.
            receiver = self.gst.parse_bin_from_description(
                f'{convert} ! appsink name=output '
                f'sync=false async=false max-buffers={buffers} drop=true wait-on-eos=false',
                True,
            )
            self.pipeline.add(receiver)
            if pad.link(receiver.get_static_pad('sink')) != self.gst.PadLinkReturn.OK:
                raise RuntimeError(f'could not link {kind} track')
            if not receiver.sync_state_with_parent():
                raise RuntimeError(f'could not start {kind} receiver')
            self.sinks[kind] = receiver.get_by_name('output')
        except Exception as error:
            self.failure = str(error)

    def sample(self, kind):
        sink = self.sinks.get(kind)
        sample = sink.emit('try-pull-sample', 0) if sink is not None else None
        if sample is None:
            return None

        caps = sample.get_caps()
        buffer = sample.get_buffer()
        data = buffer.extract_dup(0, buffer.get_size())
        if kind == 'audio':
            audio = caps.get_structure(0)
            return audio.get_value('rate'), audio.get_value('channels'), data

        info = self.video_type.VideoInfo.new_from_caps(caps)
        layout = self.video_type.buffer_get_video_meta(buffer)
        offset = layout.offset[0] if layout is not None else info.offset[0]
        stride = layout.stride[0] if layout is not None else info.stride[0]
        row_bytes = info.width * 3
        if stride != row_bytes or offset:
            data = b''.join(
                data[start:start + row_bytes]
                for start in range(offset, offset + info.height * stride, stride)
            )
        else:
            data = data[: row_bytes * info.height]
        if len(data) != row_bytes * info.height:
            raise ValueError('invalid RGB buffer layout')
        reference = buffer.get_reference_timestamp_meta(
            self.gst.Caps.from_string('timestamp/x-ntp')
        )
        return info.width, info.height, data, reference.timestamp if reference is not None else 0
