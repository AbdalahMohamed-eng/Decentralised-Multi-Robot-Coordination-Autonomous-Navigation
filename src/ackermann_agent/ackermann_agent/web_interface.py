#!/usr/bin/env python3
import os
import ssl
import sys
import io
import tempfile
import threading

import rclpy
from flask import Flask, send_from_directory
from flask_socketio import SocketIO, emit

from ackermann_agent.agent_web import WebAgentNode


# Flask App

STATIC_DIR = os.path.join(os.path.dirname(__file__), 'static')
CERTS_DIR = os.path.join(os.path.dirname(__file__), 'certs')

app = Flask(__name__, static_folder=STATIC_DIR)
app.config['SECRET_KEY'] = os.environ.get('FLASK_SECRET_KEY', os.urandom(24).hex())
# CORS * is intentional — the web UI is accessed over LAN from various devices
socketio = SocketIO(app, cors_allowed_origins='*', async_mode='threading')

agent_node: WebAgentNode = None


@app.route('/')
def index():
    return send_from_directory(STATIC_DIR, 'index.html')


# WebSocket Events

@socketio.on('send_message')
def handle_message(data):
    text = data.get('text', '').strip()
    if not text or agent_node is None:
        return

    def _process():
        agent_node.process_user_input(text)

    threading.Thread(target=_process, daemon=True).start()


@socketio.on('send_audio')
def handle_audio(data):
    """User sends recorded audio from the browser for transcription."""
    audio_bytes = data.get('audio')
    if not audio_bytes or agent_node is None:
        return

    def _transcribe_and_send():
        try:
            import speech_recognition as sr

            # Write the webm audio to a temp file, then convert to WAV
            with tempfile.NamedTemporaryFile(suffix='.webm', delete=False) as tmp_webm:
                tmp_webm.write(audio_bytes)
                tmp_webm_path = tmp_webm.name

            # Use ffmpeg to convert webm → wav (16kHz mono)
            tmp_wav_path = tmp_webm_path.replace('.webm', '.wav')
            os.system(f'ffmpeg -y -i {tmp_webm_path} -ar 16000 -ac 1 {tmp_wav_path} -loglevel quiet')

            recognizer = sr.Recognizer()
            with sr.AudioFile(tmp_wav_path) as source:
                audio = recognizer.record(source)

            try:
                model_name = agent_node.get_parameter('whisper_model').get_parameter_value().string_value
            except Exception:
                model_name = 'small.en'

            text = recognizer.recognize_whisper(audio, model=model_name, language='english')
            text = text.strip()

            try:
                os.unlink(tmp_webm_path)
                os.unlink(tmp_wav_path)
            except Exception:
                pass

            if text:
                socketio.emit('transcription_result', {'text': text})
                agent_node.process_user_input(text)
            else:
                socketio.emit('transcription_result', {'error': 'No speech detected.'})

        except Exception as e:
            print(f"Transcription error: {e}", file=sys.stderr)
            socketio.emit('transcription_result', {'error': f'Transcription failed: {str(e)}'})

    threading.Thread(target=_transcribe_and_send, daemon=True).start()


# Agent Callbacks

def on_agent_reply(reply_text: str):
    socketio.emit('agent_reply', {'reply': reply_text})


def on_agent_status(status_text: str):
    socketio.emit('agent_status', {'status': status_text})


# Main Entry Point

def main(args=None):
    global agent_node

    rclpy.init(args=args)

    agent_node = WebAgentNode()
    agent_node.reply_callback = on_agent_reply
    agent_node.status_callback = on_agent_status

    try:
        agent_node.declare_parameter('whisper_model', 'small.en')
    except Exception:
        pass

    spin_thread = threading.Thread(target=rclpy.spin, args=(agent_node,), daemon=True)
    spin_thread.start()

    # SSL context for HTTPS (required for MediaRecorder on non-localhost)
    cert_file = os.path.join(CERTS_DIR, 'cert.pem')
    key_file = os.path.join(CERTS_DIR, 'key.pem')

    ssl_ctx = None
    scheme = 'http'
    try:
        if os.path.exists(cert_file) and os.path.exists(key_file):
            ssl_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ssl_ctx.load_cert_chain(cert_file, key_file)
            scheme = 'https'
    except Exception as e:
        print(f"  ⚠️  SSL cert failed to load ({e}), falling back to HTTP")
        ssl_ctx = None
        scheme = 'http'

    print("=" * 60)
    print("  🤖 Ackermann Agent Web Interface")
    print(f"                    {scheme}://localhost:5000")
    if scheme == 'https':
        print("  ⚠️  Use https:// (not http://) — self-signed cert!")
    print("=" * 60)

    try:
        # allow_unsafe_werkzeug: intentional — this runs on a LAN-only robot, not a public server
        socketio.run(app, host='0.0.0.0', port=5000, allow_unsafe_werkzeug=True, ssl_context=ssl_ctx)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
