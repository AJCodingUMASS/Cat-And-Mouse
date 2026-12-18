import cv2
import urllib.request
import numpy as np

STREAM_URL = "http://192.168.4.1:81/stream"
OUTPUT_FILE = "laser_tracking_record.mp4"
FPS = 20.0

print("Connecting to Elegoo Robot Car Stream...")
try:
    stream = urllib.request.urlopen(STREAM_URL, timeout=5)
    print("Connected! Press 'q' in the video window to stop recording.")
except Exception as e:
    print(f"Connection failed: {e}. Verify you are connected to ESP32S3-CamTest Wi-Fi.")
    raise SystemExit(1)

fourcc = cv2.VideoWriter_fourcc(*"mp4v")
video_output = None
bytes_buffer = bytearray()

try:
    while True:
        chunk = stream.read(4096)
        if not chunk:
            print("Stream ended.")
            break
        bytes_buffer.extend(chunk)

        start = bytes_buffer.find(b"\xff\xd8")
        end = bytes_buffer.find(b"\xff\xd9", start + 2) if start != -1 else -1

        if start != -1 and end != -1:
            jpg = bytes_buffer[start : end + 2]
            del bytes_buffer[: end + 2]

            frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                if video_output is None:
                    h, w = frame.shape[:2]
                    video_output = cv2.VideoWriter(OUTPUT_FILE, fourcc, FPS, (w, h))

                video_output.write(frame)
                cv2.imshow("Live Car Tracking Feed", frame)

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
except KeyboardInterrupt:
    print("Recording stopped by user.")
finally:
    if video_output is not None:
        video_output.release()
    stream.close()
    cv2.destroyAllWindows()
    print(f"Saved recording to '{OUTPUT_FILE}'")