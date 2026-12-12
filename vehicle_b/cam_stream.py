import cv2
from http.server import BaseHTTPRequestHandler, HTTPServer

# 自动尝试打开可用的摄像头索引 (0 或 2)
cap = None
for idx in [0, 2, 1]:
    temp = cv2.VideoCapture(idx)
    if temp.isOpened() and temp.read()[0]:
        cap = temp
        print(f"成功打开摄像头: /dev/video{idx}")
        break
    temp.release()

if cap is None:
    raise RuntimeError("未能读取到任何摄像头画面，请检查 USB 连接")

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

class StreamHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                _, jpg = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass

print("网页推流已启动：请在电脑浏览器打开 http://172.20.10.2:8080")
HTTPServer(("0.0.0.0", 8080), StreamHandler).serve_forever()