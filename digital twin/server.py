from flask import Flask, Response
from flask_cors import CORS
from ultralytics import YOLO
import cv2, threading, time, os, psutil

app = Flask(__name__)
CORS(app)
model = YOLO("best.pt")
actif = False
jpeg = None

def traiter():  # seul thread qui utilise la caméra et le modèle
    global jpeg
    cap = None
    n = 0
    while True:
        if not actif:
            if cap is not None:
                cap.release()
                cap = None
            jpeg = None
            time.sleep(0.1)
            continue
        try:
            if cap is None:
                cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            ok, img = cap.read()
            if not ok:
                cap.release()
                cap = None
                time.sleep(1)
                continue
            out = model.predict(img, imgsz=320, conf=0.5, verbose=False)[0].plot()
            jpeg = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            n += 1
            if n % 50 == 0:
                mo = psutil.Process(os.getpid()).memory_info().rss / 1e6
                print(f"Mémoire Python : {mo:.0f} Mo")
        except Exception as e:
            print("Erreur :", e)
            time.sleep(1)
        time.sleep(0.05)

@app.route("/frame")
def frame():
    global actif
    actif = True
    if jpeg is None:
        return "Caméra en démarrage", 503
    return Response(jpeg, mimetype="image/jpeg")

@app.route("/stop")
def stop():
    global actif
    actif = False
    return "ok"

threading.Thread(target=traiter, daemon=True).start()
app.run(port=5000, threaded=True)