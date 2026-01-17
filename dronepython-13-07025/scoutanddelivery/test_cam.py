import cv2

cap = cv2.VideoCapture("rtsp://127.0.0.1:8554/drone?tcp", cv2.CAP_FFMPEG)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

print("Opened:", cap.isOpened())

while True:
    ret, frame = cap.read()
    print("Frame:", ret)
    if ret:
        cv2.imshow("Cam", frame)
        cv2.waitKey(1)
