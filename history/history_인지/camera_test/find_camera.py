import cv2

for i in range(5):
    cap = cv2.VideoCapture(i)
    ok, frame = cap.read()
    if ok:
        print(f"{i}번 카메라 화면이 떴어요. 창을 클릭하고 아무 키나 누르면 다음으로 넘어가요.")
        cv2.imshow(f"camera {i}", frame)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    else:
        print(f"{i}번 카메라 없음")
    cap.release()
