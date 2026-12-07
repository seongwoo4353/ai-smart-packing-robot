#camera test 하는법

find_camera.py에서 자신의 realsense 카메라를 찾은 후(대다수 1 or 2번)
자신의 컴퓨터의 realsense 카메라가 0번이 아닐 시 
model.predict(source=0, show=True, conf=0.5)
의 source 값을 바꿔준다. 

외에는 수정 불필요 

test_filter.py
CLASS_CONF = {"OREO_original": 0.75} 란에서 탐지 민감도를 조정하고 싶은 상품들을 조정한다. 

##실행
python3 test_model.py 실행 
