# [제안] 계획 파트 초안. 확정은 통합 파트가 docs/인터페이스.md 에서 한다.
# 인지 -> 계획. 개별 물체 1개의 인식 결과 (MongoDB ProductInstance + PerceptionResult.detections[] 한 건)
string instance_id            # ProductInstance.instance_id [UK]
string perception_result_id   # PerceptionResult.perception_result_id [FK]
string product_id             # detections[].product_id [FK → Product]. 비어 있거나 클래스 이름이면 class_name 으로 매핑
string class_name             # detections[].class_name (YOLO 클래스, 예: peppero_almond)
float32 confidence            # detections[].confidence
string frame_id               # detections[].pose.frame_id. 비어 있으면 PerceptionObjects 응답 header.frame_id
geometry_msgs/Pose pose       # detections[].pose (위치 + 쿼터니언). 크기 검출의 입력
geometry_msgs/Vector3 dimensions_m  # [선택·DB 미저장] CV 가 잰 물체 좌표계 크기 x, y, z. 0 이면 Product 크기를 쿼터니언으로 돌려 씀
