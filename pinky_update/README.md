# 핑키프로 인식 추가분 (HotPinky-119 에 올릴 파일만)

원래 HotPinky-119 에서 **바뀐 / 새로 생긴 파일만** 모아 둔 폴더예요.
폴더 구조가 저장소와 같으니, HotPinky-119 폴더 위에 그대로 덮어쓰면 됩니다.

| 파일 | 상태 | 내용 |
|---|---|---|
| `detector/detector.py` | 수정 | `models/pinky_v1.pt` 가 있으면 같이 돌려서 핑키프로를 분홍 박스(`pinky`)로 표시, `/detections` 응답에 `pinkies` 추가 (모델이 없으면 예전과 똑같이 동작) |
| `detector/models/pinky_v1.pt` | 새 파일 | 핑키프로 YOLO 모델 (사진 40장으로 학습) |
| `detector/train_pinky.py` | 새 파일 | 핑키 모델 다시 학습하는 스크립트 |
| `detector/datasets/pinky/` | 새 폴더 | 학습 사진 40장 + 라벨 + `data.yaml` |
| `detector.py.diff` | 참고용 | `detector.py` 에서 바뀐 줄만 보기 (올릴 필요 없음) |

`.gitignore` 에는 아래 세 줄을 추가해 주세요 (학습 결과 · 임시 파일):

```
detector/runs/
*.cache
detector/yolov8n.pt
```

## 올리는 법

```bash
cp -r pinky_update/detector ~/WorkPlace/HotPinky-119/
cd ~/WorkPlace/HotPinky-119
git add detector
git commit -m "핑키프로 인식 추가"
git push
```

## 확인

감지 서버를 다시 켜고 `http://localhost:8001/health` 를 열면 `models` 에 `pinky_v1.pt: {0: "pinky"}` 가 보이면 성공.
