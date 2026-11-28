# Jetson 선박 코드·운항 기록 백업

2026년 11월 28일 13:37~13:49 KST에 젯슨에서 수집한 백업입니다. 파일 36,802개, 원본 파일 합계 약 16.36GB를 담았습니다.

[암호화 백업 다운로드](https://github.com/hi-shp/kabot2026/releases/tag/jetson-backup-20261128-1330)

## 포함 자료

- ROS 작업공간 소스, 설치된 실행 코드, 빌드·실행 로그
- Arduino·선박 펌웨어 소스와 기존 코드 백업
- 원시 센서 rosbag, 추진 명령·응답 기록, 학습 데이터베이스·모델
- 지도·지도 자동저장본, 웨이포인트, 경로·주행 설정, 보정 자료
- 수조·야외·도킹 시험 자료와 당시 메모리에 남아 있던 실행 로그

폴더별 수량과 크기는 `inventory.json`, 분할 파일의 크기와 SHA-256은 `backup.json`에 있습니다. 원본 파일별 경로·SHA-256 목록은 암호화 백업 안의 `BACKUP_MANIFEST.json`에 들어 있습니다.

## 보관 방식

공개 저장소에서 운항 위치와 원본 기록을 보호하기 위해 AES-256-GCM으로 암호화했습니다. 복원 키는 소유자의 PC에 있는 `RESTORE_KEY.txt`로 따로 보관합니다. 복원할 때 이 파일이 필요합니다.

본 백업 10개 분할 파일과 추가 로그 백업 1개를 모두 받으세요. 각 분할 파일은 512MiB 이하의 암호문과 32바이트 헤더·인증 태그로 구성됩니다.

## 복원

Python과 `cryptography`가 필요합니다. 다음 명령은 내려받은 백업 폴더에서 실행합니다.

```powershell
python -m pip install cryptography
gh release download jetson-backup-20261128-1330 --repo hi-shp/kabot2026 --dir assets --pattern '*.aes'
python restore_backup.py --parts assets --manifest backup.json --key-file RESTORE_KEY.txt --output jetson.tar.gz
python restore_backup.py --parts assets --manifest supplement.json --key-file RESTORE_KEY.txt --output supplement.tar.gz
mkdir restored
tar -xzf jetson.tar.gz -C restored
tar -xzf supplement.tar.gz -C restored
```

`restored/home/isv/` 아래에 원래 폴더 구조가 복원됩니다. 추가 백업에는 수집 도중 rosbag 압축이 완료된 로그 한 개가 들어 있습니다.

압축 해제본과 중간 압축파일을 함께 보관하려면 여유 공간 약 22GB를 확보하세요. 파일 출력 없이 무결성만 확인하려면 `--output`을 생략하면 됩니다.

## 수집·검증 범위

실행 중인 시스템을 읽어 파일별 시점으로 수집했습니다. SQLite 41개는 백업 API로 일관된 사본을 만든 뒤 `quick_check`를 통과했습니다. 전체 파일 해시와 모든 암호화 분할 파일의 인증 태그를 복원 검사로 확인했습니다.

실행 중 증가하는 일반 로그는 해당 파일을 읽기 시작할 때의 크기까지 포함합니다. 수집 이후 생성된 기록은 다음 백업 대상입니다. SQLite 임시 WAL·SHM은 일관된 데이터베이스 사본에 반영했습니다.

SSH 개인키·환경 비밀 파일·개인 AI 설정·일부 캐시는 수집에서 제외했습니다. 제외 목록과 수집 중 상태는 내부 파일 목록에 기록했습니다. 젯슨의 원본 자료는 그대로 보관돼 있습니다.
