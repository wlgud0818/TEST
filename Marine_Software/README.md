# Marine Software

## 현재 등록 상태

- [USV Server 변경 이력](USV_Control/Server/CHANGELOG.md)
- [USV Client 변경 이력](USV_Control/Client/CHANGELOG.md)
- [USV Wave Simulator v2.2](USV_Wave_Simulator/v2.2/README.md)
- 기존 Linux 센서 및 제어 소스는 저장소 루트에 유지한다.

## 소스 관리 원칙

서버·클라이언트의 전체 소스는 `USV_Control/Server/versions/vX.Y.Z` 및 `USV_Control/Client/versions/vX.Y.Z`에 버전별로 보존한다. 개별 버전은 원본 README, 변경 이력, 실행/빌드 스크립트, 가용한 테스트, 검증 상태를 함께 관리한다. 최신 개발 후보와 실제 장비에서 검증된 안정 버전을 구분하고, 오류 발생 버전을 안정 배포본으로 지정하지 않는다. 변경 시 별도 커밋으로 남기고 기존 파일의 덮어쓰기와 force push를 피한다.

## 공개 범위

실측 GPS 경로, 원본 실험 영상 및 로그, 인증정보, 비공개 연구 프로젝트는 공개 소스 트리에서 제외한다. 비공개 프로젝트는 별도 Private repository에 보관한다. 공개 저장소의 폴더나 브랜치 이름만으로 접근을 차단할 수 없다.

## 이관 상태 (2026-12-10)

위 변경 이력과 Wave v2.2 소스/의존성 파일은 등록되어 있다. 서버·클라이언트 36개 소스 스냅샷 및 데이터 분리된 Sonar Viewer는 이관 패키지로 준비했으며, 실제 Git push가 완료되기 전에는 이 저장소에 등록된 것으로 보지 않는다. Python 구문 검사는 현장 장비 시험을 대체하지 않는다.
