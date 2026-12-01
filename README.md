# Modular Hot-Swap UGV Platform

모듈형 핫스왑 기술을 적용한 무인 지상 차량(UGV) 플랫폼 개발

## Project Overview

기존 단일 목적형 UGV는 기능 변경을 위해 별도의 차량을 운용하거나 시스템을 재시작해야 한다는 제약이 있다. 본 프로젝트에서는 하나의 차체에서 서로 다른 기능 모듈을 교체할 수 있는 프로토타입을 제작하고, 메인 시스템의 전원을 유지한 상태에서 모듈을 인식하고 관제 화면을 전환하는 Hot-Swap 기능을 검증하였다.
<div align="center">

| 항목 | 내용 |
| --- | --- |
| 프로젝트 | 2025 ICT-ABB 산학협력 PBL |
| 개발 기간 | 2025.08 ~ 2026.02 |
| 개발 형태 | 4인 팀 프로젝트 |
| 참여기업 | LIG넥스원 |
| 최종 발표 | 2026.02.11 |

</div>

## Tech Stack
<div align="center">

| 구분 | 기술 및 개발 환경 |
| --- | --- |
| Hardware | NVIDIA Jetson Orin Nano, STM32F411, ESP32 |
| Programming | C, Python, HTML |
| Communication | RS-232, HDLC, WebSocket |
| Computer Vision | OpenCV, MediaPipe, YOLOv8n |
| Mechanical | Mecanum Wheel, 3D CAD, 3D Printing |

</div>

## System Overview

Jetson Orin Nano를 상위 연산 및 관제 플랫폼으로 사용하고, STM32F411을 모듈의 센서 및 주변장치 제어기로 활용하였다. ESP32는 차량 구동부에 사용하였다. 하드웨어, 펌웨어, 상위 제어 소프트웨어를 분리하여 개발한 후 통합 시험을 진행하였다.
<p align="center">
  <img src="assets/framework.png" width="90%">
</p>

## Detailed Implementation

- 모듈형 플랫폼 설계: DB9 커넥터 기반 핫스왑 인터페이스 설계, RS-232 통신 및 HDLC 기반 프레임 구현
- 정찰 모듈: 가스, 초음파, 열화상, 온습도 및 기압 센서를 활용한 환경 데이터 수집 및 실시간 모니터링
- 사격 모듈: MediaPipe 기반 시선 추적 인터페이스 및 STM32 기반 서보모터 제어 기능 구현
- 보급 모듈: 로드셀 기반 적재량 측정, IR 센서 기반 물품 감지 및 비밀번호 인증 기반 잠금 장치 구현
- 차량 구동 시스템: ESP32와 메카넘휠을 활용한 4륜 독립 구동 및 전방향 이동 구현
- 통합 관제 시스템: 실시간 영상 스트리밍, 센서 데이터 모니터링 및 모듈별 관제 UI 구현
<p align="center">
  <img src="assets/ugv.png" width="50%">
</p>

## Achievements

- 모듈 교체 후 1초 이내 고유 ID 식별 및 관제 UI 자동 전환 구현
- 체계 요구사항 분석 및 PBS(Product Breakdown Structure)를 활용한 시스템 구성 정의
- 이기종 제어기 간 RS-232 통신 인터페이스 및 HDLC 기반 프레임 설계, ICD(Interface Control Document) 문서화
- 모듈 인식 및 연결 상태 관리 로직 설계, 하드웨어·펌웨어·상위 제어 소프트웨어 통합
- 제36회 통신정보 합동학술대회(JCCI 2026) 논문 발표
    - [모듈형 핫스왑 기술을 적용한 다목적 무인 전술차량 개발](assets/paper.pdf)
