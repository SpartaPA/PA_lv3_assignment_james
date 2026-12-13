# 분리수거 물체 USD 에셋

Isaac Sim 장면에 넣을 실물 모양 분리수거 물체. 모두 `upAxis = Z`, `metersPerUnit = 1`,
원점은 **밑면 중심** (z = 0 이 바닥), 기본 prim 에 `PhysicsRigidBodyAPI` + `PhysicsMassAPI` 가 붙어 있다.
레퍼런스로 넣으면 바로 강체로 동작한다.

| 클래스 | 폴더 | 파일 | 기본 prim | 크기 (mm, x·y·z) | 질량 | 충돌체 |
|---|---|---|---|---|---:|---|
| can | `cola_can/` | `can.usda` | `/Can` | 53 · 53 · 134 | 10 g | 원기둥 r 26.5 |
| can | `coke/` | `coke_0.usda` ~ `coke_5.usda` | `/coke` | 아래 표 | 10 g | 몸통 convex hull |
| carton | `chocoemon/` | `carton.usda` | `/Carton` | 48 · 35 · 115 | 10 g | 상자 |
| carton | `matchaemon/` | `carton.usda` | `/Carton` | 48 · 35 · 115 | 10 g | 상자 |
| pet | `pokemon_bottle/` | `bottle.usda` | `/Bottle` | 53 · 53 · 170 | 33 g | 몸통 원기둥 + 뚜껑 원기둥 |

충돌체는 `purpose = "guide"` 라 렌더링에는 보이지 않는다.

## coke 변형 (찌그러진 캔)

`coke_N.usda` 는 재질·물리 설정이고 형상은 같은 이름의 `coke_N_geo.usd` (usdc) 를 subLayer 로 읽는다.
번호가 클수록 많이 찌그러졌다. 텍스처는 여섯 개가 `texture/` 를 같이 쓴다.

| 파일 | 크기 (mm) |
|---|---|
| `coke_0` | 53 · 53 · 133 (원형) |
| `coke_1` | 53 · 53 · 133 |
| `coke_2` | 53 · 53 · 122 |
| `coke_3` | 58 · 48 · 111 |
| `coke_4` | 68 · 59 · 105 |
| `coke_5` | 53 · 53 · 70 |

알루미늄 물리 재질: 정지 마찰 0.4, 동마찰 0.35, 반발 0.1.

## 질량

팀 실측 (빈 용기, 2026-12-03). 받은 파일의 값이 실측과 달라 아래처럼 고쳤다.

| 파일 | 받은 값 | 실측 (반영) |
|---|---:|---:|
| `cola_can/can.usda` | 12 g | 10 g |
| `chocoemon/carton.usda` | 210 g | 10 g |
| `pokemon_bottle/bottle.usda` | 260 g | 33 g |

`matchaemon`, `coke_*` 는 이미 10 g 이었다.

## 받은 파일 중 넣지 않은 것

USD 가 참조하지 않거나 실행에 필요 없는 파일은 뺐다.

- `*.obj`, `*.mtl` — 같은 형상의 OBJ 사본 (USD 가 참조하지 않음)
- `viewer.html`, `cola_can/preview.jpg`, `cola_can/panorama.jpg`, `cola_can/src/logo.png` — 웹 미리보기·라벨 원본
- `coke/scripts/` — 찌그러진 캔을 만든 Blender·numpy 스크립트. 작성자 PC 경로가 박혀 있고 외부 FBX 가 필요해 여기서는 다시 돌릴 수 없다

## 라이선스

`coke/` 의 라벨 텍스처는 "Soda Cans - Classic 355ml" by mark-peters (Sketchfab), **CC BY-NC 4.0** 에서 왔다
(각 `coke_N.usda` 의 `doc` 에도 적혀 있음). 비상업 용도로만 쓰고, 저장소를 공개하거나 다른 곳에 배포할 때는 출처 표기를 유지한다.
