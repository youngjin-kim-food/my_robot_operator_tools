<!-- 2026-10-16 사용자가 붙여 준 디자인 시스템 원문 (그대로 보관). 런처 대시보드 라벤더 개편의 기준.
     원문 17~19.3 절 일부는 붙여넣기 때 잘려 있었다. -->

# Design System — Lavender Research Presentation

>
> 목적: 기존 발표자료의 **연한 보라색 / 화이트 / 파스텔 카드형 스타일**을 재사용 가능한 프레젠테이션 디자인 규칙으로 정의한다.

---

## 1. Visual Direction

전체 인상은 **Clean Academic + Soft Lavender + Minimal Technical**이다.

- 배경은 거의 항상 `White`
- 보라색은 강한 메인 컬러가 아니라 **은은한 프레임 / 배경 / 섹션 구분용**
- 본문은 검정 또는 짙은 회색으로 높은 가독성 유지
- 정보 그룹은 연한 회색·연보라색의 **Rounded Card** 안에 정리
- 강조 데이터만 Blue / Coral / Green / Orange 계열로 제한적으로 사용
- 한 슬라이드 안에서 색을 많이 섞지 않고, **1개 주색 + 1~2개 보조색** 중심으로 구성
- 여백을 크게 잡고 화면을 꽉 채우지 않는다

### Keywords

`academic` · `minimal` · `soft lavender` · `clean white` · `pastel cards` · `technical` · `airy` · `modern research`

---

## 2. Core Color Palette

### Primary

| Role         | Color           |       HEX | Usage            |
| ------------ | --------------- | --------: | ---------------- |
| Lavender 100 | Soft Lavender   | `#E8E2F3` | 카드 배경, 섹션 배경     |
| Lavender 200 | Lavender        | `#D7CAE9` | 상단 그라데이션, 강조 영역  |
| Lavender 300 | Medium Lavender | `#C2B1DF` | 구분 요소, 장식        |
| Purple 600   | Deep Purple     | `#9558B2` | 제한적인 강조, 프로세스 블록 |
| Purple 800   | Dark Purple     | `#69328A` | 그래프/스펙트로그램 계열 강조 |

### Neutral

| Role | HEX | Usage |
|---|---:|---|
| White | `#FFFFFF` | 전체 배경 |
| Gray 050 | `#F7F7F8` | 카드 내부 |
| Gray 100 | `#EEEEF1` | 표 배경, 보조 패널 |
| Gray 300 | `#D5D7DB` | 선, 경계 |
| Gray 700 | `#4A515A` | 보조 텍스트 |
| Ink | `#171717` | 제목, 본문 |

### Data / Accent Colors

| Role | HEX | Recommended use |
|---|---:|---|
| Research Blue | `#3C91BE` | 주요 결과, 정보 블록 |
| Process Green | `#43B66F` | 성공, 진행 단계 |
| Process Orange | `#EF9231` | 중간 처리 단계 |
| Result Coral | `#EB5548` | 중요 결과, 비교값 |
| Navy | `#31485E` | 표 헤더, 진한 구조 요소 |

---

## 3. Lavender Gradient

발표자료의 가장 중요한 시그니처 요소다.

### Recommended Gradient

```css
linear-gradient(
  90deg,
  #C2B1DF 0%,
  #DDD3ED 35%,
  #F3EFF8 70%,
  #FFFFFF 100%
)
```

### Usage

- 슬라이드 **상단 3~6% 높이**
- Contents 슬라이드에서는 왼쪽에 **세로형 fade**
- 카드 전체에 진한 그라데이션을 넣지 않는다
- 그라데이션은 항상 **장식 요소**로만 사용한다

---

## 4. Slide Background

```text
Background: #FFFFFF
```

기본적으로 흰색을 유지한다.

허용되는 예외:

- 설명용 카드: `#F7F7F8`
- 주요 프로세스 묶음: `#F3EFF8`
- 아주 옅은 라벤더 패널: `#E8E2F3`

**전체 슬라이드를 보라색으로 채우지 않는다.**

---

## 5. Typography

모든 슬라이드의 한글과 영문 글꼴은 **Pretendard로 통일**한다.

### Font Family

| Element | Font |
|---|---|
| Main heading | `Pretendard SemiBold` |
| Subheading | `Pretendard Medium` |
| Body | `Pretendard Regular` |
| Emphasis / Key numbers | `Pretendard SemiBold` |
| Table / Chart | `Pretendard Regular` / `Pretendard Medium` |
| Caption / Source | `Pretendard Regular` |

> 영문도 별도의 영문 폰트를 사용하지 않고 Pretendard를 사용한다.

### Scale

| Element | Size guideline |
|---|---:|
| Slide section number | 22–28 pt |
| Main heading | 24–32 pt |
| Subheading | 15–20 pt |
| Body | 13–17 pt |
| Caption / source | 8–10 pt |
| Page number | 8–10 pt |

### Rules

- 전체 프레젠테이션에서 **Pretendard 외 다른 폰트를 혼용하지 않는다**
- 제목과 핵심 수치는 `SemiBold`
- 소제목 및 보조 강조는 `Medium`
- 일반 설명은 `Regular`
- 과도한 `Bold` 사용은 피한다
- 강조는 색상보다 font weight를 우선한다
- 한 문단은 2~3줄 이하
- 긴 설명보다 짧은 bullet + diagram 조합을 우선한다

---

## 6. Layout System

### Default Grid

```text
Canvas: 16:9
Left margin: 5–7%
Right margin: 5–7%
Top content start: 10–14%
Bottom margin: 5–7%
```

### Header

상단은 다음 구조를 기본으로 한다.

```text
[thin lavender gradient strip]

1. Introduction
Problem
```

- 섹션 번호 + 섹션명을 좌측 상단
- 그 아래 작은 subheading
- 논문 제목 같은 반복 정보는 상단에 작고 얇게 배치 가능
- 페이지 번호는 우측 하단

---

## 7. Card Style

자료의 프로세스와 부록 페이지에서 사용되는 핵심 컴포넌트다.

### Default Card

```yaml
background: "#F4F2F7"
corner_radius: 18-24px
border: none
shadow: none
padding: 20-28px
```

### Colored Card

색이 있는 카드에는 **고채도 원색 대신 약간 부드러운 색**을 쓴다.

```text
Blue   #3C91BE
Green  #43B66F
Orange #EF9231
Purple #9558B2
Coral  #EB5548
```

Colored Card 내부 텍스트:

```text
White #FFFFFF
```

---

## 8. Process / Pipeline Diagram

권장 구조:

```text
Input
  ↓
Stage 1
  ↓
Stage 2
  ↓
Output
```

또는:

```text
[Data Preparation]

[Step 1] → [Step 2] → [Step 3]

              ↓

           [Result]
```

### Rules

- 큰 외곽 컨테이너는 `#F3EFF8`
- 각 Step은 서로 다른 pastel 계열 카드
- 화살표는 얇고 단순하게
- 그림자는 사용하지 않거나 거의 보이지 않게
- 카드 높이와 폭을 통일
- 단계 설명은 최대 3줄

---

## 9. Chart Style

### Background

```text
Plot background: white
Grid: #E5E5E5
Axis/Text: #333333
```

### Preferred Series

```text
Primary Blue  #3C91BE
Primary Coral #EB5548
Green         #43B66F
Orange        #EF9231
Purple        #9558B2
```

### Rules

- 3D chart 금지
- 과도한 outline 금지
- bar chart는 flat fill
- 가장 중요한 bar/line만 컬러 강조
- error bar는 얇게
- 값(label)은 bar 위에 직접 표시 가능
- legend는 가능하면 plot 내부보다 상단/좌측에 작게 배치
- 연한 라벤더 영역으로 모델군 또는 구간을 묶는 것은 허용

---

## 10. Table Style

### Header

```text
Background: #31485E
Text: #FFFFFF
```

### Body

```text
Odd row:  #FFFFFF
Even row: #F1F3F6
Border:   #D5D7DB
Text:     #2B2B2B
```

### Rules

- 세로선은 최소화
- 헤더는 짙은 Navy
- 행 높이를 충분히 확보
- 강조 숫자는 Coral 또는 Blue
- 표 전체 폭은 슬라이드의 85~92%

---

## 11. Image Treatment

- 사진은 가능하면 흰 배경에 직접 배치
- 장비나 실험 이미지에는 복잡한 테두리를 넣지 않는다
- 여러 이미지를 묶을 때는 연한 라벤더 rounded container 사용
- 이미지 설명 라벨은 작고 얇게
- AI 생성 이미지 등 출처 정보는 좌측 하단에 아주 작게

---

## 12. Diagram Line & Arrow Style

```yaml
stroke_width: 1.5-2.0
stroke_color: "#5B6570"
arrow_head: simple
corner_style: rounded
```

연결선은 시각적 중심이 되면 안 된다.

색상 연결선을 쓸 때는 해당 카드 색의 조금 진한 버전을 사용한다.

---

## 13. Recommended Component Presets

### A. Soft Lavender Container

```yaml
fill: "#F1EDF7"
radius: 22
padding: 24
border: none
```

### B. Neutral Information Card

```yaml
fill: "#F3F3F5"
radius: 18
padding: 20
```

### C. Highlight Result Card

```yaml
fill: "#3C91BE"
text: "#FFFFFF"
radius: 18
```

### D. Warning / Key Difference Card

```yaml
fill: "#EB5548"
text: "#FFFFFF"
radius: 18
```

---

## 14. Recommended Slide Patterns

### Pattern 01 — Text + Figure

```text
[Section]
[Subheading]

[ Figure / diagram ]     • Key point
                         • Key point
                         • Key point
```

### Pattern 02 — Three Visual Panels

```text
[Section]

[ Panel A ] [ Panel B ] [ Panel C ]

           short conclusion
```

### Pattern 03 — Result Chart

```text
[Section]
[Subheading]

[          CHART          ]

• Finding 1
• Finding 2
• Finding 3
```

### Pattern 04 — Pipeline

```text
[Section]

[Data Preparation]

[Step 1] → [Step 2] → [Step 3]

              ↓
           [Result]

          Evaluation
```

### Pattern 05 — Appendix Explanation

```text
[Appendix]
[Topic]

[ Colored process stack ]   [ Gray explanation card ]
                            [ Gray explanation card ]
```

---

## 15. Do / Don't

### Do

- 흰 공간을 적극적으로 남긴다
- 라벤더는 **배경 및 구조화용**으로 사용한다
- 핵심 결과에만 강한 색을 준다
- rounded card로 관련 정보를 묶는다
- 한 슬라이드에 하나의 메시지만 전달한다
- 도식은 단순한 직선 흐름으로 만든다

### Don't

- 전체 배경을 진한 보라색으로 채우기
- 네온 보라색 사용
- 모든 박스에 서로 다른 색 사용
- 두꺼운 테두리
- 강한 drop shadow
- gradient를 chart/bar 자체에 사용
- 과도한 아이콘
- 장식 목적의 3D 효과
- 글자를 화면 끝까지 채우기

---

## 16. Design Tokens

```yaml
colors:
  background: "#FFFFFF"

  lavender_100: "#E8E2F3"
  lavender_200: "#D7CAE9"
  lavender_300: "#C2B1DF"

  purple_600: "#9558B2"
  purple_800: "#69328A"

  blue: "#3C91BE"
  green: "#43B66F"
  orange: "#EF9231"
  coral: "#EB5548"

  navy: "#31485E"

  gray_050: "#F7F7F8"
  gray_100: "#EEEEF1"
  gray_300: "#D5D7DB"
  gray_700: "#4A515A"
  ink: "#171717"

radius:
  small: 12
  medium: 18
  large: 24

spacing:
  xs: 8
  sm: 12
  md: 20
  lg: 28
  xl: 40
```

---

## 17. AI / Slide Generator Prompt

아래 문구를 슬라이드 생�er 사용
- 본문 bullet은 일반 `•`보다 `–`를 사용하면 기술 문서 느낌을 줄 수 있다
- 두 section을 좌우 2-column으로 배치하는 구성을 적극 활용한다

### 19.4 Table-First Slide

비교 결과가 많은 슬라이드는 **표 자체를 메인 비주얼**로 사용할 수 있다.

```text
[Title]

┌──────────────────────────────────────────────┐
│ Column A │ Column B │ Column C │ Column D    │
├──────────────────────────────────────────────┤
│ ...                                          │
│ ...                                          │
│ ...                                          │
└──────────────────────────────────────────────┘

[optional takeaway strip]
```

Rules:

- 표는 슬라이드 폭의 약 `88–92%`까지 넓게 사용 가능
- header row는 명확하게 구분
- body는 zebra row 또는 매우 얇은 divider로 행을 구분
- 세로 grid line은 최소화
- 숫자 및 지표는 column alignment를 정확하게 맞춘다
- 한 셀 안에 긴 문장을 넣기보다 핵심 문구 + 짧은 보조 설명 구조를 사용한다
- 표 전체에 둥근 모서리를 강제하지 않는다
- 표에서는 **직선적이고 정밀한 구조**를 우선한다

### 19.5 Pipeline Band

프로세스는 큰 컬러 카드 여러 개 대신 **하나의 얕은 band 안에 동일 크기 box를 연속 배치**하는 방식도 사용한다.

```text
┌─────────────────────────────────────────────────────────────┐
│ [Collect] → [Dataset] → [Label] → [Train] → [Validate] → [Deploy] │
└─────────────────────────────────────────────────────────────┘
```

Rules:

- 전체 pipeline을 하나의 연한 background band에 묶는다.
- 각 단계의 box 크기와 baseline을 정확히 통일한다.
- 단계 사이 화살표는 작고 얇게 사용한다.
- 현재 핵심 단계 하나만 border, weight, 또는 fill 차이로 강조한다.
- 각 box 안은 `단계명 + 한 줄 설명` 정도로 제한한다.
- 한 슬라이드에서 pipeline이 주인공이 아닐 경우 높이를 과도하게 키우지 않는다.

### 19.6 Comparison Blocks

`현재 문제 / 선택지`, `기존 방식 / 적용 방식`, `가능 / 불가`처럼 비교가 필요한 경우:

```text
[Section heading]

[ Block A ]    [ Block B ]

[ Main comparison table / result ]
```

Rules:

- 비교 block의 높이와 너비를 동일하게 맞춘다.
- 좌우 block 안에는 제목 + 1~2줄 설명만 넣는다.
- block 자체보다 그 아래 **결론 또는 선택지 표**가 시각적 중심이 되도록 한다.
- 중요하지 않은 block에는 강한 그림자나 장식 효과를 넣지 않는다.

### 19.7 Highlight by Structure, Not Decoration

핵심 요소를 강조할 때 다음 순서를 따른다.

1. 위치와 크기
2. font weight
3. border 또는 background contrast
4. 색상

즉, **색을 추가하기 전에 먼저 layout 차이로 강조한다.**

예:

```text
Normal step
┌─────────────┐
│ Validation  │
└─────────────┘

Focused step
╔═════════════╗
║ Training    ║
╚═════════════╝
```

실제 디자인에서는 두꺼운 이중선 대신 약간 진한 border 또는 미세한 fill 차이로 표현한다.

### 19.8 Bottom Takeaway Strip

필요한 슬라이드에만 하단에 한 줄 결론 영역을 사용할 수 있다.

```text
────────────────────────────────────────────────────────
핵심: 현장 수집 → 학습 → 검증 → 배포가 하나의 운영 흐름으로 연결됨
```

또는 얕은 rectangular strip 형태로 구성한다.

Rules:

- 슬라이드 전체 내용을 반복하지 않는다.
- 한 문장만 작성한다.
- `핵심`, `결론`, `운영 판단`처럼 의미가 분명한 문장을 사용한다.
- 모든 슬라이드에 기계적으로 넣지 않는다.

### 19.9 Corner Radius Strategy

기존 Lavender 스타일의 rounded card와 compact technical 스타일을 상황에 따라 구분한다.

| Element | Shape |
|---|---|
| 설명 카드 / 개념 묶음 | Rounded |
| 표 / 데이터 matrix | Square or very small radius |
| Pipeline step | Square or small radius |
| KPI / 핵심 수치 | Rounded |
| 비교 선택지 | Small radius |
| Figure container | Rounded or no container |
| Header / divider | Straight |

**모든 요소를 둥글게 만들지 않는다.**  
정량 데이터와 기술적 구조는 직선형, 설명·요약 요소는 rounded 형태가 더 적합하다.

### 19.10 Recommended Usage by Slide Type

| Slide type | Preferred structure |
|---|---|
| 연구 배경 / 개념 설명 | 기존 Lavender card style |
| 실험 방법 / workflow | Pipeline band + 2-column notes |
| 모델 구조 / 학습 방법 | Compact pipeline + section labels |
| 성능 비교 | Table-first |
| 데이터 수집 현황 | Large table + concise header |
| 운영 기능 설명 | 2-column / structured blocks |
| 제약사항 및 선택지 | Comparison blocks + decision table |
| KPI 결과 | Chart or KPI cards |
| Appendix | Compact technical layout |

### 19.11 Unified Design Principle

최종 스타일은 두 가지 레이아웃 언어를 함께 사용한다.

```text
Lavender Presentation
= Soft Academic Layer
+ Compact Technical Layer
```

- **Soft Academic Layer**  
  개념 설명, 핵심 메시지, 결과 요약에 사용  
  → 여백, rounded card, 부드러운 grouping

- **Compact Technical Layer**  
  방법론, 표, 운영 로직, 모델 비교, 상세 결과에 사용  
  → 정렬, divider, table, compact pipeline, square geometry

두 스타일을 섞을 때도 **Pretendard typography, 기존 lavender palette, 동일한 margin/grid**를 유지하여 하나의 발표자료처럼 보이게 한다.
